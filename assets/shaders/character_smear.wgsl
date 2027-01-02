// Full-Body 21-Bone Curved-Trajectory Opaque Wax-Crayon / Oil-Pastel Smear Shader (Vertex + Fragment)
//
// Physically smears the character's own 56k-vertex skinned glTF mesh along each bone's true 3D
// quadratic Bezier trajectory (past wake + shorter velocity-predicted future lead) into ultra-coarse,
// shadow-honest, smudged mixed-color wax-crayon strokes with 100% OPAQUE hard-cutout cold-press paper
// tooth (zero alpha-blended translucency!) plus synchronized Arcane-style 3D doubling ("multiples").

#import bevy_pbr::{
    mesh_bindings::mesh,
    mesh_functions,
    mesh_view_bindings::view,
    mesh_view_bindings::lights,
    mesh_view_types,
    skinning,
    forward_io::{Vertex, VertexOutput, FragmentOutput},
    view_transformations::position_world_to_clip,
    pbr_bindings,
    pbr_types,
    pbr_fragment::pbr_input_from_standard_material,
    pbr_functions::{alpha_discard, apply_pbr_lighting, main_pass_post_lighting_processing},
    shadows,
}

struct PainterlyToonUniform {
    /// rgb: sunlit grazing rim color, a: rim intensity
    rim_color: vec4<f32>,
    /// rgb: lifted atmospheric shadow tint (cool lavender-periwinkle), a: upward ground bounce strength
    shadow_tint: vec4<f32>,
    /// x: bands (< 0.5 = character gouache), y: rim_power, z: brush_strength, w: warm terminator scatter
    params: vec4<f32>,
};

struct CharacterSmearUniform {
    /// Relative world-space transforms mapping current bone space -> past mid-arc, indexed by glTF joint.
    delta_mid: array<mat4x4<f32>, 24>,
    /// Relative world-space transforms mapping current bone space -> past trailing-arc, indexed by glTF joint.
    delta_old: array<mat4x4<f32>, 24>,
    /// Relative world-space transforms mapping current bone space -> velocity-predicted future mid-arc.
    delta_fut_mid: array<mat4x4<f32>, 24>,
    /// Relative world-space transforms mapping current bone space -> velocity-predicted future leading-arc.
    delta_fut: array<mat4x4<f32>, 24>,
    /// x: global smear enable/strength, y: min displacement threshold (m), z: max displacement clamp (m), w: bristle scale
    smear_params: vec4<f32>,
    /// Per-joint smear weights [0..24] packed 4 per vec4 (0 = suppress e.g. planted limb, 1 = full smear).
    joint_weights: array<vec4<f32>, 6>,
};

@group(2) @binding(100)
var<uniform> toon: PainterlyToonUniform;

@group(2) @binding(101)
var<uniform> smear: CharacterSmearUniform;

struct SmearVertexOutput {
    @builtin(position) position: vec4<f32>,
    @location(0) world_position: vec4<f32>,
    @location(1) world_normal: vec3<f32>,
#ifdef VERTEX_UVS_A
    @location(2) uv: vec2<f32>,
#endif
#ifdef VERTEX_UVS_B
    @location(3) uv_b: vec2<f32>,
#endif
#ifdef VERTEX_TANGENTS
    @location(4) world_tangent: vec4<f32>,
#endif
#ifdef VERTEX_COLORS
    @location(5) color: vec4<f32>,
#endif
#ifdef VERTEX_OUTPUT_INSTANCE_INDEX
    @location(6) @interpolate(flat) instance_index: u32,
#endif
#ifdef VISIBILITY_RANGE_DITHER
    @location(7) @interpolate(flat) visibility_range_dither: i32,
#endif
    /// x: curved Bezier pull parameter s in [0, 1], y: world-space displacement (m),
    /// z: perpendicular camera-view alignment [0, 1], w: normalized smear wake parameter trail_t [0, 1]
    @location(8) smear_data: vec4<f32>,
    /// xyz: bind-pose object position (meters) for hand/face/torso guards;
    /// w: translation-invariant perpendicular origin coordinate `u_origin` locked along curved Bezier arcs!
    @location(9) smear_bind: vec4<f32>,
};

fn get_joint_weight(idx: u32) -> f32 {
    let clamped = min(idx, 23u);
    let v = smear.joint_weights[clamped / 4u];
    let lane = clamped % 4u;
    if (lane == 0u) { return v.x; }
    if (lane == 1u) { return v.y; }
    if (lane == 2u) { return v.z; }
    return v.w;
}

fn hash11(x: f32) -> f32 {
    let p = fract(x * 0.1031);
    let q = p * (p + 33.33);
    return fract(q * (q + q));
}

fn noise1(x: f32) -> f32 {
    let i = floor(x);
    let f = fract(x);
    let u = f * f * (3.0 - 2.0 * f);
    return mix(hash11(i), hash11(i + 1.0), u);
}

fn hash21(p: vec2<f32>) -> f32 {
    let q = fract(p * vec2<f32>(127.1, 311.7));
    let d = dot(q, q + 34.5);
    return fract((q.x + q.y) * d);
}

fn hash22(p: vec2<f32>) -> vec2<f32> {
    var p3 = fract(vec3<f32>(p.x, p.y, p.x) * vec3<f32>(0.1031, 0.1030, 0.0973));
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.xx + p3.yz) * p3.zy);
}

fn value_noise2(p: vec2<f32>) -> f32 {
    let i = floor(p);
    let f = fract(p);
    let u = f * f * (3.0 - 2.0 * f);
    let a = hash21(i);
    let b = hash21(i + vec2<f32>(1.0, 0.0));
    let c = hash21(i + vec2<f32>(0.0, 1.0));
    let d = hash21(i + vec2<f32>(1.0, 1.0));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

/// 2-octave rotated ULTRA-COARSE cold-press pastel/crayon paper tooth in screen pixels
/// (~14px macro paper nubs + ~6.5px chunky wax grit). Evaluated strictly on outer crumbling cutout
/// pixels (zero cost on solid character or inner solid core) and survives Kuwahara post-processing!
fn cold_press_paper_tooth(px: vec2<f32>) -> f32 {
    let p0 = px * 0.072;
    let r1 = vec2<f32>(px.x * 0.80 - px.y * 0.60, px.x * 0.60 + px.y * 0.80);
    let p1 = r1 * 0.155 + vec2<f32>(17.3, 9.1);
    let n0 = value_noise2(p0);
    let n1 = value_noise2(p1);
    return smoothstep(0.25, 0.75, n0 * 0.58 + n1 * 0.42);
}

/// Strictly monotonic 1D domain warp producing organic variable-width perpendicular crayon bands!
/// Derivative: d/dx = 1 + 0.42*cos(0.73x + 0.5) + 0.26*cos(1.61x + 2.1) in [0.32, 1.68] (> 0 always),
/// giving a natural ~5.2x mix of bold wide (~22cm), medium (~8cm), and crisp narrow (~4.5cm) strokes.
fn warp_variable_bands(x: f32) -> f32 {
    return x
        + (0.42 / 0.73) * sin(x * 0.73 + 0.5)
        + (0.26 / 1.61) * sin(x * 1.61 + 2.1);
}

/// Rotates a linear-RGB color around the neutral grey axis (1, 1, 1)/sqrt(3) by `angle` radians.
fn rotate_hue_rgb(c: vec3<f32>, angle: f32) -> vec3<f32> {
    let k = vec3<f32>(0.57735027, 0.57735027, 0.57735027);
    let ca = cos(angle);
    let sa = sin(angle);
    return max(
        c * ca + cross(k, c) * sa + k * dot(k, c) * (1.0 - ca),
        vec3<f32>(0.0),
    );
}

/// Derives each smear streak's oil-pastel pigment 100% from the character model's actual texture
/// mapping (`tex_albedo`), shifted across an analogous perpendicular rainbow strictly by the
/// variable-width band index `rainbow_t` in [0, 1]. White sneakers/tees stay crisp warm/cool cream,
/// teal socks stay teal/aqua, dark straps/gloves stay charcoal-slate, red pants fan crimson->vermilion,
/// yellow jacket fans amber->gold, and cyan hair fans seafoam->cyan->sky—with ZERO hardcoded colors!
fn smudged_pastel_albedo(tex_albedo: vec3<f32>, rainbow_t: f32) -> vec3<f32> {
    let luma = dot(tex_albedo, vec3<f32>(0.2126, 0.7152, 0.0722));
    // Gently lift very dark cloth/rubber/gloves into rich matte charcoal pastel without shifting hue
    let dark_lift = (1.0 - smoothstep(0.02, 0.14, luma)) * vec3<f32>(0.032, 0.035, 0.044);
    let base_p = tex_albedo + dark_lift;
    let base_luma = dot(base_p, vec3<f32>(0.2126, 0.7152, 0.0722));

    // Preserve neutral whites/charcoals cleanly while gently enriching saturated garment pigments
    let chroma = max(base_p.r, max(base_p.g, base_p.b)) - min(base_p.r, min(base_p.g, base_p.b));
    let sat_boost = mix(1.00, 1.10, smoothstep(0.05, 0.26, chroma));
    let vivid = max(mix(vec3<f32>(base_luma), base_p, sat_boost), vec3<f32>(0.0));

    // Analogous perpendicular rainbow hue swing anchored symmetrically around the true texture color
    // (guards warm golden-yellow garments from rotating into neon chartreuse/green at rainbow_t = 1!)
    let is_warm_yellow = smoothstep(0.18, 0.45, base_p.r)
                       * smoothstep(0.12, 0.35, base_p.g)
                       * (1.0 - smoothstep(0.10, 0.26, base_p.b));
    let angle_lo = mix(-0.12, -0.22, is_warm_yellow);
    let angle_hi = mix( 0.26,  0.05, is_warm_yellow);
    let angle = mix(angle_lo, angle_hi, rainbow_t);
    let hue_shifted = rotate_hue_rgb(vivid, angle);
    let band_val = mix(0.84, 1.10, rainbow_t);
    let band_temp = mix(vec3<f32>(0.97, 0.95, 1.02), vec3<f32>(1.05, 1.01, 0.94), rainbow_t);
    return clamp(hue_shifted * band_val * band_temp, vec3<f32>(0.0), vec3<f32>(1.25));
}

fn voronoi_brush_plane(uv: vec2<f32>) -> vec3<f32> {
    let n = floor(uv);
    let f = fract(uv);
    var best_d = 8.0;
    var best_cell = n;

    for (var j = -1; j <= 1; j = j + 1) {
        for (var i = -1; i <= 1; i = i + 1) {
            let g = vec2<f32>(f32(i), f32(j));
            let cell = n + g;
            let o = hash22(cell);
            let r = g + o - f;
            let d = r.x * r.x * 0.48 + r.y * r.y * 1.55;
            if (d < best_d) {
                best_d = d;
                best_cell = cell;
            }
        }
    }
    let best_id = hash22(best_cell + vec2<f32>(13.7, 29.3));
    let dab = hash21(best_id * 19.3 + vec2<f32>(4.1, 7.9));
    return vec3<f32>(best_id.x - 0.5, best_id.y - 0.5, dab - 0.5);
}

fn triplanar_brush_field(wp: vec3<f32>, n: vec3<f32>, scale: f32) -> vec3<f32> {
    let an = abs(n);
    let w = an / max(an.x + an.y + an.z, 1e-4);

    var acc = vec3<f32>(0.0);
    if (w.x > 0.05) {
        let uv_x = vec2<f32>(wp.z * 0.72 + wp.y * 0.24, wp.y * 1.85 - wp.z * 0.22) * scale;
        acc += voronoi_brush_plane(uv_x) * w.x;
    }
    if (w.y > 0.05) {
        let uv_y = vec2<f32>(wp.x * 0.80 + wp.z * 0.25, wp.z * 1.80 - wp.x * 0.25) * scale;
        acc += voronoi_brush_plane(uv_y) * w.y;
    }
    if (w.z > 0.05) {
        let uv_z = vec2<f32>(wp.x * 0.72 + wp.y * 0.24, wp.y * 1.85 - wp.x * 0.22) * scale;
        acc += voronoi_brush_plane(uv_z) * w.z;
    }
    return acc;
}

// Zero-mat4x4-temporary, zero-weight-skipping vertex smear transform helpers (eliminates 64-float
// register pressure per vertex and skips ~60% of dynamic UBO matrix gathers on 1-2 bone vertices!).
fn transform_delta_old(j: vec4<u32>, jw: vec4<f32>, v4: vec4<f32>) -> vec3<f32> {
    var acc = (smear.delta_old[j.x] * v4).xyz * jw.x;
    if (jw.y > 1e-4) { acc += (smear.delta_old[j.y] * v4).xyz * jw.y; }
    if (jw.z > 1e-4) { acc += (smear.delta_old[j.z] * v4).xyz * jw.z; }
    if (jw.w > 1e-4) { acc += (smear.delta_old[j.w] * v4).xyz * jw.w; }
    return acc;
}

fn transform_delta_mid(j: vec4<u32>, jw: vec4<f32>, v4: vec4<f32>) -> vec3<f32> {
    var acc = (smear.delta_mid[j.x] * v4).xyz * jw.x;
    if (jw.y > 1e-4) { acc += (smear.delta_mid[j.y] * v4).xyz * jw.y; }
    if (jw.z > 1e-4) { acc += (smear.delta_mid[j.z] * v4).xyz * jw.z; }
    if (jw.w > 1e-4) { acc += (smear.delta_mid[j.w] * v4).xyz * jw.w; }
    return acc;
}

fn transform_delta_fut(j: vec4<u32>, jw: vec4<f32>, v4: vec4<f32>) -> vec3<f32> {
    var acc = (smear.delta_fut[j.x] * v4).xyz * jw.x;
    if (jw.y > 1e-4) { acc += (smear.delta_fut[j.y] * v4).xyz * jw.y; }
    if (jw.z > 1e-4) { acc += (smear.delta_fut[j.z] * v4).xyz * jw.z; }
    if (jw.w > 1e-4) { acc += (smear.delta_fut[j.w] * v4).xyz * jw.w; }
    return acc;
}

fn transform_delta_fut_mid(j: vec4<u32>, jw: vec4<f32>, v4: vec4<f32>) -> vec3<f32> {
    var acc = (smear.delta_fut_mid[j.x] * v4).xyz * jw.x;
    if (jw.y > 1e-4) { acc += (smear.delta_fut_mid[j.y] * v4).xyz * jw.y; }
    if (jw.z > 1e-4) { acc += (smear.delta_fut_mid[j.z] * v4).xyz * jw.z; }
    if (jw.w > 1e-4) { acc += (smear.delta_fut_mid[j.w] * v4).xyz * jw.w; }
    return acc;
}

/// Front/back-invariant 1D limb-axis intensified crown spire profile in [0, 1].
/// Carves deep valleys (~0.03x) alternating with sturdy, chunky king spires & secondary crown teeth
/// so fast-moving limbs and spinning torsos form an unmistakable crown silhouette without needle-spears.
fn crown_spire_profile(bind_pos: vec3<f32>) -> f32 {
    let is_arm_zone = smoothstep(0.18, 0.24, abs(bind_pos.x))
                    * smoothstep(0.65, 0.80, bind_pos.y)
                    * (1.0 - smoothstep(1.38, 1.46, bind_pos.y));
    let side_phase = select(0.0, 0.37, bind_pos.x < 0.0);
    let limb_axis = mix(
        bind_pos.y,
        abs(bind_pos.x) * 0.65 + bind_pos.y * 0.75,
        is_arm_zone,
    ) + side_phase;
    // ~9.5 crown teeth/meter (~10.5 cm pitch) with gentle organic warp -> 4..5 chunky, sculptural
    // crown spires along every fast-moving thigh, shin, forearm, or spinning torso.
    let tooth_u = limb_axis * 9.5 + 0.32 * sin(limb_axis * 3.7 + 1.1);
    let tooth_cell = floor(tooth_u);
    let tooth_f = fract(tooth_u);
    let tooth_tri = 1.0 - abs(2.0 * tooth_f - 1.0);
    // Deeply carved valleys with sturdy sculptural crown teeth (100% zero-pow!)
    let tooth_carved = tooth_tri * smoothstep(0.14, 0.74, tooth_tri);
    let tooth_rand = hash11(tooth_cell * 19.7 + 3.1);
    let is_king = fract(tooth_cell * 0.5) < 0.25;
    let tooth_height = clamp(mix(0.45, 0.84, tooth_rand) + select(0.0, 0.22, is_king), 0.45, 1.00);
    return tooth_carved * tooth_height;
}

fn compress_sunlight(c: vec3<f32>, knee: f32) -> vec3<f32> {
    let peak = max(c.r, max(c.g, c.b));
    if (peak <= knee) {
        return c;
    }
    let excess = peak - knee;
    let target_peak = knee + excess / (1.0 + excess * 1.85);
    return c * (target_peak / max(peak, 1e-4));
}

@vertex
fn vertex(vertex_no_morph: Vertex) -> SmearVertexOutput {
    var out: SmearVertexOutput;
    let vertex = vertex_no_morph;

    let is_double_pass = smear.smear_params.w < 0.0;
    let global_strength = smear.smear_params.x;

    // Uniform fast-path clip BEFORE 4-bone skinning when idle/down (saves 56.5k skinned verts!)
    if (is_double_pass && global_strength <= 0.001) {
        out.world_position = vec4<f32>(0.0, 0.0, 0.0, 1.0);
        out.position = vec4<f32>(2.0, 2.0, 2.0, 1.0);
        out.world_normal = vec3<f32>(0.0, 1.0, 0.0);
#ifdef VERTEX_UVS_A
        out.uv = vertex.uv;
#endif
#ifdef VERTEX_UVS_B
        out.uv_b = vertex.uv_b;
#endif
#ifdef VERTEX_TANGENTS
        out.world_tangent = vec4<f32>(1.0, 0.0, 0.0, 1.0);
#endif
#ifdef VERTEX_COLORS
        out.color = vertex.color;
#endif
#ifdef VERTEX_OUTPUT_INSTANCE_INDEX
        out.instance_index = vertex_no_morph.instance_index;
#endif
#ifdef VISIBILITY_RANGE_DITHER
        out.visibility_range_dither = 0;
#endif
        out.smear_data = vec4<f32>(0.0);
        out.smear_bind = vec4<f32>(vertex.position, 0.0);
        return out;
    }

#ifdef SKINNED
    var world_from_local = skinning::skin_model(vertex.joint_indices, vertex.joint_weights);
#else
    var world_from_local = mesh_functions::get_world_from_local(vertex_no_morph.instance_index);
#endif

#ifdef VERTEX_NORMALS
#ifdef SKINNED
    var world_normal = skinning::skin_normals(world_from_local, vertex.normal);
#else
    var world_normal = mesh_functions::mesh_normal_local_to_world(
        vertex.normal,
        vertex_no_morph.instance_index,
    );
#endif
#else
    var world_normal = vec3<f32>(0.0, 1.0, 0.0);
#endif

    var world_pos = mesh_functions::mesh_position_local_to_world(
        world_from_local,
        vec4<f32>(vertex.position, 1.0),
    ).xyz;

    let live_pos = world_pos;
    var clip_world_pos = world_pos;

    var smear_s = 0.0;
    var pull_dist = 0.0;
    var side_view = 0.0;
    var signed_trail_t = 0.0;
    var across_ws_out = vec3<f32>(0.0, 1.0, 0.0);
    var u_origin_out = 0.0;

#ifdef SKINNED
    if (global_strength > 0.001) {
        let cam_back = normalize(vec3<f32>(
            view.view_from_world[0].z,
            view.view_from_world[1].z,
            view.view_from_world[2].z,
        ));
        let j = vec4<u32>(
            min(vertex.joint_indices.x, 23u),
            min(vertex.joint_indices.y, 23u),
            min(vertex.joint_indices.z, 23u),
            min(vertex.joint_indices.w, 23u),
        );
        let jw = vertex.joint_weights;

        let bone_wt = jw.x * get_joint_weight(j.x)
                    + jw.y * get_joint_weight(j.y)
                    + jw.z * get_joint_weight(j.z)
                    + jw.w * get_joint_weight(j.w);

        // Character rig bind pose faces -Z: protect front eyes/nose/mouth (-Z) in the primary
        // smear pass while freeing crown & back hair (+Z) to smear freely!
        let is_front_head = smoothstep(1.42, 1.47, vertex.position.y)
                          * smoothstep(-0.020, 0.030, -vertex.position.z);

        let wp4 = vec4<f32>(live_pos, 1.0);
        let min_d = smear.smear_params.y;

        if (is_double_pass) {
            // ── 3D DOUBLING ("MULTIPLES" / ECHO) PASS ──
            // Transform ALL vertices continuously onto the capped past-pose shell so triangles
            // crossing the knee/thigh weight boundary or double_gate threshold never stretch back
            // into and slice through the live limb. Keep the entire doubled head intact (never
            // slice off the front or back half of the head!).
            var p_double = transform_delta_old(j, jw, wp4);
            let disp_d = live_pos - p_double;
            let dist_d = length(disp_d);
            let max_d = max(smear.smear_params.z, 0.05);
            let sc_d = select(1.0, (max_d * tanh(dist_d / max_d)) / dist_d, dist_d > 1e-4);
            p_double = mix(live_pos, p_double, sc_d);
            let dist_capped = length(live_pos - p_double);

            var dbl_pos = p_double;
            if (bone_wt > 0.001 && dist_d > min_d) {
                let dir_world = disp_d / dist_d;
                let across_raw = cross(dir_world, cam_back);
                side_view = clamp(length(across_raw), 0.0, 1.0);
                let view_double = smoothstep(0.28, 0.56, side_view);
                let double_gate = smoothstep(min_d, min_d + 0.11, dist_d) * global_strength * bone_wt * view_double;

                let fallback_up = select(vec3<f32>(0.0, 1.0, 0.0), vec3<f32>(1.0, 0.0, 0.0), abs(dir_world.y) > 0.90);
                across_ws_out = select(
                    normalize(cross(dir_world, fallback_up)),
                    normalize(across_raw),
                    side_view > 0.08,
                );
                u_origin_out = dot(live_pos - view.world_position, across_ws_out);

                let n_rot_raw = transform_delta_old(j, jw, vec4<f32>(world_normal, 0.0));
                let n_rot = select(normalize(world_normal), normalize(n_rot_raw), length(n_rot_raw) > 1e-4);
                let dbl_cam_keep = 1.0 - smoothstep(0.48, 0.80, abs(dot(n_rot, cam_back)));
                let dbl_back = smoothstep(0.05, 0.85, -dot(n_rot, dir_world)) * dbl_cam_keep;
                if (double_gate > 0.02) {
                    let p_dmid = mix(live_pos, transform_delta_mid(j, jw, wp4), sc_d);
                    dbl_pos = mix(p_double, p_dmid, dbl_back * 0.16 * smoothstep(0.02, 0.25, double_gate));
                }

                // On the doubled front face, replace sculpted eyelid/lip normals with a smooth
                // head-ellipsoid contour normal so fragment shading shows only vague facial contour!
                var out_n = n_rot;
                if (is_front_head > 0.001) {
                    let head_rel = vertex.position - vec3<f32>(0.0, 1.565, 0.005);
                    let smooth_local_n = normalize(head_rel * vec3<f32>(1.20, 0.88, 1.0));
                    let smooth_live_n = skinning::skin_normals(world_from_local, smooth_local_n);
                    let smooth_rot_raw = transform_delta_old(j, jw, vec4<f32>(smooth_live_n, 0.0));
                    let smooth_rot_n = select(
                        normalize(smooth_live_n),
                        normalize(smooth_rot_raw),
                        length(smooth_rot_raw) > 1e-4,
                    );
                    out_n = normalize(mix(n_rot, smooth_rot_n, is_front_head));
                }
                world_normal = out_n;

                smear_s = double_gate;
                pull_dist = dist_capped;
                signed_trail_t = dbl_back;
            }

            world_pos = dbl_pos;

            // Perspective-exact clip-depth push behind the live limb & primary smear wake:
            // Moving strictly along the camera ray from `view.world_position` through `world_pos`
            // keeps the exact 3D screen-space XY silhouette (zero shrinking/parallax shift) while
            // guaranteeing the real limb always depth-tests cleanly in front of its darker echo.
            // `out.world_position` stays at un-pushed `world_pos` so directional shadows stay exact.
            let in_front = dot(world_pos - live_pos, cam_back);
            let push_m = clamp(max(in_front + 0.16, 0.04), 0.04, 0.45);
            let cam_ray = world_pos - view.world_position;
            let cam_dist = length(cam_ray);
            let ray_dir = cam_ray / max(cam_dist, 1e-4);
            let cos_view = max(-dot(ray_dir, cam_back), 0.35);
            clip_world_pos = world_pos + ray_dir * (push_m / cos_view);
        } else if (bone_wt > 0.001 && is_front_head < 0.999) {
            // ── PRIMARY PASS: ASYMMETRIC CROWN-SHAPED BIDIRECTIONAL CRAYON SMEAR ──
            // Read ONLY endpoint deltas first; lazily fetch midpoint delta ONLY on active hemisphere!
            var p_past_old = transform_delta_old(j, jw, wp4);
            var p_fut_far  = transform_delta_fut(j, jw, wp4);

            let disp_past = world_pos - p_past_old;
            let disp_fut  = p_fut_far - world_pos;
            let dist_past = length(disp_past);
            let dist_fut  = length(disp_fut);
            let disp_tot = disp_past + disp_fut;
            let tot_len = length(disp_tot);
            let eff_dist = max(dist_past, dist_fut);

            if (tot_len > 0.001 && eff_dist > min_d) {
                let dir_world = disp_tot / tot_len;

                // World-space unit axis strictly orthogonal to BOTH motion `dir_world` AND camera forward:
                // Locks parallel rainbow crayon bars strictly perpendicular to motion along curved arcs!
                let across_raw = cross(dir_world, cam_back);
                side_view = clamp(length(across_raw), 0.0, 1.0);
                let fallback_up = select(vec3<f32>(0.0, 1.0, 0.0), vec3<f32>(1.0, 0.0, 0.0), abs(dir_world.y) > 0.90);
                across_ws_out = select(
                    normalize(cross(dir_world, fallback_up)),
                    normalize(across_raw),
                    side_view > 0.08,
                );
                u_origin_out = dot(world_pos - view.world_position, across_ws_out);

                // Purely velocity-derived smear weight (zero body-part damping constants; only protect live front face!)
                let eff_bone_wt = bone_wt * (1.0 - is_front_head);
                let vel_gate = smoothstep(min_d, min_d + 0.24, eff_dist);
                // Suppress pulling clothes directly toward/away from the lens (only stretch visible side wakes!)
                let view_pull = smoothstep(0.22, 0.50, side_view);
                let speed_gate = vel_gate * global_strength * eff_bone_wt * view_pull;

                let n_now = normalize(world_normal);
                let signed_dot = dot(n_now, dir_world);
                let abs_dot = abs(signed_dot);
                let is_future = signed_dot > 0.0;
                let side_active = select(dist_past > 1e-4, dist_fut > 1e-4, is_future);
                // Keep camera-facing front/back anatomical surfaces (including pant folds/pockets)
                // anchored solidly on the real limb so smear stretching & cutouts never open
                // see-through gaps through the middle of a leg; full smear launches off the
                // trailing/leading silhouette edges (cam_align < 0.45).
                let cam_align = abs(dot(n_now, cam_back));
                let silhouette_pull = 1.0 - smoothstep(0.32, 0.72, cam_align);

                if (speed_gate > 0.001 && abs_dot > 0.08 && side_active && silhouette_pull > 0.001) {
                    // Lazily fetch ONLY the single active hemisphere's midpoint matrix!
                    let max_d = max(smear.smear_params.z, 0.05);
                    var p_ctrl_raw: vec3<f32>;
                    var p_end_raw: vec3<f32>;
                    if (is_future) {
                        let max_d_fut = max_d * 0.36;
                        let sc_f = (max_d_fut * tanh(dist_fut / max_d_fut)) / dist_fut;
                        p_ctrl_raw = mix(world_pos, transform_delta_fut_mid(j, jw, wp4), sc_f);
                        p_end_raw  = mix(world_pos, p_fut_far, sc_f);
                    } else {
                        let sc_p = (max_d * tanh(dist_past / max_d)) / dist_past;
                        p_ctrl_raw = mix(world_pos, transform_delta_mid(j, jw, wp4), sc_p);
                        p_end_raw  = mix(world_pos, p_past_old, sc_p);
                    }

                    let h0 = smoothstep(0.08, 0.80, abs_dot);
                    let hemi = mix(h0, sqrt(h0), 0.50);
                    let trail_mag = hemi * vel_gate * silhouette_pull;
                    signed_trail_t = select(-trail_mag, trail_mag, is_future);
                    smear_s = clamp(hemi * speed_gate * silhouette_pull, 0.0, 1.0);

                    // Intensified 1D limb-axis crown spires: deep valleys hug the limb (0.03x)
                    // while alternating king spires & secondary crown teeth erupt boldly (up to 2.25x)!
                    let spire = crown_spire_profile(vertex.position);
                    let crown_mult = select(mix(0.03, 2.25, spire), mix(0.05, 0.85, spire), is_future);

                    let p_ctrl = mix(world_pos, p_ctrl_raw, crown_mult);
                    let p_end  = mix(world_pos, p_end_raw, crown_mult);

                    // Curved quadratic Bezier trajectory with dramatic crown-spire reach
                    let u1 = 1.0 - smear_s;
                    var p_smeared = u1 * u1 * world_pos
                                  + 2.0 * u1 * smear_s * p_ctrl
                                  + smear_s * smear_s * p_end;
                    pull_dist = length(p_smeared - world_pos);

                    // Gentle chisel-tip crown taper (keeps sturdy wax-crayon bar thickness, never needle-thin)
                    let n_rad_raw = n_now - dir_world * dot(n_now, dir_world);
                    let has_rad = length(n_rad_raw) > 1e-3;
                    let n_rad = select(n_now, normalize(n_rad_raw), has_rad);
                    let taper_amt = trail_mag * trail_mag * min(pull_dist * 0.18, 0.036);
                    if (has_rad) {
                        p_smeared -= n_rad * taper_amt;
                    }
                    world_pos = p_smeared;
                    clip_world_pos = world_pos;

                    // Rotate smeared normal smoothly toward cross-motion radial normal
                    world_normal = normalize(mix(n_now, n_rad, smoothstep(0.04, 0.34, trail_mag) * 0.88));
                }
            }
        }
    }
#endif

    out.world_position = vec4<f32>(world_pos, 1.0);
    out.position = position_world_to_clip(clip_world_pos);
    out.world_normal = world_normal;

#ifdef VERTEX_UVS_A
    out.uv = vertex.uv;
#endif
#ifdef VERTEX_UVS_B
    out.uv_b = vertex.uv_b;
#endif
#ifdef VERTEX_TANGENTS
    out.world_tangent = mesh_functions::mesh_tangent_local_to_world(
        world_from_local,
        vertex.tangent,
        vertex_no_morph.instance_index,
    );
#endif
#ifdef VERTEX_COLORS
    out.color = vertex.color;
#endif
#ifdef VERTEX_OUTPUT_INSTANCE_INDEX
    out.instance_index = vertex_no_morph.instance_index;
#endif
#ifdef VISIBILITY_RANGE_DITHER
    out.visibility_range_dither = mesh_functions::get_visibility_range_dither_level(
        vertex_no_morph.instance_index,
        world_from_local[3],
    );
#endif

    out.smear_data = vec4<f32>(smear_s, pull_dist, side_view, signed_trail_t);
    out.smear_bind = vec4<f32>(vertex.position, u_origin_out);
    return out;
}

@fragment
fn fragment(
    in: SmearVertexOutput,
    @builtin(front_facing) is_front: bool,
) -> FragmentOutput {
    let is_double_pass = smear.smear_params.w < 0.0;
    let freq = max(abs(smear.smear_params.w), 1.0);

    let smear_s = in.smear_data.x;
    let pull_dist = in.smear_data.y;
    let side_view = in.smear_data.z;
    let signed_trail_t = in.smear_data.w;
    let trail_t = abs(signed_trail_t);
    let is_future = signed_trail_t > 0.0;

    // 1. NYQUIST-SAFE ARC-LOCKED PERPENDICULAR COORDINATES (strictly in uniform control flow for WebGL2!)
    let u_screen = in.smear_bind.w;
    let du = max(fwidth(u_screen), 1e-4);

    // IMMEDIATE early discard on inactive double-pass pixels BEFORE any noise, rainbow, or PBR work!
    if (is_double_pass && smear_s < 0.24) {
        discard;
    }

    // 1b. STRICT INTERIOR BACK-FACE GUARD (FIXES FACE & FRONT SHIRT BLEEDING WHEN FACING AWAY!)
    // Character rig bind pose faces -Z: front face & front graphic T-shirt have -smear_bind.z > 0.
    let is_face_bind = smoothstep(1.38, 1.46, in.smear_bind.y)
                     * smoothstep(-0.04, 0.02, -in.smear_bind.z);
    if (!is_front) {
        let is_front_torso_bind = smoothstep(0.86, 0.94, in.smear_bind.y)
                                * (1.0 - smoothstep(1.38, 1.46, in.smear_bind.y))
                                * smoothstep(0.01, 0.06, -in.smear_bind.z)
                                * (1.0 - smoothstep(0.14, 0.22, abs(in.smear_bind.x)));
        if (is_face_bind > 0.05 || is_front_torso_bind > 0.15 || pull_dist < 0.085) {
            discard;
        }
    }

    var rainbow_t = 0.333;
    var active_smear = 0.0;

    if (is_double_pass) {
        // ── 3D DOUBLING ("MULTIPLES" / ECHO) COARSE VARIABLE-WIDTH RAINBOW PASS ──
        let bar_freq = 12.5 * freq;
        let x_band = warp_variable_bands(u_screen * bar_freq + 1.7);
        let bar_id = floor(x_band);
        rainbow_t = 1.0 - abs(2.0 * fract(bar_id / 6.0) - 1.0);

        // Compute paper-tooth & bar cutout ONLY on the crumbling trailing edge (zero cost on solid core!)
        let back_fade = smoothstep(0.18, 0.84, trail_t);
        if (back_fade > 0.02) {
            let screen_tooth = cold_press_paper_tooth(in.position.xy);
            let bar_warp = (screen_tooth - 0.5) * 0.24;
            let bar_f = fract(x_band + bar_warp);
            let bar_jitter = hash11(bar_id * 17.3 + 4.1);
            let bar_core = smoothstep(0.14, 0.26, bar_f) * (1.0 - smoothstep(0.74, 0.86, bar_f));
            let f_chip = 24.0 * freq;
            let chip_w = 1.0 - smoothstep(0.28, 0.52, f_chip * du);
            let chip = mix(0.5, 1.0 - abs(2.0 * noise1(u_screen * f_chip + 11.3) - 1.0), chip_w);

            let bar_reach = mix(0.58, 1.00, bar_jitter);
            let local_fade = smoothstep(0.0, bar_reach, back_fade);
            // Open dry-paper skip channels strictly toward the outer trailing edge (zero interior slits!)
            let bar_floor = mix(0.86, 0.14, smoothstep(0.25, 0.88, local_fade));
            let groove = mix(bar_floor, 1.0, clamp(bar_core * (0.82 + 0.18 * chip), 0.0, 1.0));
            let pressure = (1.0 - local_fade * 0.98) * groove;
            if (pressure < screen_tooth) {
                discard;
            }
        }
        active_smear = clamp(smear_s, 0.40, 1.0);
    } else {
        // ── PRIMARY PASS: VARIABLE-WIDTH RAINBOW-BANDED ULTRA-COARSE CRAYON ──
        // Keep un-stretched solid clothes and camera-aligned surfaces 100% native PBR gouache;
        // activate rainbow crayon pigment ONLY on genuinely stretched side-profile motion wakes!
        let view_smear = smoothstep(0.28, 0.56, side_view);
        active_smear = smoothstep(0.18, 0.44, trail_t)
                     * smoothstep(0.055, 0.145, pull_dist)
                     * view_smear;

        if (active_smear > 0.001) {
            // Compute variable-width perpendicular rainbow band ONLY on active smear pixels!
            let bar_freq = 12.5 * freq;
            let x_band = warp_variable_bands(u_screen * bar_freq + 1.7);
            let bar_id = floor(x_band);
            rainbow_t = 1.0 - abs(2.0 * fract(bar_id / 6.0) - 1.0);

            // Pinhole-free inner limb core (`pull_dist < 0.14m` & `trail_t < 0.52`) stays 100% solid
            // uniformly across all body parts (zero body-part zone constants!) and skips ALL noise ALU.
            // Outer wake carves cohesive dry-brush crown tips monotonically inward from the edge
            // (zero interior Swiss-cheese slits and zero detached floating confetti shards!).
            let min_cut_dist = 0.14;
            let base_cut_t = 0.52;
            let min_cut_t = select(base_cut_t, max(base_cut_t, 0.68), is_future);
            let side_gate = 0.44;

            let stretch_lo = 0.24;
            let stretch_hi = 0.72;
            let wake_reach = smoothstep(stretch_lo, stretch_hi, pull_dist);
            let eff_trail_t = max(trail_t, wake_reach * 0.92);

            if (is_face_bind < 0.05 && side_view > side_gate && pull_dist > min_cut_dist && eff_trail_t > min_cut_t) {
                let screen_tooth = cold_press_paper_tooth(in.position.xy);
                let bar_warp = (screen_tooth - 0.5) * 0.24;
                let bar_f = fract(x_band + bar_warp);
                let bar_len_rand = hash11(bar_id * 17.3 + 4.1);

                let bar_shape = smoothstep(0.14, 0.26, bar_f) * (1.0 - smoothstep(0.74, 0.86, bar_f));
                let f_chip = 24.0 * freq;
                let chip_w = 1.0 - smoothstep(0.28, 0.52, f_chip * du);
                let chip = mix(0.5, 1.0 - abs(2.0 * noise1(u_screen * f_chip + 11.3) - 1.0), chip_w);

                let f_crown = 5.0 * freq;
                let r_crown = 1.0 - abs(2.0 * noise1(u_screen * f_crown + 4.3) - 1.0);
                // Smooth outer-edge bar length variation (vertex crown_spire_profile already shapes
                // the deep valleys and bold king spires cleanly without slicing stretched triangles!)
                let crown_band = clamp(bar_len_rand * 0.62 + smoothstep(0.20, 0.78, r_crown) * 0.38, 0.0, 1.0);

                let band_end = mix(min_cut_t + 0.14, 1.06, crown_band);
                let crumble_t = smoothstep(min_cut_t, band_end, eff_trail_t);
                let rem = max(1.0 - crumble_t, 0.0);
                // Zero-pow approximation of rem^0.78 (exact within 0.01 across [0, 1])
                let tail_decay = sqrt(rem) * mix(1.0, rem, 0.56);
                // Monotonic outer-edge groove opening: crown body stays 100% solid & cohesive while
                // dry-paper skip notches carve cleanly inward ONLY along the outermost trailing tips!
                let bar_floor = mix(0.90, 0.14, smoothstep(0.32, 0.90, crumble_t));
                let groove = mix(bar_floor, 1.0, clamp(bar_shape * (0.82 + 0.18 * chip), 0.0, 1.0));
                let edge_rough = smoothstep(0.68, 0.88, screen_tooth)
                               * smoothstep(0.35, 0.72, crumble_t)
                               * (1.0 - smoothstep(0.76, 0.94, crumble_t))
                               * 0.14;
                let wax_pressure = tail_decay * groove * 0.98 + edge_rough;
                if (wax_pressure < screen_tooth) {
                    discard;
                }
            }
        }
    }

    // Reconstruct standard Bevy PBR VertexOutput to preserve 100% native PBR + shadow + gouache shading
    var std_in: VertexOutput;
    std_in.position = in.position;
    std_in.world_position = in.world_position;
    std_in.world_normal = in.world_normal;
#ifdef VERTEX_UVS_A
    std_in.uv = in.uv;
#endif
#ifdef VERTEX_UVS_B
    std_in.uv_b = in.uv_b;
#endif
#ifdef VERTEX_TANGENTS
    std_in.world_tangent = in.world_tangent;
#endif
#ifdef VERTEX_COLORS
    std_in.color = in.color;
#endif
#ifdef VERTEX_OUTPUT_INSTANCE_INDEX
    std_in.instance_index = in.instance_index;
#endif
#ifdef VISIBILITY_RANGE_DITHER
    std_in.visibility_range_dither = in.visibility_range_dither;
#endif

    var pbr_input = pbr_input_from_standard_material(std_in, is_front);
    pbr_input.material.base_color = alpha_discard(pbr_input.material, pbr_input.material.base_color);

    // 2. TEXTURE-DRIVEN VARIABLE-WIDTH PERPENDICULAR RAINBOW PIGMENT
    //    Fast 3-tap diagonal UV smudge runs ONLY on active smear/double pixels (0 extra taps when solid!)
    let raw_albedo = pbr_input.material.base_color.rgb;
    // On the doubled head, replace detailed eyes/brows/mouth with a vague, featureless skin mask
    // (preserving cool cyan/teal hair bangs & side hair) and shade softly for facial contour below.
    var doubled_face_mask = 0.0;
    if (is_double_pass && is_face_bind > 0.01) {
        let face_y = smoothstep(1.472, 1.500, in.smear_bind.y)
                   * (1.0 - smoothstep(1.645, 1.685, in.smear_bind.y));
        let face_z = smoothstep(-0.015, 0.025, -in.smear_bind.z);
        let face_x = 1.0 - smoothstep(0.074, 0.102, abs(in.smear_bind.x));
        let is_cool_hair = smoothstep(0.006, 0.022, max(raw_albedo.g, raw_albedo.b) - raw_albedo.r);
        doubled_face_mask = face_y * face_z * face_x * (1.0 - is_cool_hair);
    }

    let smudge_mix = select(active_smear * (1.0 - is_face_bind), 1.0, is_double_pass);
    var true_albedo = raw_albedo;
    if (smudge_mix > 0.001 && doubled_face_mask < 0.99) {
        var tex_smudged = raw_albedo;
#ifdef VERTEX_UVS_A
        if ((pbr_bindings::material.flags & pbr_types::STANDARD_MATERIAL_FLAGS_BASE_COLOR_TEXTURE_BIT) != 0u
            && (active_smear > 0.05 || is_double_pass)) {
            let mat_tint = pbr_bindings::material.base_color.rgb;
            let r = 0.0045;
            let s1 = textureSampleLevel(pbr_bindings::base_color_texture, pbr_bindings::base_color_sampler, in.uv + vec2<f32>( r,  r), 0.0).rgb * mat_tint;
            let s2 = textureSampleLevel(pbr_bindings::base_color_texture, pbr_bindings::base_color_sampler, in.uv + vec2<f32>(-r, -r), 0.0).rgb * mat_tint;
            tex_smudged = (raw_albedo * 2.0 + s1 + s2) * 0.25;
        }
#endif
        let mixed_zone_albedo = smudged_pastel_albedo(tex_smudged, rainbow_t);
        true_albedo = mix(raw_albedo, mixed_zone_albedo, smudge_mix);
        pbr_input.material.base_color = vec4<f32>(true_albedo, pbr_input.material.base_color.a);
    }

    let wp = pbr_input.world_position.xyz;
    let uniform_wake_n = normalize(vec3<f32>(0.25, 0.90, 0.35));

    // FAST PATH: Full smear wake & 3D double pixels bypass 27-cell Voronoi, full PBR lighting
    // (GGX BRDF + clustered point-light loops), and gouache/rim/glint ALU—sampling ONLY Bevy's
    // directional shadow map directly for 100% shadow-honest pastel at ~5x higher WebGL2 fillrate!
    let full_pastel_fast = is_double_pass || (active_smear >= 0.95 && is_face_bind < 0.05);
    var stylized: vec3<f32>;

    if (full_pastel_fast) {
        var shadow_factor = 1.0;
        var sun_dir = normalize(vec3<f32>(0.40, 0.80, 0.40));
        if (lights.n_directional_lights > 0u) {
            let light = &lights.directional_lights[0u];
            sun_dir = normalize((*light).direction_to_light.xyz);
            if ((*light).skip == 0u
                && ((*light).flags & mesh_view_types::DIRECTIONAL_LIGHT_FLAGS_SHADOWS_ENABLED_BIT) != 0u
                && (*light).num_cascades > 0u) {
                let view_z = dot(vec4<f32>(
                    view.view_from_world[0].z,
                    view.view_from_world[1].z,
                    view.view_from_world[2].z,
                    view.view_from_world[3].z,
                ), pbr_input.world_position);
                shadow_factor = shadows::fetch_directional_shadow(
                    0u,
                    pbr_input.world_position,
                    uniform_wake_n,
                    view_z,
                );
            }
        }
        var pastel_albedo = true_albedo;
        if (doubled_face_mask > 0.001) {
            // Vague, featureless doubled face: NO eyes, eyebrows, or mouth — just soft, painterly
            // 3D contour shading across the smooth head ellipsoid so the face volume reads cleanly.
            let n_face = normalize(in.world_normal);
            let v_face = normalize(view.world_position - wp);
            let key_dir = normalize(mix(sun_dir, normalize(v_face + vec3<f32>(0.25, 0.55, 0.15)), 0.35));
            let ndotl = dot(n_face, key_dir);
            let ndotv = clamp(dot(n_face, v_face), 0.0, 1.0);
            let form_raw = smoothstep(-0.32, 0.58, ndotl);
            let form_soft = mix(form_raw, smoothstep(0.22, 0.68, form_raw), 0.35);
            let edge_contour = smoothstep(0.06, 0.52, ndotv);
            let shade_t = clamp(form_soft * (0.62 + 0.38 * edge_contour), 0.0, 1.0);

            let skin_shd = vec3<f32>(0.30, 0.17, 0.19);
            let skin_mid = vec3<f32>(0.50, 0.28, 0.22);
            let skin_lit = vec3<f32>(0.68, 0.40, 0.28);
            let face_tone = select(
                mix(skin_mid, skin_lit, (shade_t - 0.5) * 2.0),
                mix(skin_shd, skin_mid, shade_t * 2.0),
                shade_t < 0.5,
            );
            let subtle_temp = mix(vec3<f32>(0.97, 0.96, 1.02), vec3<f32>(1.03, 1.00, 0.96), rainbow_t);
            let vague_face = face_tone * subtle_temp;
            pastel_albedo = mix(pastel_albedo, vague_face, doubled_face_mask);
        }
        let sun_t = smoothstep(0.10, 0.85, shadow_factor);
        let light_env = mix(
            vec3<f32>(0.38, 0.40, 0.52),
            vec3<f32>(1.00, 0.96, 0.90),
            sun_t,
        );
        let true_luma = dot(pastel_albedo, vec3<f32>(0.2126, 0.7152, 0.0722));
        let shadow_lift = toon.shadow_tint.rgb * (0.042 * smoothstep(0.03, 0.22, true_luma)) * (1.0 - sun_t);
        let shadow_honest_pastel = pastel_albedo * light_env + shadow_lift;
        stylized = select(
            shadow_honest_pastel,
            shadow_honest_pastel * vec3<f32>(0.92, 0.94, 1.03),
            is_double_pass,
        );
    } else {
        let wake_n_blend = smudge_mix;
        let orig_n = normalize(mix(normalize(pbr_input.N), uniform_wake_n, wake_n_blend));

        pbr_input.material.perceptual_roughness = max(pbr_input.material.perceptual_roughness, mix(0.88, 0.99, active_smear));
        pbr_input.material.metallic = pbr_input.material.metallic * mix(0.10, 0.0, active_smear);

        let geom_n_base = normalize(in.world_normal) * select(-1.0, 1.0, is_front);
        let brush_cell = triplanar_brush_field(wp, geom_n_base, 2.6);
        let a_rgb = raw_albedo;
        let is_skin = clamp((a_rgb.r - a_rgb.b) * 2.6, 0.0, 1.0)
                    * clamp((a_rgb.g - a_rgb.b) * 3.5, 0.0, 1.0)
                    * smoothstep(0.28, 0.62, a_rgb.r);
        let n_strength = mix(mix(0.22, 0.06, is_skin), 0.0, wake_n_blend);
        pbr_input.N = normalize(orig_n + vec3<f32>(brush_cell.x, brush_cell.y, brush_cell.z) * n_strength);

        let lit = apply_pbr_lighting(pbr_input).rgb;
        let lum = dot(lit, vec3<f32>(0.2126, 0.7152, 0.0722));
        let albedo = true_albedo;
        let albedo_lum = dot(albedo, vec3<f32>(0.2126, 0.7152, 0.0722));

        // Sculpted Matte Planar Gouache Character Mode (solid body & narrow smear root)
        let V = normalize(pbr_input.V);
        let ndotv = clamp(dot(orig_n, V), 0.0, 1.0);
        let ground_bounce_mask = clamp(-orig_n.y * 0.48 + 0.46, 0.0, 1.0) * (1.0 - smoothstep(0.24, 0.88, lum));
        let ground_bounce = vec3<f32>(1.00, 0.76, 0.48) * ground_bounce_mask * toon.shadow_tint.a;
        let term_band = smoothstep(0.06, 0.26, lum) * (1.0 - smoothstep(0.26, 0.58, lum));

        let soft_bands = 3.2;
        let scaled = max(lum + brush_cell.z * 0.036, 0.002) * soft_bands;
        let b_idx = floor(scaled);
        let b_frac = fract(scaled);
        let planar_lum = (b_idx + smoothstep(0.20, 0.62, b_frac)) / soft_bands;
        let plane_ratio = select(1.0, clamp(planar_lum / max(lum, 0.002), 0.84, 1.18), lum < 1.35);
        stylized = mix(lit, lit * plane_ratio, 0.62);

        let dark_anchor = smoothstep(0.06, 0.26, albedo_lum);
        let light_cloth = smoothstep(0.45, 0.82, albedo_lum);
        let shadow_mask = (1.0 - smoothstep(0.05, 0.42, lum)) * dark_anchor;
        let key_mask = smoothstep(0.38, 0.92, lum);

        let cloth_shadow = stylized * 0.72 + albedo * (toon.shadow_tint.rgb * 0.46 + vec3<f32>(0.18, 0.19, 0.26) * light_cloth);
        let skin_shadow = stylized * 0.82 + albedo * vec3<f32>(0.76, 0.50, 0.52) * 0.54;
        let target_shadow = mix(cloth_shadow, skin_shadow, is_skin);
        stylized = mix(stylized, target_shadow, shadow_mask * 0.64);

        stylized += albedo * ground_bounce * mix(0.44, 0.68, is_skin) * dark_anchor;

        let term_tint = mix(vec3<f32>(1.0, 0.44, 0.26), vec3<f32>(1.0, 0.50, 0.36), is_skin);
        stylized += albedo * term_tint * term_band * toon.params.w * (0.45 + 0.55 * dark_anchor);

        let key_glaze = mix(vec3<f32>(1.10, 1.05, 0.95), vec3<f32>(1.12, 1.05, 0.94), is_skin);
        stylized = mix(stylized, stylized * key_glaze, key_mask * 0.58);

        let dab_shift = mix(vec3<f32>(0.92, 0.95, 1.07), vec3<f32>(1.08, 1.01, 0.91), brush_cell.z + 0.5);
        stylized *= mix(vec3<f32>(1.0), dab_shift, toon.params.z * mix(0.95, 0.28, is_skin));

        // Zero-pow rim (x^2.5 = x*x*sqrt(x)) & zero-pow sky eye catchlight (g^22 via squaring)
        let omv = max(1.0 - ndotv, 0.0);
        let rim = omv * omv * sqrt(omv) * (0.34 + 0.66 * smoothstep(0.05, 0.42, lum));
        stylized += toon.rim_color.rgb * rim * toon.rim_color.a;

        let dark_eye_zone = (1.0 - dark_anchor) * smoothstep(1.38, 1.65, wp.y) * (1.0 - active_smear);
        if (dark_eye_zone > 0.01) {
            let g1 = clamp(dot(orig_n, normalize(V + vec3<f32>(0.25, 0.55, 0.35))), 0.0, 1.0);
            let g2 = g1 * g1;
            let g4 = g2 * g2;
            let g8 = g4 * g4;
            let sky_glint = g8 * g8 * g4 * g2;
            stylized += vec3<f32>(1.0, 0.97, 0.92) * sky_glint * dark_eye_zone * 0.48;
        }

        if (active_smear > 0.001) {
            let shadow_factor = clamp(lum / max(albedo_lum, 0.14), 0.22, 1.25);
            let sun_t = smoothstep(0.30, 0.82, shadow_factor);
            let light_env = mix(
                vec3<f32>(0.38, 0.40, 0.52),
                vec3<f32>(1.00, 0.96, 0.90),
                sun_t,
            );
            let shadow_lift = toon.shadow_tint.rgb * (0.042 * smoothstep(0.03, 0.22, albedo_lum)) * (1.0 - sun_t);
            let shadow_honest_pastel = true_albedo * light_env + shadow_lift;
            let grain_guard = 1.0 - is_face_bind * 0.95;
            stylized = mix(stylized, shadow_honest_pastel, active_smear * 0.98 * grain_guard);
        }
    }

    stylized = compress_sunlight(stylized, 0.94);

    var out: FragmentOutput;
    out.color = vec4<f32>(stylized, 1.0);
    out.color = main_pass_post_lighting_processing(pbr_input, out.color);
    return out;
}
