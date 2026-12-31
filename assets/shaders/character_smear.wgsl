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
    skinning,
    forward_io::{Vertex, VertexOutput, FragmentOutput},
    view_transformations::position_world_to_clip,
    pbr_fragment::pbr_input_from_standard_material,
    pbr_functions::{alpha_discard, apply_pbr_lighting, main_pass_post_lighting_processing},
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
    /// Bind-pose object position (meters) for 100% swim-free gouache regions & hand/face/torso guards
    @location(9) smear_bind: vec3<f32>,
    /// xyz: world-space unit axis strictly perpendicular to BOTH motion AND camera forward;
    /// w: translation-invariant perpendicular origin coordinate `u_origin` locked along curved Bezier arcs!
    @location(10) smear_across: vec4<f32>,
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
    let n = vec2<f32>(
        dot(p, vec2<f32>(127.1, 311.7)),
        dot(p, vec2<f32>(269.5, 183.3)),
    );
    return fract(sin(n) * 43758.5453);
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

/// 3-octave rotated ULTRA-COARSE cold-press pastel/crayon paper tooth in screen pixels
/// (~14px macro paper nubs + ~6.5px chunky wax grit + ~3.5px rough tooth). Bold, unmistakable
/// rough crayon texture that stays coarse and tactile right through Kuwahara post-processing!
fn cold_press_paper_tooth(px: vec2<f32>) -> f32 {
    let p0 = px * 0.072;
    let r1 = vec2<f32>(px.x * 0.80 - px.y * 0.60, px.x * 0.60 + px.y * 0.80);
    let p1 = r1 * 0.155 + vec2<f32>(17.3, 9.1);
    let r2 = vec2<f32>(px.x * 0.32 - px.y * 0.95, px.x * 0.95 + px.y * 0.32);
    let p2 = r2 * 0.29 + vec2<f32>(41.7, 23.4);
    let n0 = value_noise2(p0);
    let n1 = value_noise2(p1);
    let n2 = value_noise2(p2);
    return smoothstep(0.26, 0.74, n0 * 0.50 + n1 * 0.34 + n2 * 0.16);
}

/// 4-stop linear-RGB rainbow ramp evaluated strictly from a quantized perpendicular band `t` in [0, 1].
fn rainbow_ramp4(c0: vec3<f32>, c1: vec3<f32>, c2: vec3<f32>, c3: vec3<f32>, t: f32) -> vec3<f32> {
    let s = clamp(t, 0.0, 1.0) * 3.0;
    if (s < 1.0) {
        return mix(c0, c1, s);
    }
    if (s < 2.0) {
        return mix(c1, c2, s - 1.0);
    }
    return mix(c2, c3, s - 2.0);
}

/// Maps each 3D garment zone + quantized perpendicular rainbow index `rainbow_t` to a pure,
/// rich linear-RGB wax-crayon stick color (zero UV noise bleed or muddy grey-brown clashes).
/// Because `rainbow_t` depends ONLY on perpendicular `bar_id`, every streak holds ONE pure
/// unbroken crayon color along the entire moving direction while stepping like a rainbow across it!
fn smudged_pastel_albedo(bind_pos: vec3<f32>, rainbow_t: f32) -> vec3<f32> {
    let y = bind_pos.y;
    let ax = abs(bind_pos.x);

    // Rich true-linear-RGB harmonious crayon rainbows per garment family:
    // Lower body (pants + socks + sneakers): deep crimson -> scarlet -> vibrant vermilion -> golden tangerine
    let pants_rainbow = rainbow_ramp4(
        vec3<f32>(0.50, 0.042, 0.024),
        vec3<f32>(0.70, 0.095, 0.030),
        vec3<f32>(0.82, 0.215, 0.036),
        vec3<f32>(0.88, 0.390, 0.048),
        rainbow_t,
    );
    // Upper torso (bomber jacket + white tee): burnt amber -> golden ochre -> bright marigold -> warm sunlit gold
    let jacket_rainbow = rainbow_ramp4(
        vec3<f32>(0.68, 0.220, 0.030),
        vec3<f32>(0.80, 0.410, 0.042),
        vec3<f32>(0.88, 0.560, 0.068),
        vec3<f32>(0.90, 0.690, 0.165),
        rainbow_t,
    );
    // Arms / sleeves / gloves: warm burnt sienna -> ochre amber -> golden tan -> honey gold
    let sleeve_rainbow = rainbow_ramp4(
        vec3<f32>(0.48, 0.165, 0.042),
        vec3<f32>(0.66, 0.295, 0.060),
        vec3<f32>(0.80, 0.455, 0.095),
        vec3<f32>(0.86, 0.580, 0.160),
        rainbow_t,
    );
    // Head / cyan hair: deep cerulean -> vivid turquoise -> bright aqua -> luminous seafoam-mint
    let hair_rainbow = rainbow_ramp4(
        vec3<f32>(0.024, 0.285, 0.520),
        vec3<f32>(0.042, 0.520, 0.620),
        vec3<f32>(0.095, 0.665, 0.640),
        vec3<f32>(0.210, 0.785, 0.685),
        rainbow_t,
    );

    // Clean, cohesive garment zone transitions (shoes/socks flow directly into pants rainbow!)
    var mixed = mix(pants_rainbow, jacket_rainbow, smoothstep(0.86, 1.04, y));
    mixed = mix(mixed, hair_rainbow, smoothstep(1.36, 1.46, y));

    // Full arm/forearm/hand coverage so sleeves & hand echoes never inherit red pants pigment!
    let arm_zone = smoothstep(0.18, 0.26, ax)
                 * smoothstep(0.48, 0.62, y)
                 * (1.0 - smoothstep(1.36, 1.46, y));
    mixed = mix(mixed, sleeve_rainbow, arm_zone);
    return mixed;
}

fn voronoi_brush_plane(uv: vec2<f32>) -> vec3<f32> {
    let n = floor(uv);
    let f = fract(uv);
    var best_d = 8.0;
    var best_id = vec2<f32>(0.0);

    for (var j = -1; j <= 1; j = j + 1) {
        for (var i = -1; i <= 1; i = i + 1) {
            let g = vec2<f32>(f32(i), f32(j));
            let cell = n + g;
            let o = hash22(cell);
            let r = g + o - f;
            let d = r.x * r.x * 0.48 + r.y * r.y * 1.55;
            if (d < best_d) {
                best_d = d;
                best_id = hash22(cell + vec2<f32>(13.7, 29.3));
            }
        }
    }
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
        out.smear_bind = vertex.position;
        out.smear_across = vec4<f32>(0.0, 1.0, 0.0, 0.0);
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

    var smear_s = 0.0;
    var pull_dist = 0.0;
    var side_view = 0.0;
    var signed_trail_t = 0.0;
    var across_ws_out = vec3<f32>(0.0, 1.0, 0.0);
    var u_origin_out = 0.0;

    // Constant per-frame camera optical axis (+Z in view space) for translation-invariant
    // perpendicular rainbow streak coordinates locked smoothly along curved Bezier arcs.
    let cam_back = normalize(vec3<f32>(
        view.view_from_world[0].z,
        view.view_from_world[1].z,
        view.view_from_world[2].z,
    ));

#ifdef SKINNED
    if (global_strength > 0.001) {
        let j0 = min(vertex.joint_indices.x, 23u);
        let j1 = min(vertex.joint_indices.y, 23u);
        let j2 = min(vertex.joint_indices.z, 23u);
        let j3 = min(vertex.joint_indices.w, 23u);
        let jw = vertex.joint_weights;

        let m_mid = jw.x * smear.delta_mid[j0]
                  + jw.y * smear.delta_mid[j1]
                  + jw.z * smear.delta_mid[j2]
                  + jw.w * smear.delta_mid[j3];
        let m_old = jw.x * smear.delta_old[j0]
                  + jw.y * smear.delta_old[j1]
                  + jw.z * smear.delta_old[j2]
                  + jw.w * smear.delta_old[j3];
        let bone_wt = jw.x * get_joint_weight(j0)
                    + jw.y * get_joint_weight(j1)
                    + jw.z * get_joint_weight(j2)
                    + jw.w * get_joint_weight(j3);

        // Protect front eyes/nose/mouth cleanly while freeing crown, side bangs & back hair!
        let is_front_head = smoothstep(1.42, 1.47, vertex.position.y)
                          * smoothstep(-0.020, 0.030, vertex.position.z);

        if (is_double_pass) {
            // ── 3D DOUBLING ("MULTIPLES" / ECHO) PASS (inspired by Arcane photo-2.jpg) ──
            // Renders a crisp, 100% opaque drybrush-carved second silhouette offset behind
            // fast-moving limbs, hands, sneakers, and hair while stationary parts stay single.
            var p_dmid = (m_mid * vec4<f32>(world_pos, 1.0)).xyz;
            var p_double = (m_old * vec4<f32>(world_pos, 1.0)).xyz;
            let disp_d = world_pos - p_double;
            let dist_d = length(disp_d);

            if (dist_d > 0.001 && bone_wt > 0.001) {
                let dir_world = disp_d / dist_d;
                let max_d = max(smear.smear_params.z, 0.05);
                let sc_d = (max_d * tanh(dist_d / max_d)) / dist_d;
                p_dmid = mix(world_pos, p_dmid, sc_d);
                p_double = mix(world_pos, p_double, sc_d);
                let dist_capped = length(world_pos - p_double);

                // Suppress front face 100% so eyes/nose/mouth never double; cyan hair & fast limbs echo cleanly
                let eff_bone_wt = bone_wt * (1.0 - is_front_head);
                let min_d = smear.smear_params.y;
                let double_gate = smoothstep(min_d, min_d + 0.11, dist_d) * global_strength * eff_bone_wt;

                let across_raw = cross(dir_world, cam_back);
                side_view = clamp(length(across_raw), 0.0, 1.0);
                let fallback_up = select(vec3<f32>(0.0, 1.0, 0.0), vec3<f32>(1.0, 0.0, 0.0), abs(dir_world.y) > 0.90);
                across_ws_out = select(
                    normalize(cross(dir_world, fallback_up)),
                    normalize(across_raw),
                    side_view > 0.08,
                );
                u_origin_out = dot(world_pos - view.world_position, across_ws_out);

                // Rotate normal into the offset echo pose and encode trailing-edge mask in signed_trail_t
                // so the doubled silhouette stays solid/clean on its core & leading contour while
                // feathering crisply with drybrush bristles ONLY along its trailing edge!
                let n_rot_raw = (m_old * vec4<f32>(world_normal, 0.0)).xyz;
                let n_rot = select(normalize(world_normal), normalize(n_rot_raw), length(n_rot_raw) > 1e-4);
                let dbl_back = smoothstep(0.05, 0.85, -dot(n_rot, dir_world));
                world_pos = mix(p_double, p_dmid, dbl_back * 0.16);
                world_normal = n_rot;

                // Encode double_gate in smear_s (.x), capped offset in pull_dist (.y), trailing edge in signed_trail_t (.w)
                smear_s = double_gate;
                pull_dist = dist_capped;
                signed_trail_t = dbl_back;
            }
        } else {
            // ── PRIMARY PASS: ASYMMETRIC CROWN-SHAPED BIDIRECTIONAL DRYBRUSH SMEAR ──
            let m_fmid = jw.x * smear.delta_fut_mid[j0]
                       + jw.y * smear.delta_fut_mid[j1]
                       + jw.z * smear.delta_fut_mid[j2]
                       + jw.w * smear.delta_fut_mid[j3];
            let m_fut = jw.x * smear.delta_fut[j0]
                      + jw.y * smear.delta_fut[j1]
                      + jw.z * smear.delta_fut[j2]
                      + jw.w * smear.delta_fut[j3];

            var p_past_mid = (m_mid * vec4<f32>(world_pos, 1.0)).xyz;
            var p_past_old = (m_old * vec4<f32>(world_pos, 1.0)).xyz;
            var p_fut_mid  = (m_fmid * vec4<f32>(world_pos, 1.0)).xyz;
            var p_fut_far  = (m_fut * vec4<f32>(world_pos, 1.0)).xyz;

            let disp_past = world_pos - p_past_old;
            let disp_fut  = p_fut_far - world_pos;
            let dist_past = length(disp_past);
            let dist_fut  = length(disp_fut);
            // Central-difference tangent (P_fut - P_past) gives 2nd-order accurate instantaneous motion axis!
            let disp_tot = disp_past + disp_fut;
            let tot_len = length(disp_tot);
            let eff_dist = max(dist_past, dist_fut);

            if (tot_len > 0.001 && eff_dist > 0.001 && bone_wt > 0.001) {
                let dir_world = disp_tot / tot_len;

                // Smooth saturating asymptotic caps: future direction strictly shorter (~36%) than past wake!
                let max_d = max(smear.smear_params.z, 0.05);
                if (dist_past > 1e-4) {
                    let sc_p = (max_d * tanh(dist_past / max_d)) / dist_past;
                    p_past_mid = mix(world_pos, p_past_mid, sc_p);
                    p_past_old = mix(world_pos, p_past_old, sc_p);
                }
                let max_d_fut = max_d * 0.36;
                if (dist_fut > 1e-4) {
                    let sc_f = (max_d_fut * tanh(dist_fut / max_d_fut)) / dist_fut;
                    p_fut_mid = mix(world_pos, p_fut_mid, sc_f);
                    p_fut_far = mix(world_pos, p_fut_far, sc_f);
                }

                // Moderately damp loose waist belt hem so torso flows cleanly into hips without stray spikes
                let is_waist_hem = smoothstep(0.85, 0.92, vertex.position.y)
                                 * (1.0 - smoothstep(1.03, 1.12, vertex.position.y))
                                 * (1.0 - smoothstep(0.14, 0.21, abs(vertex.position.x)));
                let eff_bone_wt = bone_wt * (1.0 - is_front_head) * (1.0 - is_waist_hem * 0.68);

                let min_d = smear.smear_params.y;
                let vel_gate = smoothstep(min_d, min_d + 0.18, eff_dist);
                let speed_gate = vel_gate * global_strength * eff_bone_wt;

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

                // BIDIRECTIONAL SMEAR SPLIT:
                // - Trailing hemisphere (`signed_dot < -0.10`): long irregular crown-shaped past wake
                // - Leading hemisphere  (`signed_dot > +0.10`): shorter, tauter predicted-future lead
                // - Equatorial core     (`|signed_dot| <= 0.10`): anchored at P_now so the pose stays grounded!
                let n_now = normalize(world_normal);
                let signed_dot = dot(n_now, dir_world);
                let abs_dot = abs(signed_dot);
                let is_future = signed_dot > 0.0;
                let side_active = select(dist_past > 1e-4, dist_fut > 1e-4, is_future);

                if (speed_gate > 0.001 && abs_dot > 0.10 && side_active) {
                    let hemi = pow(smoothstep(0.10, 0.90, abs_dot), 1.08);
                    let trail_mag = hemi * vel_gate;
                    signed_trail_t = select(-trail_mag, trail_mag, is_future);
                    smear_s = clamp(hemi * speed_gate, 0.0, 1.0);

                    // Front/back-invariant 1D LIMB-AXIS CHISEL-TIP CRAYON CROWN profile:
                    // Terraced, blunter peaks with clean valleys give chunky oil-pastel swipes
                    // instead of sharp brush needles, while preserving bold irregular crown lengths.
                    let is_arm_zone = smoothstep(0.18, 0.24, abs(vertex.position.x))
                                    * smoothstep(0.65, 0.80, vertex.position.y)
                                    * (1.0 - smoothstep(1.38, 1.46, vertex.position.y));
                    let side_phase = select(0.0, 0.37, vertex.position.x < 0.0);
                    let limb_axis = mix(
                        vertex.position.y,
                        abs(vertex.position.x) * 0.65 + vertex.position.y * 0.75,
                        is_arm_zone,
                    ) + side_phase;
                    let peak_a = 1.0 - abs(2.0 * noise1(limb_axis * 8.0 + 1.3) - 1.0);
                    let peak_b = 1.0 - abs(2.0 * noise1(limb_axis * 13.5 + 7.9) - 1.0);
                    let raw_peak = max(peak_a, peak_b * 0.82);
                    let spire = mix(pow(raw_peak, 1.55), smoothstep(0.24, 0.72, raw_peak), 0.55);
                    let crown_mult = select(mix(0.08, 1.54, spire), mix(0.18, 0.82, spire), is_future);

                    let p_ctrl_raw = select(p_past_mid, p_fut_mid, is_future);
                    let p_end_raw  = select(p_past_old, p_fut_far, is_future);
                    let p_ctrl = mix(world_pos, p_ctrl_raw, crown_mult);
                    let p_end  = mix(world_pos, p_end_raw, crown_mult);

                    // Curved quadratic Bezier trajectory with irregular crown-bar reach
                    let u1 = 1.0 - smear_s;
                    var p_smeared = u1 * u1 * world_pos
                                  + 2.0 * u1 * smear_s * p_ctrl
                                  + smear_s * smear_s * p_end;
                    pull_dist = length(p_smeared - world_pos);

                    // Gentle blunt-pastel taper (keeps sturdy chisel-tip wax bar width instead of needle tips)
                    let n_rad_raw = n_now - dir_world * dot(n_now, dir_world);
                    let has_rad = length(n_rad_raw) > 1e-3;
                    let n_rad = select(n_now, normalize(n_rad_raw), has_rad);
                    let taper_amt = trail_mag * trail_mag * min(pull_dist * 0.24, 0.038);
                    if (has_rad) {
                        p_smeared -= n_rad * taper_amt;
                    }
                    world_pos = p_smeared;

                    // Rotate smeared normal smoothly toward cross-motion radial normal
                    world_normal = normalize(mix(n_now, n_rad, smoothstep(0.04, 0.34, trail_mag) * 0.88));
                }
            }
        }
    }
#endif

    out.world_position = vec4<f32>(world_pos, 1.0);
    out.position = position_world_to_clip(world_pos);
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
    out.smear_bind = vertex.position;
    out.smear_across = vec4<f32>(across_ws_out, u_origin_out);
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

    // 1. NYQUIST-SAFE ARC-LOCKED PERPENDICULAR RAINBOW COORDINATES + COLD-PRESS PAPER TOOTH
    //    `u_screen = in.smear_across.w` is locked to pre-stretch perpendicular camera-plane position,
    //    so EVERY parallel crayon streak holds ONE pure color from root to tip even along tightly curved
    //    rotational flips, while stepping cleanly like a rainbow perpendicular to the moving direction!
    let across_n = normalize(in.smear_across.xyz);
    let v_cam_frag = normalize(view.world_position - in.world_position.xyz);
    let along_raw = cross(v_cam_frag, across_n);
    let along_n = select(vec3<f32>(0.0, 1.0, 0.0), normalize(along_raw), length(along_raw) > 1e-4);

    let u_screen = in.smear_across.w;
    let v_screen = dot(in.world_position.xyz - view.world_position, along_n);
    let du = max(fwidth(u_screen), 1e-4);
    let dv = max(fwidth(v_screen), 1e-4);

    var wax_groove = 0.5;
    var rainbow_t = 0.333;
    var active_smear = 0.0;

    // Shared screen-space ultra-coarse cold-press paper tooth (identical across primary & double passes)
    let screen_tooth = cold_press_paper_tooth(in.position.xy);

    // 1b. STRICT INTERIOR BACK-FACE GUARD (FIXES FACE & FRONT SHIRT BLEEDING WHEN FACING AWAY!)
    //     Because double_sided=true (`cull_mode: None`), any cutout gap on the back of the hair or
    //     jacket would otherwise reveal the hollow INSIDE back-face (`!is_front`) of the character's
    //     face or front white T-shirt! Discard interior back-faces on the face, front shirt, and
    //     all un-stretched core geometry so looking from behind NEVER reveals the face or front chest.
    let is_face_bind = smoothstep(1.38, 1.46, in.smear_bind.y)
                     * smoothstep(-0.04, 0.02, in.smear_bind.z);
    let is_front_torso_bind = smoothstep(0.86, 0.94, in.smear_bind.y)
                            * (1.0 - smoothstep(1.38, 1.46, in.smear_bind.y))
                            * smoothstep(0.01, 0.06, in.smear_bind.z)
                            * (1.0 - smoothstep(0.14, 0.22, abs(in.smear_bind.x)));
    if (!is_front && (is_face_bind > 0.05 || is_front_torso_bind > 0.15 || pull_dist < 0.085)) {
        discard;
    }
    // Never allow doubled echo pass to draw facial pixels from any angle
    if (is_double_pass && is_face_bind > 0.05) {
        discard;
    }

    // Bold, chunky parallel crayon bars (`bar_freq = 12.5` -> ~8cm / ~16px wide each, so every leg
    // gets 2-3 and every flip gets 7-9 distinct perpendicular rainbow streaks!)
    let bar_freq = 12.5 * freq;
    let bar_id = floor(u_screen * bar_freq + 1.7);
    // Ordered symmetric 4-step rainbow progression strictly perpendicular to the moving direction!
    rainbow_t = 1.0 - abs(2.0 * fract(bar_id / 6.0) - 1.0);

    if (is_double_pass) {
        // ── 3D DOUBLING ("MULTIPLES" / ECHO) COARSE RAINBOW CRAYON PASS ──
        let double_gate = smear_s;
        if (double_gate < 0.24) {
            discard;
        }

        let bar_warp = (screen_tooth - 0.5) * 0.30;
        let bar_f = fract(u_screen * bar_freq + 1.7 + bar_warp);
        let bar_jitter = hash11(bar_id * 17.3 + 4.1);

        // Sturdy blunt pastel bars with bold dry-paper skip channels chewed by ~14px paper tooth
        let bar_core = smoothstep(0.15, 0.27, bar_f) * (1.0 - smoothstep(0.73, 0.85, bar_f));
        let f_chip = 24.0 * freq;
        let chip_w = 1.0 - smoothstep(0.28, 0.52, f_chip * du);
        let chip = mix(0.5, 1.0 - abs(2.0 * noise1(u_screen * f_chip + 11.3) - 1.0), chip_w);
        let groove = clamp(bar_core * (0.80 + 0.20 * chip), 0.0, 1.0);

        let drag_fade = 1.0 - smoothstep(0.28, 0.52, max(12.0 * du, 3.0 * dv));
        let drag_a = value_noise2(vec2<f32>(u_screen * 12.0 + 3.1, v_screen * 2.8 + 8.4));
        let drag_raw = mix(0.5, drag_a, drag_fade);
        let tooth = clamp(screen_tooth * 0.76 + drag_raw * 0.24, 0.0, 1.0);

        wax_groove = clamp(0.5 + (chip - 0.5) * 0.65, 0.0, 1.0);

        // Crumble trailing wake into coarse opaque crayon bars & detached chunks
        let back_fade = smoothstep(0.18, 0.84, trail_t);
        if (back_fade > 0.02) {
            let bar_reach = mix(0.52, 1.00, bar_jitter);
            let local_fade = smoothstep(0.0, bar_reach, back_fade);
            let peak_crumb = smoothstep(0.72, 0.88, screen_tooth) * (1.0 - local_fade * 0.65) * 0.28;
            let pressure = (1.0 - local_fade * 0.96) * groove + peak_crumb;
            if (pressure < tooth) {
                discard;
            }
        }
        active_smear = clamp(double_gate, 0.40, 1.0);
    } else {
        // ── PRIMARY PASS: RAINBOW-BANDED UNIFORM-ALONG-MOTION ULTRA-COARSE CRAYON ──
        active_smear = smoothstep(0.035, 0.14, trail_t) * smoothstep(0.014, 0.048, pull_dist);

        if (active_smear > 0.001) {
            let bar_warp = (screen_tooth - 0.5) * 0.32;
            let bar_f = fract(u_screen * bar_freq + 1.7 + bar_warp);
            let bar_len_rand = hash11(bar_id * 17.3 + 4.1);

            // Sturdy blunt wax bar with coarse dry-paper skip channels between perpendicular rainbow bands
            let bar_shape = smoothstep(0.15, 0.27, bar_f) * (1.0 - smoothstep(0.73, 0.85, bar_f));
            let f_chip = 24.0 * freq;
            let chip_w = 1.0 - smoothstep(0.28, 0.52, f_chip * du);
            let chip = mix(0.5, 1.0 - abs(2.0 * noise1(u_screen * f_chip + 11.3) - 1.0), chip_w);
            let groove = clamp(bar_shape * (0.80 + 0.20 * chip), 0.0, 1.0);

            // Macro crown variation layered with staggered blunt crayon bar lengths
            let f_crown = 5.0 * freq;
            let r_crown = 1.0 - abs(2.0 * noise1(u_screen * f_crown + 4.3) - 1.0);
            let crown_band = clamp(bar_len_rand * 0.65 + smoothstep(0.18, 0.78, r_crown) * 0.35, 0.0, 1.0);

            // Coarse ~14px cold-press paper tooth (used STRICTLY for ragged cutout & detached crumbs!)
            let drag_fade = 1.0 - smoothstep(0.28, 0.52, max(12.0 * du, 3.0 * dv));
            let drag_a = value_noise2(vec2<f32>(u_screen * 12.0 + 3.1, v_screen * 2.8 + 8.4));
            let drag_raw = mix(0.5, drag_a, drag_fade);
            let tooth = clamp(screen_tooth * 0.76 + drag_raw * 0.24, 0.0, 1.0);

            // Strictly 1D perpendicular micro-rib (`u_screen` only!) so interior color NEVER blotches along motion
            wax_groove = clamp(0.5 + (chip - 0.5) * 0.65, 0.0, 1.0);

            // Pinhole-free inner limb core (`pull_dist < 0.11m` & `trail_t < 0.50/0.56`) stays 100% solid,
            // while outer wake & stretched slabs carve bold coarse crayon bars & detached opaque crumbs!
            let is_hand = abs(in.smear_bind.x) > 0.215 && in.smear_bind.y > 0.70 && in.smear_bind.y < 0.96;
            let is_core_torso = in.smear_bind.y > 0.78 && in.smear_bind.y <= 1.40 && abs(in.smear_bind.x) < 0.17;
            let is_head_region = in.smear_bind.y > 1.40;
            let is_body_or_head = is_core_torso || is_head_region;
            let min_cut_dist = select(0.075, 0.095, is_body_or_head);
            let base_cut_t = select(0.50, 0.56, is_body_or_head);
            let min_cut_t = select(base_cut_t, max(base_cut_t, 0.68), is_future);
            let side_gate = select(0.42, 0.52, is_body_or_head);

            let stretch_lo = select(0.10, 0.14, is_body_or_head);
            let stretch_hi = select(0.24, 0.30, is_body_or_head);
            let wake_reach = smoothstep(stretch_lo, stretch_hi, pull_dist);
            let eff_trail_t = max(trail_t, wake_reach * 0.92);

            let band_end = mix(min_cut_t + 0.12, 0.98, crown_band);
            if (!is_hand && is_face_bind < 0.05 && side_view > side_gate && pull_dist > min_cut_dist && eff_trail_t > min_cut_t) {
                let crumble_t = smoothstep(min_cut_t, band_end, eff_trail_t);
                let tail_decay = pow(max(1.0 - crumble_t, 0.0), 0.78);
                let tip_zone = smoothstep(0.30, 0.84, crumble_t);
                let peak_crumb = smoothstep(0.68, 0.86, screen_tooth) * tip_zone * (1.0 - crumble_t * 0.52) * 0.42;
                let wax_pressure = tail_decay * groove * 0.95 + peak_crumb;
                if (wax_pressure < tooth) {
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

    // 2. PURE PERPENDICULAR RAINBOW STREAK PIGMENT (ZERO CHECKERBOARD OR MUDDY ROOT BLENDING!)
    //    Solid character stays 100% crisp glTF textures; stretched wakes & doubles snap cleanly
    //    to 100% unified per-bar rainbow crayon color so EVERY streak holds ONE color along motion!
    let raw_albedo = pbr_input.material.base_color.rgb;
    let mixed_zone_albedo = smudged_pastel_albedo(in.smear_bind, rainbow_t);
    let smudge_mix = select(active_smear, 1.0, is_double_pass) * (1.0 - is_face_bind);
    let true_albedo = mix(raw_albedo, mixed_zone_albedo, smudge_mix);
    pbr_input.material.base_color = vec4<f32>(true_albedo, pbr_input.material.base_color.a);

    let wp = pbr_input.world_position.xyz;
    let geom_n_base = normalize(in.world_normal) * select(-1.0, 1.0, is_front);
    // Lock stretched wake PBR normal to ONE constant sun-aligned sky vector so folded wake triangles
    // NEVER flicker dark/bright along a streak while still honoring Bevy's real warehouse shadow map!
    let uniform_wake_n = normalize(vec3<f32>(0.25, 0.90, 0.35));
    let wake_n_blend = select(smudge_mix, 0.95, is_double_pass);
    let orig_n = normalize(mix(normalize(pbr_input.N), uniform_wake_n, wake_n_blend));
    let brush_cell = triplanar_brush_field(wp, geom_n_base, 2.6);

    pbr_input.material.perceptual_roughness = max(pbr_input.material.perceptual_roughness, mix(0.88, 0.99, active_smear));
    pbr_input.material.metallic = pbr_input.material.metallic * mix(0.10, 0.0, active_smear);

    let a_rgb = raw_albedo;
    let is_skin = clamp((a_rgb.r - a_rgb.b) * 2.6, 0.0, 1.0)
                * clamp((a_rgb.g - a_rgb.b) * 3.5, 0.0, 1.0)
                * smoothstep(0.28, 0.62, a_rgb.r);
    let n_strength = mix(mix(0.22, 0.06, is_skin), 0.0, wake_n_blend);
    pbr_input.N = normalize(orig_n + vec3<f32>(brush_cell.x, brush_cell.y, brush_cell.z) * n_strength);

    var out: FragmentOutput;
    out.color = apply_pbr_lighting(pbr_input);

    let V = normalize(pbr_input.V);
    let lit = out.color.rgb;
    let lum = dot(lit, vec3<f32>(0.2126, 0.7152, 0.0722));
    let ndotv = clamp(dot(orig_n, V), 0.0, 1.0);
    let albedo = true_albedo;
    let albedo_lum = dot(albedo, vec3<f32>(0.2126, 0.7152, 0.0722));

    let ground_bounce_mask = clamp(-orig_n.y * 0.48 + 0.46, 0.0, 1.0) * (1.0 - smoothstep(0.24, 0.88, lum));
    let ground_bounce = vec3<f32>(1.00, 0.76, 0.48) * ground_bounce_mask * toon.shadow_tint.a;
    let term_band = smoothstep(0.06, 0.26, lum) * (1.0 - smoothstep(0.26, 0.58, lum));

    // Sculpted Matte Planar Gouache Character Mode (identical to painterly_toon.wgsl!)
    let soft_bands = 3.2;
    let scaled = max(lum + brush_cell.z * 0.036, 0.002) * soft_bands;
    let b_idx = floor(scaled);
    let b_frac = fract(scaled);
    let planar_lum = (b_idx + smoothstep(0.20, 0.62, b_frac)) / soft_bands;
    let plane_ratio = select(1.0, clamp(planar_lum / max(lum, 0.002), 0.84, 1.18), lum < 1.35);
    var stylized = mix(lit, lit * plane_ratio, 0.62);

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

    let rim = pow(1.0 - ndotv, toon.params.y) * (0.34 + 0.66 * smoothstep(0.05, 0.42, lum));
    stylized += toon.rim_color.rgb * rim * toon.rim_color.a;

    // Crisp upward sky catchlight on eyes (suppressed on stretched smear & double pixels)
    let sky_glint = pow(clamp(dot(orig_n, normalize(V + vec3<f32>(0.25, 0.55, 0.35))), 0.0, 1.0), 22.0);
    let dark_eye_zone = (1.0 - dark_anchor) * smoothstep(1.38, 1.65, wp.y) * (1.0 - active_smear);
    stylized += vec3<f32>(1.0, 0.97, 0.92) * sky_glint * dark_eye_zone * 0.48;

    // 3. RAINBOW-BANDED UNIFORM-ALONG-MOTION SHADOW-HONEST WAX-CRAYON SHADING
    //    - ALONG the moving direction: ONE clean, pure, unbroken crayon color (ZERO 2D dark-grey camo blotches!)
    //    - PERPENDICULAR to the moving direction (`u_screen`): bold ordered rainbow crayon bands!
    //    - SHADOW-HONEST: gently tracks real PBR `shadow_factor` (sunlit vs warehouse shadow) without self-shadow cliffs!
    let grain_guard = 1.0 - is_face_bind * 0.95;

    // Subtle 1D perpendicular wax sheen (0% variation along motion!)
    let perp_wax_rib = mix(0.92, 1.06, smoothstep(0.22, 0.78, wax_groove));

    // Smooth, shadow-honest irradiance factor derived strictly from real PBR lighting
    let shadow_factor = clamp(lum / max(albedo_lum, 0.14), 0.22, 1.25);
    let sun_t = smoothstep(0.20, 0.78, shadow_factor);
    let light_env = mix(
        vec3<f32>(0.62, 0.65, 0.78),
        vec3<f32>(1.04, 1.00, 0.94),
        sun_t,
    );
    let shadow_honest_pastel = true_albedo * light_env * perp_wax_rib;

    if (is_double_pass) {
        // Harmonious cool-shifted rainbow pastel echo (identical bar_id alignment, zero muddy overlap!)
        let clean_echo = shadow_honest_pastel * vec3<f32>(0.92, 0.94, 1.03);
        stylized = mix(stylized, clean_echo, 0.96 * grain_guard);
    } else if (active_smear > 0.001) {
        // Clean, direct transition from solid character -> 100% pure uniform-along-motion rainbow crayon streak!
        stylized = mix(stylized, shadow_honest_pastel, active_smear * 0.98 * grain_guard);
    }

    stylized = compress_sunlight(stylized, 0.94);

    out.color = vec4<f32>(stylized, 1.0);
    out.color = main_pass_post_lighting_processing(pbr_input, out.color);
    return out;
}
