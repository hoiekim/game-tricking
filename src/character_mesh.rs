use std::f32::consts::{PI, TAU};

use bevy::{
    prelude::*,
    render::{
        mesh::{Indices, PrimitiveTopology, VertexAttributeValues},
        render_asset::RenderAssetUsages,
    },
};

/// Builds a smooth indexed triangle mesh from a series of cross-sectional rings.
/// Each ring must have the same number of points `(position, uv)`.
/// Set `flip_winding = true` if rings progress bottom-to-top with clockwise angle sweep
/// so normals always point outward.
pub fn build_lofted_mesh(
    rings: &[Vec<(Vec3, Vec2)>],
    cap_start: bool,
    cap_end: bool,
    wrap_u: bool,
    flip_winding: bool,
) -> Mesh {
    let mut positions: Vec<[f32; 3]> = Vec::new();
    let mut uvs: Vec<[f32; 2]> = Vec::new();
    let mut indices: Vec<u32> = Vec::new();

    let n_rings = rings.len();
    let segs = rings[0].len();

    for ring in rings {
        for &(p, uv) in ring {
            positions.push(p.to_array());
            uvs.push(uv.to_array());
        }
    }

    let stride = segs as u32;
    for r in 0..(n_rings - 1) {
        let base0 = (r as u32) * stride;
        let base1 = ((r + 1) as u32) * stride;
        let max_s = if wrap_u { segs } else { segs - 1 };
        for s in 0..max_s {
            let s_next = (s + 1) % segs;
            let a = base0 + s as u32;
            let b = base0 + s_next as u32;
            let c = base1 + s_next as u32;
            let d = base1 + s as u32;
            if flip_winding {
                indices.extend_from_slice(&[a, c, b, a, d, c]);
            } else {
                indices.extend_from_slice(&[a, b, c, a, c, d]);
            }
        }
    }

    if cap_start {
        let center: Vec3 = rings[0].iter().map(|(p, _)| *p).sum::<Vec3>() / (segs as f32);
        let c_idx = positions.len() as u32;
        positions.push(center.to_array());
        uvs.push([0.5, 0.0]);
        let max_s = if wrap_u { segs } else { segs - 1 };
        for s in 0..max_s {
            let s_next = (s + 1) % segs;
            if flip_winding {
                indices.extend_from_slice(&[c_idx, s as u32, s_next as u32]);
            } else {
                indices.extend_from_slice(&[c_idx, s_next as u32, s as u32]);
            }
        }
    }

    if cap_end {
        let last = n_rings - 1;
        let base = (last as u32) * stride;
        let center: Vec3 = rings[last].iter().map(|(p, _)| *p).sum::<Vec3>() / (segs as f32);
        let c_idx = positions.len() as u32;
        positions.push(center.to_array());
        uvs.push([0.5, 1.0]);
        let max_s = if wrap_u { segs } else { segs - 1 };
        for s in 0..max_s {
            let s_next = (s + 1) % segs;
            if flip_winding {
                indices.extend_from_slice(&[c_idx, base + s_next as u32, base + s as u32]);
            } else {
                indices.extend_from_slice(&[c_idx, base + s as u32, base + s_next as u32]);
            }
        }
    }

    build_mesh_with_smooth_normals(positions, uvs, indices)
}

/// Computes area-weighted smooth vertex normals, welding normals across coincident vertices
/// (so UV seams remain silky smooth with zero hard shading lines).
pub fn build_mesh_with_smooth_normals(
    positions: Vec<[f32; 3]>,
    uvs: Vec<[f32; 2]>,
    indices: Vec<u32>,
) -> Mesh {
    let mut normals = vec![Vec3::ZERO; positions.len()];

    for tri in indices.chunks_exact(3) {
        let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        let p0 = Vec3::from_array(positions[i0]);
        let p1 = Vec3::from_array(positions[i1]);
        let p2 = Vec3::from_array(positions[i2]);
        let n = (p1 - p0).cross(p2 - p0);
        normals[i0] += n;
        normals[i1] += n;
        normals[i2] += n;
    }

    use std::collections::HashMap;
    let mut welded: HashMap<(i32, i32, i32), Vec3> = HashMap::new();
    for (p, n) in positions.iter().zip(normals.iter()) {
        let key = (
            (p[0] * 5000.0).round() as i32,
            (p[1] * 5000.0).round() as i32,
            (p[2] * 5000.0).round() as i32,
        );
        *welded.entry(key).or_insert(Vec3::ZERO) += *n;
    }

    let final_normals: Vec<[f32; 3]> = positions
        .iter()
        .map(|p| {
            let key = (
                (p[0] * 5000.0).round() as i32,
                (p[1] * 5000.0).round() as i32,
                (p[2] * 5000.0).round() as i32,
            );
            let n = welded.get(&key).copied().unwrap_or(Vec3::Y);
            if n.length_squared() > 1e-8 {
                n.normalize().to_array()
            } else {
                [0.0, 1.0, 0.0]
            }
        })
        .collect();

    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, final_normals);
    mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, uvs);
    mesh.insert_indices(Indices::U32(indices));
    mesh
}

/// Generates an inverted-hull comic/anime ink outline mesh from any outward-facing sculpted mesh.
pub fn build_ink_outline_mesh(source: &Mesh, thickness: f32) -> Mesh {
    let Some(VertexAttributeValues::Float32x3(pos)) = source.attribute(Mesh::ATTRIBUTE_POSITION)
    else {
        return source.clone();
    };
    let Some(VertexAttributeValues::Float32x3(norm)) = source.attribute(Mesh::ATTRIBUTE_NORMAL)
    else {
        return source.clone();
    };
    let Some(Indices::U32(idx)) = source.indices() else {
        return source.clone();
    };

    let out_pos: Vec<[f32; 3]> = pos
        .iter()
        .zip(norm.iter())
        .map(|(p, n)| {
            [
                p[0] + n[0] * thickness,
                p[1] + n[1] * thickness,
                p[2] + n[2] * thickness,
            ]
        })
        .collect();

    let out_norm: Vec<[f32; 3]> = norm.iter().map(|n| [-n[0], -n[1], -n[2]]).collect();
    let out_uvs = vec![[0.0_f32, 0.0]; out_pos.len()];

    let mut flipped_idx = Vec::with_capacity(idx.len());
    for tri in idx.chunks_exact(3) {
        flipped_idx.extend_from_slice(&[tri[0], tri[2], tri[1]]);
    }

    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, out_pos);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, out_norm);
    mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, out_uvs);
    mesh.insert_indices(Indices::U32(flipped_idx));
    mesh
}

/// Merges multiple sculpted meshes into a single Mesh.
pub fn merge_meshes(meshes: &[Mesh]) -> Mesh {
    let mut positions: Vec<[f32; 3]> = Vec::new();
    let mut normals: Vec<[f32; 3]> = Vec::new();
    let mut uvs: Vec<[f32; 2]> = Vec::new();
    let mut indices: Vec<u32> = Vec::new();

    for m in meshes {
        let base = positions.len() as u32;
        if let Some(VertexAttributeValues::Float32x3(p)) = m.attribute(Mesh::ATTRIBUTE_POSITION) {
            positions.extend_from_slice(p);
        }
        if let Some(VertexAttributeValues::Float32x3(n)) = m.attribute(Mesh::ATTRIBUTE_NORMAL) {
            normals.extend_from_slice(n);
        }
        if let Some(VertexAttributeValues::Float32x2(u)) = m.attribute(Mesh::ATTRIBUTE_UV_0) {
            uvs.extend_from_slice(u);
        }
        if let Some(Indices::U32(idx)) = m.indices() {
            indices.extend(idx.iter().map(|&i| i + base));
        }
    }

    let mut out = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    );
    out.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    out.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    out.insert_attribute(Mesh::ATTRIBUTE_UV_0, uvs);
    out.insert_indices(Indices::U32(indices));
    out
}

fn bezier3(p0: Vec3, p1: Vec3, p2: Vec3, p3: Vec3, t: f32) -> Vec3 {
    let u = 1.0 - t;
    p0 * (u * u * u) + p1 * (3.0 * u * u * t) + p2 * (3.0 * u * t * t) + p3 * (t * t * t)
}

/// Builds a sculpted, tapering curved anime hair lock / ribbon along a cubic Bezier curve
/// with guaranteed outward-facing normals.
pub fn build_hair_lock(
    p0: Vec3,
    p1: Vec3,
    p2: Vec3,
    p3: Vec3,
    width: f32,
    thickness: f32,
    outward_hint: Vec3,
) -> Mesh {
    let steps = 10usize;
    let profile_angles: [f32; 6] = [0.0, 0.9, 2.24, PI, 4.04, 5.38];
    let mut rings: Vec<Vec<(Vec3, Vec2)>> = Vec::with_capacity(steps + 1);

    for i in 0..=steps {
        let t = i as f32 / steps as f32;
        let center = bezier3(p0, p1, p2, p3, t);
        let next = bezier3(p0, p1, p2, p3, (t + 0.02).min(1.0));
        let prev = bezier3(p0, p1, p2, p3, (t - 0.02).max(0.0));
        let tangent = (next - prev).normalize_or_zero();
        let out_n = (outward_hint - tangent * outward_hint.dot(tangent)).normalize_or_zero();
        let out_n = if out_n.length_squared() < 0.01 {
            Vec3::Z
        } else {
            out_n
        };
        // Right-handed frame: (side, out_n, tangent) -> side x out_n = tangent
        let side = out_n.cross(tangent).normalize_or_zero();

        let taper = if t < 0.15 {
            0.78 + (t / 0.15) * 0.22
        } else {
            ((1.0 - t) / 0.85).powf(0.72).max(0.03)
        };

        let w = width * taper;
        let th = thickness * taper;

        let mut ring = Vec::with_capacity(profile_angles.len());
        for (si, &ang) in profile_angles.iter().enumerate() {
            let lx = ang.cos() * w;
            let ly = ang.sin() * th;
            let pos = center + side * lx + out_n * ly;
            ring.push((pos, Vec2::new(si as f32 / 6.0, t)));
        }
        rings.push(ring);
    }

    // Outward normals with flip_winding = false (side x out_n = +tangent)
    build_lofted_mesh(&rings, true, true, true, false)
}

/// Sculpted stylized anime head & slender neck (Board 1 Images 1, 5, 7).
/// Front faces `-Z`. Balanced youthful anime proportions: soft rounded cheeks, gentle jaw taper,
/// petite chin, delicate nose bridge, and clean UV mapping for the high-res painted face.
pub fn build_anime_head_mesh() -> Mesh {
    let lat_steps = 28usize;
    let lon_steps = 36usize;
    let mut rings: Vec<Vec<(Vec3, Vec2)>> = Vec::with_capacity(lat_steps + 1);

    for iy in 0..=lat_steps {
        let v_img = iy as f32 / lat_steps as f32;
        let phi = PI * 0.5 - v_img * PI;
        let sin_p = phi.sin();
        let cos_p = phi.cos();

        let mut ring = Vec::with_capacity(lon_steps + 1);
        for ix in 0..=lon_steps {
            let u = ix as f32 / lon_steps as f32;
            let theta = (u - 0.5) * TAU;
            let sin_t = theta.sin();
            let cos_t = theta.cos();

            // Balanced youthful anime head proportions (shorter, softer chin!)
            let mut rx = 0.114;
            let ry = 0.120;
            let mut rz = 0.118;

            // Gentle feminine anime jawline & rounded-point chin (never elongated!)
            if sin_p < -0.05 {
                let jaw_t = ((-0.05 - sin_p) / 0.95).clamp(0.0, 1.0);
                rx *= 1.0 - 0.24 * jaw_t.powf(1.5);
                if cos_t > 0.0 {
                    rz *= 1.0 - 0.10 * jaw_t.powf(1.6);
                } else {
                    rz *= 1.0 - 0.34 * jaw_t.powf(1.3);
                }
            }

            if sin_p > 0.15 {
                let top_t = (sin_p - 0.15) / 0.85;
                rx *= 1.0 + 0.04 * top_t * (1.0 - top_t);
                rz *= 1.0 + 0.05 * top_t * (1.0 - top_t);
            }

            let mut x = sin_t * cos_p * rx;
            let y = sin_p * ry + 0.024;
            let mut z = -cos_t * cos_p * rz;

            // Soft youthful anime cheeks
            let front_mask = cos_t.max(0.0).powf(2.0);
            let cheek_y = (-((sin_p + 0.24) / 0.26).powi(2)).exp();
            let cheek_x = (-((theta.abs() - 0.48) / 0.32).powi(2)).exp();
            z -= 0.007 * cheek_y * cheek_x * front_mask;
            x += theta.signum() * 0.005 * cheek_y * cheek_x;

            // Delicate petite anime nose tip
            let nose_x = (-(theta / 0.12).powi(2)).exp();
            let nose_y = (-((sin_p + 0.26) / 0.12).powi(2)).exp();
            if cos_t > 0.5 {
                z -= 0.012 * nose_x * nose_y;
            }

            ring.push((Vec3::new(x, y, z), Vec2::new(u, v_img)));
        }
        rings.push(ring);
    }

    let head = build_lofted_mesh(&rings, false, false, false, false);

    // Slender sculpted neck flowing top-to-bottom into collar
    let mut neck_rings: Vec<Vec<(Vec3, Vec2)>> = Vec::new();
    let n_segs = 18usize;
    let neck_levels: [(f32, f32, f32); 5] = [
        (-0.045, 0.050, 0.052),
        (-0.082, 0.042, 0.043),
        (-0.118, 0.040, 0.040),
        (-0.152, 0.046, 0.045),
        (-0.188, 0.055, 0.053),
    ];
    for (li, &(ny, rx, rz)) in neck_levels.iter().enumerate() {
        let mut ring = Vec::with_capacity(n_segs);
        for s in 0..n_segs {
            let a = (s as f32 / n_segs as f32) * TAU;
            ring.push((
                Vec3::new(a.sin() * rx, ny, -a.cos() * rz + 0.015),
                Vec2::new(0.05, 0.90 + li as f32 * 0.02),
            ));
        }
        neck_rings.push(ring);
    }
    let neck = build_lofted_mesh(&neck_rings, true, true, true, false);

    // Small sculpted ears on left & right sides
    let mut ear_meshes = vec![head, neck];
    for side in [-1.0_f32, 1.0] {
        let mut ear = build_hair_lock(
            Vec3::new(side * 0.106, 0.024, 0.008),
            Vec3::new(side * 0.122, 0.012, 0.014),
            Vec3::new(side * 0.120, -0.018, 0.014),
            Vec3::new(side * 0.100, -0.030, 0.006),
            0.014,
            0.009,
            Vec3::new(side, 0.0, 0.2),
        );
        if let Some(VertexAttributeValues::Float32x2(uvs)) = ear.attribute_mut(Mesh::ATTRIBUTE_UV_0) {
            for uv in uvs.iter_mut() {
                *uv = [0.05, 0.92];
            }
        }
        ear_meshes.push(ear);
    }

    merge_meshes(&ear_meshes)
}

/// Sculpted layered tousled teal-turquoise anime bob & messy bun (Board 1 Image 7 & 5).
pub fn build_anime_hair_mesh() -> Mesh {
    let mut parts: Vec<Mesh> = Vec::new();

    // 1. Sculpted organic hair crown cap
    let lat = 14usize;
    let lon = 28usize;
    let mut cap_rings: Vec<Vec<(Vec3, Vec2)>> = Vec::with_capacity(lat + 1);
    for iy in 0..=lat {
        let v_img = iy as f32 / lat as f32;
        let phi = PI * 0.5 - v_img * 0.65 * PI;
        let sin_p = phi.sin();
        let cos_p = phi.cos();
        let mut ring = Vec::with_capacity(lon);
        for ix in 0..lon {
            let u = ix as f32 / lon as f32;
            let theta = (u - 0.5) * TAU;
            let wave = (theta * 7.0 + v_img * 4.0).sin() * 0.004;

            let front_lift = theta.cos().max(0.0).powf(2.2) * v_img;
            let rx = 0.130 + wave;
            let ry = 0.136 + front_lift * 0.04;
            let rz = 0.135 + wave;

            let x = theta.sin() * cos_p * rx;
            let y = sin_p * ry + 0.032 + front_lift * 0.048;
            let z = -theta.cos() * cos_p * rz + 0.012 + front_lift * 0.026;
            ring.push((Vec3::new(x, y, z), Vec2::new(u, v_img)));
        }
        cap_rings.push(ring);
    }
    parts.push(build_lofted_mesh(&cap_rings, true, false, true, false));

    // 2. Lush, wispy parted anime bangs sweeping naturally over forehead & framing the big eyes
    let bangs: [(f32, f32, f32, f32, f32); 7] = [
        (-0.088, -0.114, 0.030, 0.016, 0.026),
        (-0.056, -0.072, 0.028, 0.016, 0.042),
        (-0.024, -0.040, 0.024, 0.014, 0.052),
        (0.004, -0.010, 0.018, 0.012, 0.060),
        (0.026, 0.046, 0.026, 0.016, 0.048),
        (0.058, 0.084, 0.028, 0.016, 0.038),
        (0.088, 0.116, 0.030, 0.016, 0.024),
    ];
    for &(x_top, x_tip, w, th, drop) in &bangs {
        parts.push(build_hair_lock(
            Vec3::new(x_top * 0.65, 0.152, -0.036),
            Vec3::new(x_top, 0.128, -0.118),
            Vec3::new((x_top + x_tip) * 0.55, 0.086, -0.134),
            Vec3::new(x_tip, drop, -0.126),
            w,
            th,
            Vec3::new(x_tip * 2.0, 0.2, -1.0).normalize(),
        ));
    }

    // 3. Silky side framing locks curving softly around cheeks & jaw (Board 1 Image 5 & 7)
    for side in [-1.0_f32, 1.0] {
        parts.push(build_hair_lock(
            Vec3::new(side * 0.088, 0.132, -0.042),
            Vec3::new(side * 0.134, 0.064, -0.060),
            Vec3::new(side * 0.138, -0.026, -0.060),
            Vec3::new(side * 0.116, -0.112, -0.042),
            0.034,
            0.018,
            Vec3::new(side, 0.0, -0.5).normalize(),
        ));
        parts.push(build_hair_lock(
            Vec3::new(side * 0.100, 0.128, 0.005),
            Vec3::new(side * 0.150, 0.048, -0.004),
            Vec3::new(side * 0.154, -0.048, -0.006),
            Vec3::new(side * 0.168, -0.125, 0.012),
            0.040,
            0.022,
            Vec3::new(side, 0.0, 0.0),
        ));
        parts.push(build_hair_lock(
            Vec3::new(side * 0.094, 0.122, 0.055),
            Vec3::new(side * 0.144, 0.038, 0.070),
            Vec3::new(side * 0.142, -0.052, 0.074),
            Vec3::new(side * 0.156, -0.128, 0.088),
            0.042,
            0.024,
            Vec3::new(side, 0.0, 0.6).normalize(),
        ));
    }

    // 4. Layered tousled back bob locks cascading down back of head
    for k in 0..9 {
        let frac = (k as f32 / 8.0) * 2.0 - 1.0;
        let ang = frac * 1.15;
        let sx = ang.sin();
        let cz = ang.cos();
        let flare = if k % 2 == 0 { 0.024 } else { 0.008 };
        let drop = -0.118 - (k % 3) as f32 * 0.016;
        parts.push(build_hair_lock(
            Vec3::new(sx * 0.095, 0.136, cz * 0.095 + 0.01),
            Vec3::new(sx * 0.142, 0.058, cz * 0.142 + 0.015),
            Vec3::new(sx * 0.146, -0.036, cz * 0.148 + 0.018),
            Vec3::new(sx * (0.142 + flare), drop, cz * (0.150 + flare) + 0.02),
            0.044,
            0.026,
            Vec3::new(sx, 0.0, cz),
        ));
    }

    // 5. Messy back bun strands + stray crown wisp
    for k in 0..4 {
        let a = (k as f32 / 4.0) * TAU + 0.4;
        let cx = a.cos() * 0.036;
        let cy = 0.074 + a.sin() * 0.032;
        parts.push(build_hair_lock(
            Vec3::new(cx * 0.4, cy + 0.02, 0.128),
            Vec3::new(cx * 1.5, cy + 0.03, 0.188),
            Vec3::new(cx * 1.3, cy - 0.03, 0.205),
            Vec3::new(cx * 0.5, cy - 0.062, 0.168),
            0.038,
            0.026,
            Vec3::new(cx, cy, 1.0).normalize(),
        ));
    }
    parts.push(build_hair_lock(
        Vec3::new(-0.01, 0.162, 0.00),
        Vec3::new(-0.03, 0.198, 0.01),
        Vec3::new(0.015, 0.212, 0.03),
        Vec3::new(0.058, 0.188, 0.04),
        0.013,
        0.008,
        Vec3::Y,
    ));

    merge_meshes(&parts)
}

/// Sculpted anatomical inner torso: fitted cream graphic crop tee over slim warm midriff.
pub fn build_inner_torso_meshes() -> (Mesh, Mesh) {
    let segs = 28usize;

    let tee_levels: [(f32, f32, f32, f32); 8] = [
        (0.205, 0.070, 0.064, 0.000),
        (0.170, 0.124, 0.082, 0.000),
        (0.125, 0.142, 0.096, 0.006),
        (0.075, 0.140, 0.106, 0.018),
        (0.025, 0.136, 0.106, 0.022),
        (-0.025, 0.126, 0.096, 0.010),
        (-0.068, 0.118, 0.090, 0.004),
        (-0.105, 0.114, 0.086, 0.000),
    ];
    let mut tee_rings = Vec::new();
    for (li, &(y, rx, rz, bust)) in tee_levels.iter().enumerate() {
        let v = li as f32 / (tee_levels.len() - 1) as f32;
        let mut ring = Vec::with_capacity(segs + 1);
        for s in 0..=segs {
            let u = s as f32 / segs as f32;
            let a = (u - 0.5) * TAU;
            let front = a.cos().max(0.0).powf(2.0);
            let x = a.sin() * rx;
            let z = -a.cos() * rz - bust * front;
            ring.push((Vec3::new(x, y, z), Vec2::new(u, v)));
        }
        tee_rings.push(ring);
    }
    let crop_tee = build_lofted_mesh(&tee_rings, true, true, false, false);

    let midriff_levels: [(f32, f32, f32); 5] = [
        (-0.090, 0.112, 0.084),
        (-0.125, 0.104, 0.078),
        (-0.158, 0.100, 0.074),
        (-0.192, 0.108, 0.080),
        (-0.225, 0.120, 0.086),
    ];
    let mut mid_rings = Vec::new();
    for (li, &(y, rx, rz)) in midriff_levels.iter().enumerate() {
        let mut ring = Vec::with_capacity(segs);
        for s in 0..segs {
            let a = (s as f32 / segs as f32) * TAU;
            ring.push((
                Vec3::new(a.sin() * rx, y, -a.cos() * rz),
                Vec2::new(s as f32 / segs as f32, li as f32 / 4.0),
            ));
        }
        mid_rings.push(ring);
    }
    let midriff = build_lofted_mesh(&mid_rings, true, true, true, false);

    (crop_tee, midriff)
}

/// Sculpted open oversized streetwear bomber jacket with sloped shoulders & crisp ribbed hem.
pub fn build_bomber_jacket_meshes() -> (Mesh, Mesh) {
    let levels: [(f32, f32, f32, f32); 9] = [
        (0.212, 0.094, 0.084, 0.44),
        (0.188, 0.152, 0.108, 0.48),
        (0.142, 0.202, 0.136, 0.52),
        (0.082, 0.212, 0.152, 0.55),
        (0.018, 0.212, 0.158, 0.57),
        (-0.045, 0.208, 0.160, 0.58),
        (-0.100, 0.196, 0.150, 0.60),
        (-0.136, 0.174, 0.134, 0.62),
        (-0.152, 0.162, 0.124, 0.63),
    ];

    let arc_steps = 26usize;
    let wall_thick = 0.018;
    let mut rings: Vec<Vec<(Vec3, Vec2)>> = Vec::with_capacity(levels.len());

    for (li, &(y, rx, rz, open_ang)) in levels.iter().enumerate() {
        let v = li as f32 / (levels.len() - 1) as f32;
        let mut ring = Vec::with_capacity(arc_steps * 2 + 2);

        for i in 0..=arc_steps {
            let f = i as f32 / arc_steps as f32;
            let a = open_ang + f * (TAU - 2.0 * open_ang);
            let fold = (a * 5.0 + v * 3.5).sin() * 0.006 * (1.0 - (v - 0.5).abs() * 1.4).max(0.15);
            let x = a.sin() * (rx + fold);
            let z = -a.cos() * (rz + fold);
            ring.push((Vec3::new(x, y, z), Vec2::new(f, v)));
        }
        for i in (0..=arc_steps).rev() {
            let f = i as f32 / arc_steps as f32;
            let a = open_ang + f * (TAU - 2.0 * open_ang);
            let x = a.sin() * (rx - wall_thick);
            let z = -a.cos() * (rz - wall_thick);
            ring.push((Vec3::new(x, y, z), Vec2::new(f, v)));
        }
        rings.push(ring);
    }

    let jacket_shell = build_lofted_mesh(&rings, true, true, true, false);

    let mut trim_parts = Vec::new();
    let c_segs = 22usize;

    let mut collar_rings = Vec::new();
    for (ci, &(y, r, th)) in [
        (0.240, 0.092, 0.019),
        (0.218, 0.098, 0.022),
        (0.196, 0.092, 0.019),
    ]
    .iter()
    .enumerate()
    {
        let mut ring = Vec::new();
        for i in 0..=c_segs {
            let f = i as f32 / c_segs as f32;
            let a = 0.46 + f * (TAU - 0.92);
            ring.push((
                Vec3::new(a.sin() * (r + th), y, -a.cos() * (r + th) + 0.010),
                Vec2::new(f, ci as f32 / 2.0),
            ));
        }
        for i in (0..=c_segs).rev() {
            let f = i as f32 / c_segs as f32;
            let a = 0.46 + f * (TAU - 0.92);
            ring.push((
                Vec3::new(a.sin() * r, y, -a.cos() * r + 0.010),
                Vec2::new(f, ci as f32 / 2.0),
            ));
        }
        collar_rings.push(ring);
    }
    trim_parts.push(build_lofted_mesh(&collar_rings, true, true, true, false));

    // Cleanly offset ribbed elastic hem sitting slightly outside & below the jacket bottom edge (zero z-fighting!)
    let mut hem_rings = Vec::new();
    for (hi, &(y, rx, rz)) in [
        (-0.146, 0.172, 0.132),
        (-0.168, 0.166, 0.128),
        (-0.190, 0.156, 0.120),
    ]
    .iter()
    .enumerate()
    {
        let mut ring = Vec::new();
        for i in 0..=c_segs {
            let f = i as f32 / c_segs as f32;
            let a = 0.62 + f * (TAU - 1.24);
            ring.push((
                Vec3::new(a.sin() * rx, y, -a.cos() * rz),
                Vec2::new(f, hi as f32 / 2.0),
            ));
        }
        for i in (0..=c_segs).rev() {
            let f = i as f32 / c_segs as f32;
            let a = 0.62 + f * (TAU - 1.24);
            ring.push((
                Vec3::new(a.sin() * (rx - 0.020), y, -a.cos() * (rz - 0.020)),
                Vec2::new(f, hi as f32 / 2.0),
            ));
        }
        hem_rings.push(ring);
    }
    trim_parts.push(build_lofted_mesh(&hem_rings, true, true, true, false));

    (jacket_shell, merge_meshes(&trim_parts))
}

/// Sculpted naturally sloped oversized bomber upper-arm sleeve.
pub fn build_puffy_upper_arm_mesh(side: f32) -> Mesh {
    let segs = 22usize;
    let profile: [(f32, f32, f32, f32, f32); 10] = [
        (0.142, 0.042, 0.042, -side * 0.044, 0.000), // Graceful dropped shoulder slope
        (0.120, 0.066, 0.066, -side * 0.032, 0.002),
        (0.088, 0.080, 0.078, -side * 0.020, 0.003),
        (0.045, 0.086, 0.084, -side * 0.012, 0.004),
        (0.000, 0.090, 0.088, -side * 0.006, 0.005),
        (-0.048, 0.090, 0.088, -side * 0.002, 0.005),
        (-0.095, 0.092, 0.090, 0.000, 0.005),
        (-0.135, 0.088, 0.086, 0.000, 0.003),
        (-0.158, 0.074, 0.072, 0.000, 0.001),
        (-0.170, 0.044, 0.044, 0.000, 0.000),
    ];

    let mut rings = Vec::with_capacity(profile.len());
    for (i, &(y, rx, rz, x_off, amp)) in profile.iter().enumerate() {
        let v = i as f32 / (profile.len() - 1) as f32;
        let mut ring = Vec::with_capacity(segs);
        for s in 0..segs {
            let a = (s as f32 / segs as f32) * TAU;
            let crease = (a * 3.0 + v * 4.5 * side).sin() * amp;
            ring.push((
                Vec3::new(a.sin() * (rx + crease) + x_off, y, -a.cos() * (rz + crease)),
                Vec2::new(s as f32 / segs as f32, v),
            ));
        }
        rings.push(ring);
    }

    build_lofted_mesh(&rings, true, true, true, false)
}

/// Sculpted smoothly blouson forearm sleeve gathering into a snug ribbed wrist cuff + sculpted hand.
pub fn build_forearm_and_hand_meshes(is_left: bool) -> (Mesh, Mesh, Mesh) {
    let segs = 22usize;
    let side = if is_left { -1.0_f32 } else { 1.0 };
    let sleeve_profile: [(f32, f32, f32, f32); 10] = [
        (0.165, 0.052, 0.052, 0.000),
        (0.140, 0.084, 0.082, 0.002),
        (0.095, 0.092, 0.090, 0.004),
        (0.045, 0.096, 0.094, 0.005),
        (-0.005, 0.102, 0.100, 0.006),
        (-0.050, 0.104, 0.102, 0.006),
        (-0.080, 0.090, 0.088, 0.004),
        (-0.098, 0.060, 0.058, 0.002),
        (-0.110, 0.044, 0.042, 0.000),
        (-0.115, 0.040, 0.038, 0.000),
    ];

    let mut s_rings = Vec::with_capacity(sleeve_profile.len());
    for (i, &(y, rx, rz, amp)) in sleeve_profile.iter().enumerate() {
        let v = i as f32 / (sleeve_profile.len() - 1) as f32;
        let mut ring = Vec::with_capacity(segs);
        for s in 0..segs {
            let a = (s as f32 / segs as f32) * TAU;
            let crease = (a * 3.0 - v * 4.5 * side).sin() * amp;
            ring.push((
                Vec3::new(a.sin() * (rx + crease), y, -a.cos() * (rz + crease)),
                Vec2::new(s as f32 / segs as f32, v),
            ));
        }
        s_rings.push(ring);
    }
    let sleeve = build_lofted_mesh(&s_rings, true, true, true, false);

    let mut c_rings = Vec::new();
    for (ci, &(y, r)) in [(-0.102, 0.048), (-0.125, 0.044), (-0.148, 0.041)]
        .iter()
        .enumerate()
    {
        let mut ring = Vec::with_capacity(18);
        for s in 0..18 {
            let a = (s as f32 / 18.0) * TAU;
            ring.push((
                Vec3::new(a.sin() * r, y, -a.cos() * r),
                Vec2::new(s as f32 / 18.0, ci as f32 / 2.0),
            ));
        }
        c_rings.push(ring);
    }
    let cuff = build_lofted_mesh(&c_rings, true, true, true, false);

    let mut hand_parts = Vec::new();
    let palm_profile: [(f32, f32, f32); 6] = [
        (-0.142, 0.026, 0.032),
        (-0.162, 0.024, 0.040),
        (-0.185, 0.022, 0.042),
        (-0.205, 0.019, 0.036),
        (-0.222, 0.014, 0.026),
        (-0.232, 0.008, 0.015),
    ];
    let mut p_rings = Vec::new();
    for (i, &(y, rx, rz)) in palm_profile.iter().enumerate() {
        let mut ring = Vec::with_capacity(14);
        let curl_x = -side * (i as f32 * 0.003);
        for s in 0..14 {
            let a = (s as f32 / 14.0) * TAU;
            ring.push((
                Vec3::new(a.sin() * rx + curl_x, y, -a.cos() * rz),
                Vec2::new(s as f32 / 14.0, i as f32 / 5.0),
            ));
        }
        p_rings.push(ring);
    }
    hand_parts.push(build_lofted_mesh(&p_rings, true, true, true, false));

    let thumb_in = -side;
    hand_parts.push(build_hair_lock(
        Vec3::new(thumb_in * 0.014, -0.155, -0.025),
        Vec3::new(thumb_in * 0.025, -0.172, -0.044),
        Vec3::new(thumb_in * 0.023, -0.192, -0.050),
        Vec3::new(thumb_in * 0.015, -0.205, -0.042),
        0.013,
        0.011,
        Vec3::new(thumb_in, 0.0, -1.0).normalize(),
    ));

    (sleeve, cuff, merge_meshes(&hand_parts))
}

/// Sculpted low-slung baggy hip/pelvis drape + contoured utility belt + curved hanging straps.
pub fn build_pelvis_and_belt_meshes() -> (Mesh, Mesh, Mesh) {
    let segs = 28usize;
    let hip_profile: [(f32, f32, f32, f32); 7] = [
        (0.105, 0.134, 0.095, 0.002),
        (0.072, 0.156, 0.112, 0.004),
        (0.030, 0.178, 0.125, 0.005),
        (-0.020, 0.190, 0.132, 0.006),
        (-0.070, 0.192, 0.130, 0.006),
        (-0.115, 0.176, 0.118, 0.004),
        (-0.145, 0.136, 0.094, 0.002),
    ];

    let mut rings = Vec::with_capacity(hip_profile.len());
    for (i, &(y, rx, rz, amp)) in hip_profile.iter().enumerate() {
        let v = i as f32 / (hip_profile.len() - 1) as f32;
        let mut ring = Vec::with_capacity(segs);
        for s in 0..segs {
            let a = (s as f32 / segs as f32) * TAU;
            let fold = (a * 5.0 + v * 3.0).sin() * amp;
            ring.push((
                Vec3::new(a.sin() * (rx + fold), y, -a.cos() * (rz + fold)),
                Vec2::new(s as f32 / segs as f32, v),
            ));
        }
        rings.push(ring);
    }
    let pelvis = build_lofted_mesh(&rings, true, true, true, false);

    let mut belt_rings = Vec::new();
    for (bi, &(y_off, rx, rz)) in [
        (0.088, 0.160, 0.115),
        (0.056, 0.170, 0.123),
        (0.026, 0.168, 0.121),
    ]
    .iter()
    .enumerate()
    {
        let mut ring = Vec::with_capacity(segs);
        for s in 0..segs {
            let a = (s as f32 / segs as f32) * TAU;
            let slant = a.sin() * 0.020;
            ring.push((
                Vec3::new(a.sin() * rx, y_off - slant, -a.cos() * rz),
                Vec2::new(s as f32 / segs as f32, bi as f32 / 2.0),
            ));
        }
        belt_rings.push(ring);
    }
    let belt_ring = build_lofted_mesh(&belt_rings, true, true, true, false);

    let strap_main = build_hair_lock(
        Vec3::new(-0.070, 0.055, -0.122),
        Vec3::new(-0.106, -0.025, -0.146),
        Vec3::new(-0.126, -0.135, -0.152),
        Vec3::new(-0.138, -0.245, -0.140),
        0.020,
        0.007,
        Vec3::new(-0.4, 0.0, -1.0).normalize(),
    );

    let strap_accent = build_hair_lock(
        Vec3::new(0.090, 0.032, -0.120),
        Vec3::new(0.126, -0.045, -0.144),
        Vec3::new(0.144, -0.135, -0.148),
        Vec3::new(0.156, -0.215, -0.136),
        0.017,
        0.006,
        Vec3::new(0.5, 0.0, -1.0).normalize(),
    );

    (pelvis, merge_meshes(&[belt_ring, strap_main]), strap_accent)
}

/// Sculpted wide draped baggy cargo thigh with clean inner-leg separation + curved 3D bellows pocket.
pub fn build_baggy_thigh_meshes(side: f32) -> (Mesh, Mesh) {
    let segs = 24usize;
    let profile: [(f32, f32, f32, f32); 10] = [
        (0.235, 0.068, 0.068, 0.000),
        (0.205, 0.106, 0.108, 0.002),
        (0.160, 0.116, 0.120, 0.004),
        (0.095, 0.122, 0.126, 0.006),
        (0.025, 0.125, 0.130, 0.007),
        (-0.045, 0.126, 0.132, 0.007),
        (-0.115, 0.128, 0.134, 0.007),
        (-0.175, 0.122, 0.126, 0.005),
        (-0.220, 0.114, 0.118, 0.003),
        (-0.244, 0.084, 0.086, 0.000),
    ];

    let mut rings = Vec::with_capacity(profile.len());
    for (i, &(y, rx, rz, amp)) in profile.iter().enumerate() {
        let v = i as f32 / (profile.len() - 1) as f32;
        let mut ring = Vec::with_capacity(segs);
        for s in 0..segs {
            let a = (s as f32 / segs as f32) * TAU;
            let pleat = (a * 4.0 + v * 3.5 * side).sin() * amp;
            // Shift slightly outward so left & right baggy pant legs have a clean visual silhouette split
            let x_out = side * 0.014;
            ring.push((
                Vec3::new(a.sin() * (rx + pleat) + x_out, y, -a.cos() * (rz + pleat)),
                Vec2::new(s as f32 / segs as f32, v),
            ));
        }
        rings.push(ring);
    }
    let thigh = build_lofted_mesh(&rings, true, true, true, false);

    // Sculpted curved 3D bellows cargo pocket hugging outer thigh (verified outward winding for both sides!)
    let mut pkt_rings = Vec::new();
    let p_segs = 14usize;
    for (pi, &(y, w, d)) in [
        (0.082, 0.048, 0.018),
        (0.062, 0.064, 0.036),
        (0.012, 0.068, 0.042),
        (-0.045, 0.070, 0.044),
        (-0.092, 0.062, 0.034),
        (-0.112, 0.040, 0.014),
    ]
    .iter()
    .enumerate()
    {
        let mut ring = Vec::with_capacity(p_segs);
        for s in 0..p_segs {
            let a = (s as f32 / p_segs as f32) * TAU;
            let px = side * (0.126 + (a.cos().max(-0.3) * d));
            let pz = a.sin() * w;
            ring.push((
                Vec3::new(px, y, pz),
                Vec2::new(s as f32 / p_segs as f32, pi as f32 / 5.0),
            ));
        }
        pkt_rings.push(ring);
    }
    // For side > 0 (+X): (px, pz) = (+cos, +sin) which is CCW from +Y -> needs flip_winding = false? Wait:
    // Let's check: tangent along +a is (-side*sin, 0, cos), down is (0, -1, 0).
    // (-side*sin, 0, cos) x (0, -1, 0) = (cos, 0, side*sin). Outward normal has x-sign = side*cos -> matches when side > 0!
    // So flip_winding = (side < 0.0)!
    let pocket = build_lofted_mesh(&pkt_rings, true, true, true, side < 0.0);

    (thigh, pocket)
}

/// Sculpted baggy parachute shin bunching over cinched slate-teal ankle cuff + chunky high-top sneakers!
pub fn build_shin_and_sneaker_meshes(side: f32) -> (Mesh, Mesh, Mesh, Mesh) {
    let segs = 24usize;
    let shin_profile: [(f32, f32, f32, f32); 11] = [
        (0.240, 0.082, 0.084, 0.000),
        (0.212, 0.114, 0.118, 0.003),
        (0.162, 0.124, 0.128, 0.005),
        (0.095, 0.128, 0.132, 0.007),
        (0.025, 0.128, 0.132, 0.008),
        (-0.040, 0.134, 0.138, 0.009), // Streetwear bunching above ankle cuff!
        (-0.088, 0.126, 0.130, 0.008),
        (-0.118, 0.096, 0.098, 0.004),
        (-0.135, 0.062, 0.064, 0.001),
        (-0.145, 0.054, 0.054, 0.000),
        (-0.150, 0.048, 0.048, 0.000),
    ];

    let x_out = side * 0.014;
    let mut rings = Vec::with_capacity(shin_profile.len());
    for (i, &(y, rx, rz, amp)) in shin_profile.iter().enumerate() {
        let v = i as f32 / (shin_profile.len() - 1) as f32;
        let mut ring = Vec::with_capacity(segs);
        for s in 0..segs {
            let a = (s as f32 / segs as f32) * TAU;
            let fold = (a * 4.0 - v * 5.0 * side).sin() * amp;
            ring.push((
                Vec3::new(a.sin() * (rx + fold) + x_out, y, -a.cos() * (rz + fold)),
                Vec2::new(s as f32 / segs as f32, v),
            ));
        }
        rings.push(ring);
    }
    let shin = build_lofted_mesh(&rings, true, true, true, false);

    // Cinched slate-teal ribbed ankle cuff / sock (Board 1 Image 7)
    let mut cuff_rings = Vec::new();
    for (ci, &(y, r)) in [
        (-0.135, 0.058),
        (-0.155, 0.054),
        (-0.175, 0.052),
        (-0.195, 0.054),
    ]
    .iter()
    .enumerate()
    {
        let mut ring = Vec::with_capacity(18);
        for s in 0..18 {
            let a = (s as f32 / 18.0) * TAU;
            ring.push((
                Vec3::new(a.sin() * r + x_out, y, -a.cos() * r),
                Vec2::new(s as f32 / 18.0, ci as f32 / 3.0),
            ));
        }
        cuff_rings.push(ring);
    }
    let ankle_cuff = build_lofted_mesh(&cuff_rings, true, true, true, false);

    // Sculpted chunky high-top streetwear sneaker upper
    let mut shoe_rings = Vec::new();
    let shoe_segs = 18usize;
    let z_stations: [(f32, f32, f32, f32); 9] = [
        (-0.182, 0.028, -0.245, -0.212),
        (-0.162, 0.056, -0.252, -0.195),
        (-0.125, 0.065, -0.254, -0.180),
        (-0.080, 0.064, -0.252, -0.158),
        (-0.035, 0.062, -0.252, -0.135),
        (0.010, 0.063, -0.254, -0.150),
        (0.052, 0.062, -0.254, -0.162),
        (0.082, 0.050, -0.252, -0.180),
        (0.096, 0.024, -0.246, -0.205),
    ];
    for (zi, &(z, hw, by, ty)) in z_stations.iter().enumerate() {
        let cy = (by + ty) * 0.5;
        let hy = (ty - by) * 0.5;
        let mut ring = Vec::with_capacity(shoe_segs);
        for s in 0..shoe_segs {
            let a = (s as f32 / shoe_segs as f32) * TAU;
            let sx = a.cos() * hw + x_out;
            let raw_sy = a.sin();
            let sy = if raw_sy < 0.0 {
                raw_sy * hy * 0.85
            } else {
                raw_sy.powf(0.85) * hy
            };
            ring.push((
                Vec3::new(sx, cy + sy, z),
                Vec2::new(zi as f32 / 8.0, s as f32 / shoe_segs as f32),
            ));
        }
        shoe_rings.push(ring);
    }
    let sneaker_upper = build_lofted_mesh(&shoe_rings, true, true, true, false);

    // Sculpted chunky curved platform midsole
    let mut sole_rings = Vec::new();
    let sole_stations: [(f32, f32, f32, f32); 8] = [
        (-0.194, 0.033, -0.275, -0.242),
        (-0.165, 0.066, -0.285, -0.244),
        (-0.115, 0.074, -0.286, -0.244),
        (-0.055, 0.064, -0.282, -0.244),
        (0.005, 0.072, -0.286, -0.244),
        (0.058, 0.074, -0.286, -0.244),
        (0.095, 0.058, -0.283, -0.244),
        (0.110, 0.026, -0.274, -0.248),
    ];
    for (zi, &(z, hw, by, ty)) in sole_stations.iter().enumerate() {
        let cy = (by + ty) * 0.5;
        let hy = (ty - by) * 0.5;
        let mut ring = Vec::with_capacity(shoe_segs);
        for s in 0..shoe_segs {
            let a = (s as f32 / shoe_segs as f32) * TAU;
            let sx = a.cos() * hw + x_out;
            let sy = a.sin() * hy;
            ring.push((
                Vec3::new(sx, cy + sy, z),
                Vec2::new(zi as f32 / 7.0, s as f32 / shoe_segs as f32),
            ));
        }
        sole_rings.push(ring);
    }
    let sneaker_sole = build_lofted_mesh(&sole_rings, true, true, true, false);

    (shin, ankle_cuff, sneaker_upper, sneaker_sole)
}
