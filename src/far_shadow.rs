use bevy::{
    image::{ImageAddressMode, ImageFilterMode, ImageSampler, ImageSamplerDescriptor},
    pbr::NotShadowCaster,
    prelude::*,
    render::{
        mesh::{Indices, PrimitiveTopology, VertexAttributeValues},
        render_asset::RenderAssetUsages,
        render_resource::{Extent3d, TextureDimension, TextureFormat},
    },
};

use crate::shaders::{FarShadowUniform, PainterlyMaterial};

/// Resolution of the coarse static full-warehouse shadow map baked once at startup.
/// Across the 78 m x 82 m warehouse (~114 m light-space span), 512 px gives ~22 cm/texel
/// (~1 MB RGBA8, ~2 ms CPU bake) and 1024 px gives ~11 cm/texel (~4 MB RGBA8, ~8 ms bake),
/// with 0 per-frame shadow-pass draw calls.
pub const FAR_SHADOW_MAP_SIZE: usize = 1024;

/// Output of baking the static warehouse orthographic depth map in sun space.
pub struct FarShadowMapData {
    pub uv_depth_from_world: Mat4,
    pub params: Vec4,
    pub image: Image,
}

/// Pack a normalized depth value in `[0.0, 1.0]` into 16-bit big-endian `(hi, lo)` bytes.
#[inline]
pub fn pack_depth_rg(depth: f32) -> (u8, u8) {
    let q = (depth.clamp(0.0, 1.0) * 65535.0).round() as u32;
    ((q >> 8) as u8, (q & 0xFF) as u8)
}

/// Unpack 16-bit big-endian `(hi, lo)` bytes back to `[0.0, 1.0]`.
#[inline]
pub fn unpack_depth_rg(hi: u8, lo: u8) -> f32 {
    ((hi as u32 * 256 + lo as u32) as f32) / 65535.0
}

/// Software-rasterize world-space static triangles into a coarse orthographic sun-space depth map.
///
/// The returned `uv_depth_from_world` matrix transforms world positions directly into `(u, v, depth)`
/// in `[0, 1]^3`, where `depth = 0.0` is closest to the sun and `depth = 1.0` is farthest.
pub fn bake_far_shadow_from_triangles(
    triangles: &[[Vec3; 3]],
    light_rotation: Quat,
    map_size: usize,
) -> Option<FarShadowMapData> {
    if triangles.is_empty() || map_size < 4 {
        return None;
    }

    let world_from_light = Mat4::from_quat(light_rotation);
    let light_from_world = world_from_light.inverse();

    let mut min_l = Vec3::splat(f32::INFINITY);
    let mut max_l = Vec3::splat(f32::NEG_INFINITY);
    for tri in triangles {
        for &p in tri {
            let lp = light_from_world.transform_point3(p);
            min_l = min_l.min(lp);
            max_l = max_l.max(lp);
        }
    }
    // Also include the down-sun playable warehouse envelope (West/North outer walls and floor
    // are NotShadowCaster, so without this they could sit past max caster depth).
    for &wx in &[crate::environment::WORLD_MIN_X, crate::environment::WORLD_MAX_X] {
        for &wy in &[0.0_f32, 19.0] {
            for &wz in &[crate::environment::WORLD_MIN_Z, crate::environment::WORLD_MAX_Z] {
                let lp = light_from_world.transform_point3(Vec3::new(wx, wy, wz));
                min_l = min_l.min(lp);
                max_l = max_l.max(lp);
            }
        }
    }

    if !min_l.is_finite() || !max_l.is_finite() {
        return None;
    }

    // Pad slightly so geometry edges never touch UV 0/1 or depth 0/1 boundaries.
    min_l -= Vec3::new(1.5, 1.5, 2.0);
    max_l += Vec3::new(1.5, 1.5, 2.0);

    let span = (max_l - min_l).max(Vec3::splat(1.0));
    let inv_x = 1.0 / span.x;
    let inv_y = 1.0 / span.y;
    let inv_z = 1.0 / span.z;

    // Right-handed light space looks along -Z, so max_l.z is closest to the sun (depth = 0)
    // and min_l.z is farthest from the sun (depth = 1).
    let scale_bias = Mat4::from_cols(
        Vec4::new(inv_x, 0.0, 0.0, 0.0),
        Vec4::new(0.0, inv_y, 0.0, 0.0),
        Vec4::new(0.0, 0.0, -inv_z, 0.0),
        Vec4::new(-min_l.x * inv_x, -min_l.y * inv_y, max_l.z * inv_z, 1.0),
    );
    let uv_depth_from_world = scale_bias * light_from_world;

    let mut depth_buf = vec![1.0_f32; map_size * map_size];
    let size_f = map_size as f32;
    let max_idx = (map_size - 1) as i32;

    for tri in triangles {
        let mut p0 = uv_depth_from_world.transform_point3(tri[0]);
        let mut p1 = uv_depth_from_world.transform_point3(tri[1]);
        let mut p2 = uv_depth_from_world.transform_point3(tri[2]);

        p0.x *= size_f;
        p0.y *= size_f;
        p1.x *= size_f;
        p1.y *= size_f;
        p2.x *= size_f;
        p2.y *= size_f;

        let mut area = edge_fn(p0.x, p0.y, p1.x, p1.y, p2.x, p2.y);
        if area.abs() < 1e-6 {
            continue;
        }
        if area < 0.0 {
            std::mem::swap(&mut p1, &mut p2);
            area = -area;
        }
        let inv_area = 1.0 / area;

        let min_x = p0.x.min(p1.x).min(p2.x).floor().max(0.0) as i32;
        let max_x = (p0.x.max(p1.x).max(p2.x).ceil() as i32).min(max_idx);
        let min_y = p0.y.min(p1.y).min(p2.y).floor().max(0.0) as i32;
        let max_y = (p0.y.max(p1.y).max(p2.y).ceil() as i32).min(max_idx);

        if min_x > max_x || min_y > max_y {
            continue;
        }

        // Edge function incremental deltas for edge_fn(a, b, c) = (cx - ax)*(by - ay) - (cy - ay)*(bx - ax)
        let dx0 = p2.y - p1.y;
        let dy0 = p1.x - p2.x;
        let dx1 = p0.y - p2.y;
        let dy1 = p2.x - p0.x;
        let dx2 = p1.y - p0.y;
        let dy2 = p0.x - p1.x;

        let start_x = min_x as f32 + 0.5;
        let start_y = min_y as f32 + 0.5;

        let mut w0_row = edge_fn(p1.x, p1.y, p2.x, p2.y, start_x, start_y);
        let mut w1_row = edge_fn(p2.x, p2.y, p0.x, p0.y, start_x, start_y);
        let mut w2_row = edge_fn(p0.x, p0.y, p1.x, p1.y, start_x, start_y);

        for py in min_y..=max_y {
            let mut w0 = w0_row;
            let mut w1 = w1_row;
            let mut w2 = w2_row;
            let row_offset = py as usize * map_size;

            for px in min_x..=max_x {
                if w0 >= -1e-4 && w1 >= -1e-4 && w2 >= -1e-4 {
                    let d = (w0 * p0.z + w1 * p1.z + w2 * p2.z) * inv_area;
                    let idx = row_offset + px as usize;
                    if d < depth_buf[idx] {
                        depth_buf[idx] = d;
                    }
                }
                w0 += dx0;
                w1 += dx1;
                w2 += dx2;
            }
            w0_row += dy0;
            w1_row += dy1;
            w2_row += dy2;
        }
    }

    let mut rgba = vec![0u8; map_size * map_size * 4];
    for (i, &d) in depth_buf.iter().enumerate() {
        let (hi, lo) = pack_depth_rg(d);
        let o = i * 4;
        rgba[o] = hi;
        rgba[o + 1] = lo;
        rgba[o + 2] = 0;
        rgba[o + 3] = 255;
    }

    let mut image = Image::new(
        Extent3d {
            width: map_size as u32,
            height: map_size as u32,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        rgba,
        TextureFormat::Rgba8Unorm,
        RenderAssetUsages::RENDER_WORLD,
    );
    image.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
        address_mode_u: ImageAddressMode::ClampToEdge,
        address_mode_v: ImageAddressMode::ClampToEdge,
        mag_filter: ImageFilterMode::Nearest,
        min_filter: ImageFilterMode::Nearest,
        mipmap_filter: ImageFilterMode::Nearest,
        ..default()
    });

    let texel_world = span.x.max(span.y) / size_f;
    let normal_bias_world = texel_world * 0.85;
    let depth_bias_world = 0.14 + texel_world * 0.45;

    Some(FarShadowMapData {
        uv_depth_from_world,
        params: Vec4::new(1.0, 1.0 / size_f, normal_bias_world, depth_bias_world),
        image,
    })
}

#[inline]
fn edge_fn(ax: f32, ay: f32, bx: f32, by: f32, cx: f32, cy: f32) -> f32 {
    (cx - ax) * (by - ay) - (cy - ay) * (bx - ax)
}

fn push_mesh_triangles(mesh: &Mesh, gt: &GlobalTransform, out: &mut Vec<[Vec3; 3]>) {
    if mesh.primitive_topology() != PrimitiveTopology::TriangleList {
        return;
    }
    let Some(VertexAttributeValues::Float32x3(positions)) =
        mesh.attribute(Mesh::ATTRIBUTE_POSITION)
    else {
        return;
    };

    let affine = gt.affine();
    match mesh.indices() {
        Some(Indices::U16(idx)) => {
            for tri in idx.chunks_exact(3) {
                let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
                if i0 < positions.len() && i1 < positions.len() && i2 < positions.len() {
                    out.push([
                        affine.transform_point3(Vec3::from_array(positions[i0])),
                        affine.transform_point3(Vec3::from_array(positions[i1])),
                        affine.transform_point3(Vec3::from_array(positions[i2])),
                    ]);
                }
            }
        }
        Some(Indices::U32(idx)) => {
            for tri in idx.chunks_exact(3) {
                let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
                if i0 < positions.len() && i1 < positions.len() && i2 < positions.len() {
                    out.push([
                        affine.transform_point3(Vec3::from_array(positions[i0])),
                        affine.transform_point3(Vec3::from_array(positions[i1])),
                        affine.transform_point3(Vec3::from_array(positions[i2])),
                    ]);
                }
            }
        }
        None => {
            for tri in positions.chunks_exact(3) {
                out.push([
                    affine.transform_point3(Vec3::from_array(tri[0])),
                    affine.transform_point3(Vec3::from_array(tri[1])),
                    affine.transform_point3(Vec3::from_array(tri[2])),
                ]);
            }
        }
    }
}

/// One-shot startup system that bakes the coarse static full-warehouse shadow map from all
/// shadow-casting static `PainterlyMaterial` meshes and binds it to environment materials.
///
/// Beyond the hardware directional shadow cascade range (notably WebGL2's single cascade),
/// `painterly_toon.wgsl` smoothly blends into this coarse static shadow map so distant
/// warehouse shadows never pop in as the character moves, at zero per-frame shadow-pass cost.
pub fn bake_static_far_shadow_system(
    mut baked: Local<bool>,
    meshes: Res<Assets<Mesh>>,
    mut images: ResMut<Assets<Image>>,
    mut materials: ResMut<Assets<PainterlyMaterial>>,
    lights: Query<(&DirectionalLight, &GlobalTransform)>,
    casters: Query<
        (&Mesh3d, &GlobalTransform),
        (
            With<MeshMaterial3d<PainterlyMaterial>>,
            Without<NotShadowCaster>,
            Without<bevy::render::mesh::skinning::SkinnedMesh>,
        ),
    >,
) {
    if *baked {
        return;
    }

    let Some(light_tf) = lights
        .iter()
        .find_map(|(l, gt)| l.shadows_enabled.then_some(*gt))
    else {
        return;
    };

    let mut triangles = Vec::with_capacity(4096);
    for (mesh_handle, gt) in &casters {
        if let Some(mesh) = meshes.get(&mesh_handle.0) {
            push_mesh_triangles(mesh, gt, &mut triangles);
        }
    }
    if triangles.is_empty() {
        return;
    }

    let light_rot = light_tf.compute_transform().rotation;
    let Some(data) = bake_far_shadow_from_triangles(&triangles, light_rot, FAR_SHADOW_MAP_SIZE)
    else {
        return;
    };

    let handle = images.add(data.image);
    for (_, mat) in materials.iter_mut() {
        // Apply to environment & foliage painterly materials (params.x >= 0.5), not character.
        if mat.extension.uniform.params.x >= 0.5 {
            mat.extension.far_shadow = FarShadowUniform {
                uv_depth_from_world: data.uv_depth_from_world,
                params: data.params,
            };
            mat.extension.far_shadow_map = Some(handle.clone());
        }
    }

    info!(
        "Baked {}x{} coarse static warehouse far-shadow map from {} triangles (texel_bias={:.3}m)",
        FAR_SHADOW_MAP_SIZE,
        FAR_SHADOW_MAP_SIZE,
        triangles.len(),
        data.params.z,
    );
    *baked = true;
}

#[cfg(test)]
mod tests {
    use super::*;

    fn box_triangles(center: Vec3, half: Vec3) -> Vec<[Vec3; 3]> {
        let c = [
            center + Vec3::new(-half.x, -half.y, -half.z),
            center + Vec3::new(half.x, -half.y, -half.z),
            center + Vec3::new(half.x, half.y, -half.z),
            center + Vec3::new(-half.x, half.y, -half.z),
            center + Vec3::new(-half.x, -half.y, half.z),
            center + Vec3::new(half.x, -half.y, half.z),
            center + Vec3::new(half.x, half.y, half.z),
            center + Vec3::new(-half.x, half.y, half.z),
        ];
        let faces = [
            [0, 1, 2], [0, 2, 3], // -Z
            [4, 6, 5], [4, 7, 6], // +Z
            [0, 4, 5], [0, 5, 1], // -Y
            [3, 2, 6], [3, 6, 7], // +Y
            [0, 3, 7], [0, 7, 4], // -X
            [1, 5, 6], [1, 6, 2], // +X
        ];
        faces.into_iter().map(|[a, b, d]| [c[a], c[b], c[d]]).collect()
    }

    #[test]
    fn depth_rg_pack_unpack_precision() {
        for i in 0..=1000 {
            let d = i as f32 / 1000.0;
            let (hi, lo) = pack_depth_rg(d);
            let u = unpack_depth_rg(hi, lo);
            assert!((u - d).abs() < 2e-5, "d={d} unpacked={u}");
        }
    }

    #[test]
    fn roof_slab_shadows_floor_along_sun_ray() {
        let sun_tf = Transform::from_xyz(26.0, 34.0, 14.0)
            .looking_at(Vec3::new(-4.0, 0.0, -14.0), Vec3::Y);
        let sun_dir = sun_tf.forward().as_vec3();

        // Roof slab centered at (0, 10, 0), 8x0.4x8 m, plus floor reference points.
        let mut tris = box_triangles(Vec3::new(0.0, 10.0, 0.0), Vec3::new(4.0, 0.2, 4.0));
        // Add a distant pillar so bounds cover the floor projection cleanly.
        tris.extend(box_triangles(Vec3::new(-20.0, 5.0, -20.0), Vec3::new(1.0, 5.0, 1.0)));

        let data = bake_far_shadow_from_triangles(&tris, sun_tf.rotation, 256)
            .expect("bake should succeed");

        // Trace from roof center along sun_dir down to floor y = 0.
        let t = -10.0 / sun_dir.y;
        let floor_shadowed = Vec3::new(0.0, 10.0, 0.0) + sun_dir * t;
        let floor_sunlit = floor_shadowed + Vec3::new(12.0, 0.0, 0.0);

        let sample = |wp: Vec3| -> (f32, f32) {
            let p = data.uv_depth_from_world.transform_point3(wp);
            let px = (p.x * 256.0).floor().clamp(0.0, 255.0) as usize;
            let py = (p.y * 256.0).floor().clamp(0.0, 255.0) as usize;
            let o = (py * 256 + px) * 4;
            let occ = unpack_depth_rg(data.image.data[o], data.image.data[o + 1]);
            (p.z, occ)
        };

        let (d_sh, occ_sh) = sample(floor_shadowed);
        assert!(
            d_sh > occ_sh + 0.01,
            "floor point under roof should be shadowed: d={d_sh} occ={occ_sh}"
        );

        let (d_lit, occ_lit) = sample(floor_sunlit);
        assert!(
            d_lit <= occ_lit,
            "open floor point should be sunlit: d={d_lit} occ={occ_lit}"
        );
    }
}
