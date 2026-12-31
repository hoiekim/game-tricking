use bevy::{
    image::{ImageAddressMode, ImageSampler, ImageSamplerDescriptor},
    pbr::{ExtendedMaterial, MaterialExtension},
    prelude::*,
    render::{
        render_asset::RenderAssetUsages,
        render_resource::{
            AsBindGroup, Extent3d, ShaderRef, ShaderType, TextureDimension, TextureFormat,
        },
    },
};

pub type PainterlyMaterial = ExtendedMaterial<StandardMaterial, PainterlyToonExtension>;

#[derive(Clone, Copy, Debug, ShaderType, Reflect)]
#[allow(dead_code)]
pub struct PainterlyToonUniform {
    /// rgb: sunlit grazing rim color, a: rim intensity
    pub rim_color: Vec4,
    /// rgb: lifted atmospheric shadow tint (warm-taupe / periwinkle), a: upward ground bounce strength
    pub shadow_tint: Vec4,
    /// x: bands (< 0.5 = character gouache, >= 0.5 = environment gouache),
    /// y: rim_power, z: brush_strength, w: warm terminator scatter strength
    pub params: Vec4,
}

#[derive(Clone, Copy, Debug, ShaderType, Reflect)]
#[allow(dead_code)]
pub struct FarShadowUniform {
    /// Maps world coordinates directly into `(u, v, depth)` in `[0, 1]^3` for the baked
    /// coarse static warehouse shadow map.
    pub uv_depth_from_world: Mat4,
    /// x: enabled (1.0/0.0), y: 1.0 / map_size, z: normal_bias_world (m), w: depth_bias_world (m)
    pub params: Vec4,
}

impl Default for FarShadowUniform {
    fn default() -> Self {
        Self {
            uv_depth_from_world: Mat4::IDENTITY,
            params: Vec4::ZERO,
        }
    }
}

#[derive(Asset, AsBindGroup, Reflect, Debug, Clone)]
pub struct PainterlyToonExtension {
    #[uniform(100)]
    pub uniform: PainterlyToonUniform,
    #[uniform(101)]
    pub far_shadow: FarShadowUniform,
    #[texture(102)]
    #[sampler(103)]
    pub far_shadow_map: Option<Handle<Image>>,
}

impl Default for PainterlyToonExtension {
    fn default() -> Self {
        Self {
            uniform: PainterlyToonUniform {
                rim_color: Vec4::new(1.0, 0.92, 0.72, 0.28),
                shadow_tint: Vec4::new(0.42, 0.45, 0.58, 0.22),
                params: Vec4::new(4.0, 2.8, 0.24, 0.22),
            },
            far_shadow: FarShadowUniform::default(),
            far_shadow_map: None,
        }
    }
}

impl MaterialExtension for PainterlyToonExtension {
    fn fragment_shader() -> ShaderRef {
        "shaders/painterly_toon.wgsl".into()
    }
}

/// Full-body 21-bone curved-trajectory opaque drybrush smear material for the skinned character.
pub type CharacterSmearMaterial = ExtendedMaterial<StandardMaterial, CharacterSmearExtension>;

#[derive(Clone, Copy, Debug, ShaderType, Reflect)]
#[allow(dead_code)]
pub struct CharacterSmearUniform {
    /// World-space relative transforms mapping current bone pose -> past mid-arc.
    pub delta_mid: [Mat4; 24],
    /// World-space relative transforms mapping current bone pose -> past trailing-arc.
    pub delta_old: [Mat4; 24],
    /// World-space relative transforms mapping current bone pose -> velocity-predicted future mid-arc.
    pub delta_fut_mid: [Mat4; 24],
    /// World-space relative transforms mapping current bone pose -> velocity-predicted future leading-arc.
    pub delta_fut: [Mat4; 24],
    /// x: global smear strength (0..1), y: min displacement threshold (m),
    /// z: max displacement clamp (m), w: bristle spatial frequency multiplier
    pub smear_params: Vec4,
    /// Per-joint smear weights [0..24] packed 4 floats per Vec4.
    pub joint_weights: [Vec4; 6],
}

impl Default for CharacterSmearUniform {
    fn default() -> Self {
        Self {
            delta_mid: [Mat4::IDENTITY; 24],
            delta_old: [Mat4::IDENTITY; 24],
            delta_fut_mid: [Mat4::IDENTITY; 24],
            delta_fut: [Mat4::IDENTITY; 24],
            smear_params: Vec4::new(0.0, 0.22, 0.85, 1.0),
            joint_weights: [Vec4::ONE; 6],
        }
    }
}

#[derive(Asset, AsBindGroup, Reflect, Debug, Clone)]
pub struct CharacterSmearExtension {
    #[uniform(100)]
    pub uniform: PainterlyToonUniform,
    #[uniform(101)]
    pub smear: CharacterSmearUniform,
}

impl Default for CharacterSmearExtension {
    fn default() -> Self {
        Self {
            uniform: PainterlyToonUniform {
                rim_color: Vec4::new(1.0, 0.94, 0.78, 0.36),
                shadow_tint: Vec4::new(0.44, 0.46, 0.68, 0.38),
                params: Vec4::new(0.0, 2.5, 0.30, 0.34),
            },
            smear: CharacterSmearUniform::default(),
        }
    }
}

impl MaterialExtension for CharacterSmearExtension {
    fn vertex_shader() -> ShaderRef {
        "shaders/character_smear.wgsl".into()
    }
    fn fragment_shader() -> ShaderRef {
        "shaders/character_smear.wgsl".into()
    }
}

/// Build a sun-drenched matte gouache painterly material with custom lifted shadow tint.
pub fn painterly_mat_tinted(
    base_color: Color,
    perceptual_roughness: f32,
    metallic: f32,
    emissive: LinearRgba,
    rim_color: Vec4,
    shadow_tint: Vec4,
    brush_strength: f32,
    terminator_glow: f32,
    texture: Option<Handle<Image>>,
) -> PainterlyMaterial {
    ExtendedMaterial {
        base: StandardMaterial {
            base_color,
            base_color_texture: texture,
            perceptual_roughness: perceptual_roughness.max(0.76),
            metallic: metallic * 0.35,
            emissive,
            ..default()
        },
        extension: PainterlyToonExtension {
            uniform: PainterlyToonUniform {
                rim_color,
                shadow_tint,
                params: Vec4::new(4.0, 2.8, brush_strength, terminator_glow),
            },
            ..default()
        },
    }
}

/// Build a sun-drenched matte gouache painterly material (zero black ink outlines).
pub fn painterly_mat(
    base_color: Color,
    perceptual_roughness: f32,
    metallic: f32,
    emissive: LinearRgba,
    rim_color: Vec4,
    _ink_strength_unused: f32,
    texture: Option<Handle<Image>>,
) -> PainterlyMaterial {
    painterly_mat_tinted(
        base_color,
        perceptual_roughness,
        metallic,
        emissive,
        rim_color,
        // Luminous lifted warm-taupe / cool periwinkle shadow + warm sandstone floor bounce
        Vec4::new(0.44, 0.46, 0.58, 0.24),
        0.26,
        0.22,
        texture,
    )
}

/// Build a matte gouache painterly character material preserving all glTF PBR sculpt maps
/// (BaseColor, Tangent-Space Normal Map, Metallic/Roughness, Occlusion) while integrating
/// seamlessly with the sun-drenched gouache warehouse: soft planar value facets, warm peach-coral
/// shadow terminator scatter, lifted cool-indigo/periwinkle shadows, and golden sunlit rim.
pub fn character_stylized_pbr_mat(mut std_mat: StandardMaterial) -> PainterlyMaterial {
    std_mat.base_color = Color::WHITE;
    std_mat.cull_mode = None;
    ExtendedMaterial {
        base: std_mat,
        extension: PainterlyToonExtension {
            uniform: PainterlyToonUniform {
                rim_color: Vec4::new(1.0, 0.94, 0.78, 0.36),
                // Lifted cool-periwinkle shadow tint + rich golden courtyard floor bounce
                shadow_tint: Vec4::new(0.44, 0.46, 0.68, 0.38),
                // x = 0.0 activates Painterly Gouache Character Mode; z = brush dab; w = rosy terminator scatter
                params: Vec4::new(0.0, 2.5, 0.30, 0.34),
            },
            ..default()
        },
    }
}

/// Build the full-body 21-bone opaque drybrush smear material (`AlphaMode::Mask`, zero transparency!)
/// for the live skinned character mesh, preserving all glTF PBR sculpt textures.
pub fn character_smear_pbr_mat(mut std_mat: StandardMaterial) -> CharacterSmearMaterial {
    std_mat.base_color = Color::WHITE;
    std_mat.cull_mode = None;
    std_mat.double_sided = true;
    std_mat.alpha_mode = AlphaMode::Mask(0.5);
    ExtendedMaterial {
        base: std_mat,
        extension: CharacterSmearExtension::default(),
    }
}

fn hash2(x: i32, y: i32, seed: u32) -> f32 {
    let mut h = (x.wrapping_mul(374761393) ^ y.wrapping_mul(668265263)) as u32 ^ seed;
    h = (h ^ (h >> 13)).wrapping_mul(1274126177);
    ((h ^ (h >> 16)) & 0xFFFF) as f32 / 65535.0
}

fn smooth_noise(x: f32, y: f32, seed: u32) -> f32 {
    let ix = x.floor() as i32;
    let iy = y.floor() as i32;
    let fx = x - ix as f32;
    let fy = y - iy as f32;
    let ux = fx * fx * (3.0 - 2.0 * fx);
    let uy = fy * fy * (3.0 - 2.0 * fy);
    let a = hash2(ix, iy, seed);
    let b = hash2(ix + 1, iy, seed);
    let c = hash2(ix, iy + 1, seed);
    let d = hash2(ix + 1, iy + 1, seed);
    let ab = a + (b - a) * ux;
    let cd = c + (d - c) * ux;
    ab + (cd - ab) * uy
}

fn make_repeating_image(width: u32, height: u32, data: Vec<u8>) -> Image {
    let mut img = Image::new(
        Extent3d {
            width,
            height,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        data,
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::RENDER_WORLD,
    );
    img.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
        address_mode_u: ImageAddressMode::Repeat,
        address_mode_v: ImageAddressMode::Repeat,
        ..default()
    });
    img
}

/// Broad directional gouache brush wash helper (multi-scale chunky organic flat-brush dabs).
fn gouache_wash(x: f32, y: f32, scale_x: f32, scale_y: f32, seed: u32) -> f32 {
    let a = smooth_noise(x * scale_x, y * scale_y, seed);
    let b = smooth_noise(
        x * scale_x * 2.1 + 17.0,
        y * scale_y * 2.1 + 9.0,
        seed.wrapping_add(47),
    );
    a * 0.65 + b * 0.35
}

/// Broad-brush gouache sunlit industrial concrete warehouse floor slabs (4x4 poured concrete
/// bays with hand-wobbled expansion joints, warm sunlit plaster-sand & cool slate-dust washes,
/// subtle traffic scuffs, and chalky trowel texture).
pub fn create_warehouse_floor_texture() -> Image {
    let size = 512usize;
    let mut data = vec![0u8; size * size * 4];
    let slab = size as f32 / 2.0; // 2x2 large concrete slabs per tile (world-UV scaled per meter)

    for y in 0..size {
        for x in 0..size {
            let fx = x as f32;
            let fy = y as f32;

            let warp_x = (smooth_noise(fx * 0.032, fy * 0.032, 31) - 0.5) * 3.8;
            let warp_y = (smooth_noise(fx * 0.032 + 9.0, fy * 0.032 + 4.0, 53) - 0.5) * 3.8;
            let wx = (fx + warp_x).rem_euclid(size as f32);
            let wy = (fy + warp_y).rem_euclid(size as f32);

            let sx = wx.rem_euclid(slab);
            let sy = wy.rem_euclid(slab);
            let tile_x = (wx / slab).floor() as i32;
            let tile_y = (wy / slab).floor() as i32;

            let slab_var = (hash2(tile_x, tile_y, 109) - 0.5) * 0.065;
            let stroke_h = gouache_wash(fx, fy, 0.018, 0.065, 11);
            let stroke_v = gouache_wash(fx, fy, 0.060, 0.020, 79);
            let dust_patch = smooth_noise(fx * 0.014, fy * 0.014, 317);
            let micro = (smooth_noise(fx * 0.16, fy * 0.16, 227) - 0.5) * 0.032;

            // Sunlit warm-stone industrial concrete (pale dove-sandstone & cool slate trowel washes)
            let val = slab_var + (stroke_h - 0.5) * 0.11 + (stroke_v - 0.5) * 0.07 + micro;
            let mut r = 0.69 + val * 1.02 + (dust_patch - 0.5) * 0.09;
            let mut g = 0.67 + val * 0.99 + (dust_patch - 0.5) * 0.08;
            let mut b = 0.64 + val * 0.96 + (0.5 - dust_patch) * 0.05;

            // Subtle worn chalky floor-polish / sunlit dust sheen streaks
            let scuff = smooth_noise(fx * 0.045 + fy * 0.015, fy * 0.022, 419);
            if scuff > 0.64 {
                let s = ((scuff - 0.64) * 1.8).clamp(0.0, 0.25);
                r += s * 0.14;
                g += s * 0.12;
                b += s * 0.08;
            }

            // Crisp hand-painted concrete expansion joints with bevel catchlight
            let dist_x = sx.min(slab - sx);
            let dist_y = sy.min(slab - sy);
            let edge_d = dist_x.min(dist_y);
            if sx > 3.5 && sx < 8.5 || sy > 3.5 && sy < 8.5 {
                r += 0.028;
                g += 0.026;
                b += 0.020;
            }
            if edge_d < 3.5 {
                let t = (edge_d / 3.5).clamp(0.0, 1.0);
                let seam = 0.62 + t * 0.38;
                r *= seam * 0.96;
                g *= seam * 0.97;
                b *= seam * 1.02;
            }

            let idx = (y * size + x) * 4;
            data[idx] = (r.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 1] = (g.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 2] = (b.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 3] = 255;
        }
    }

    make_repeating_image(size as u32, size as u32, data)
}

/// Broad-brush gouache poured / board-formed architectural concrete for warehouse piers,
/// loading docks, machinery plinths, and mezzanine structure.
pub fn create_industrial_concrete_texture(seed: u32) -> Image {
    let size = 512usize;
    let mut data = vec![0u8; size * size * 4];

    for y in 0..size {
        for x in 0..size {
            let fx = x as f32;
            let fy = y as f32;
            let lift_row = (y / 128) as i32;
            let ly = fy.rem_euclid(128.0);
            let lift_var = (hash2(lift_row, 7, seed + 17) - 0.5) * 0.07;

            let wash_h = gouache_wash(fx, fy, 0.015, 0.055, seed + 31);
            let wash_v = gouache_wash(fx, fy, 0.045, 0.015, seed + 67);
            let stain = smooth_noise(fx * 0.025, fy * 0.012, seed + 113);

            let mut r = 0.67 + lift_var + (wash_h - 0.5) * 0.12 + (wash_v - 0.5) * 0.07;
            let mut g = 0.65 + lift_var + (wash_h - 0.5) * 0.11 + (wash_v - 0.5) * 0.06;
            let mut b = 0.62 + lift_var + (wash_h - 0.5) * 0.09 + (0.5 - stain) * 0.07;

            // Subtle warm ochre water-streak patina
            if stain > 0.62 {
                let s = ((stain - 0.62) * 1.9).clamp(0.0, 0.28);
                r = r * (1.0 - s) + 0.58 * s;
                g = g * (1.0 - s) + 0.50 * s;
                b = b * (1.0 - s) + 0.42 * s;
            }

            // Formwork horizontal lift seam & subtle bevel catchlight
            if ly < 3.5 {
                let f = 0.78 + (ly / 3.5) * 0.22;
                r *= f;
                g *= f;
                b *= f * 1.03;
            } else if ly < 9.0 {
                let hi = (1.0 - (ly - 3.5) / 5.5) * 0.04;
                r += hi;
                g += hi * 0.96;
                b += hi * 0.88;
            }

            // Formwork tie-rod indents (spaced cleanly on each concrete lift)
            let tx = (fx.rem_euclid(128.0) - 64.0).abs();
            let ty = (ly - 64.0).abs();
            if tx * tx + ty * ty < 34.0 {
                let d = ((tx * tx + ty * ty).sqrt() / 5.8).clamp(0.0, 1.0);
                let s = 0.68 + d * 0.32;
                r *= s;
                g *= s;
                b *= s * 1.04;
            }

            let idx = (y * size + x) * 4;
            data[idx] = (r.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 1] = (g.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 2] = (b.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 3] = 255;
        }
    }

    make_repeating_image(size as u32, size as u32, data)
}

/// Broad-brush gouache weathered industrial brick masonry: sun-warmed terracotta, burnt sienna,
/// dusty ochre, and faded lime-plaster patches with hand-wobbled mortar courses.
pub fn create_weathered_brick_wall_texture(seed: u32) -> Image {
    let size = 512usize;
    let mut data = vec![0u8; size * size * 4];
    let brick_w = 64.0_f32;
    let brick_h = 32.0_f32;

    for y in 0..size {
        for x in 0..size {
            let fx = x as f32;
            let fy = y as f32;

            // Gentle hand-painted wobble so brick courses feel brushed, not rigid CAD grids
            let wx = (fx + (smooth_noise(fx * 0.035, fy * 0.035, seed + 5) - 0.5) * 4.2)
                .rem_euclid(size as f32);
            let wy = (fy + (smooth_noise(fx * 0.035 + 7.0, fy * 0.035, seed + 11) - 0.5) * 3.4)
                .rem_euclid(size as f32);

            let row = (wy / brick_h).floor() as i32;
            let off_x = ((row.rem_euclid(2)) as f32) * (brick_w * 0.5);
            let bx = (wx + off_x).rem_euclid(brick_w);
            let by = wy.rem_euclid(brick_h);
            let col = ((wx + off_x) / brick_w).floor() as i32;

            let bv = hash2(col, row, seed + 19);
            let bt = hash2(col + 13, row + 7, seed + 43);
            let wash_h = gouache_wash(fx, fy, 0.016, 0.048, seed + 101);
            let plaster = smooth_noise(fx * 0.012, fy * 0.016, seed + 211);

            // Warm kiln-fired gouache brick palette: terracotta, burnt ochre, dusty coral, umber-brick
            let (base_r, base_g, base_b) = if bt < 0.25 {
                (0.68, 0.36, 0.27) // Deep sun-baked terracotta
            } else if bt < 0.55 {
                (0.76, 0.44, 0.32) // Classic warm industrial red-ochre brick
            } else if bt < 0.80 {
                (0.78, 0.52, 0.38) // Sun-bleached dusty sienna
            } else {
                (0.62, 0.42, 0.36) // Cool weathered kiln-clinker brick
            };

            let delta = (bv - 0.5) * 0.11 + (wash_h - 0.5) * 0.13;
            let mut r = base_r + delta;
            let mut g = base_g + delta * 0.85;
            let mut b = base_b + delta * 0.72;

            // Subtle aged lime-wash / pale chalky plaster patina across sections of the brick wall
            if plaster > 0.64 {
                let p = ((plaster - 0.64) * 2.1).clamp(0.0, 0.46);
                r = r * (1.0 - p) + 0.82 * p;
                g = g * (1.0 - p) + 0.77 * p;
                b = b * (1.0 - p) + 0.70 * p;
            }

            // Warm sunlit top-edge catchlight on each brick
            if by > 3.0 && by < 7.0 {
                r += 0.045;
                g += 0.036;
                b += 0.022;
            }

            // Warm sandy-gray lime mortar joints
            let edge = bx.min(brick_w - bx).min(by.min(brick_h - by));
            if edge < 3.2 {
                let t = (edge / 3.2).clamp(0.0, 1.0);
                let m = 1.0 - t;
                r = r * t + 0.66 * m;
                g = g * t + 0.62 * m;
                b = b * t + 0.57 * m;
            }

            let idx = (y * size + x) * 4;
            data[idx] = (r.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 1] = (g.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 2] = (b.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 3] = 255;
        }
    }

    make_repeating_image(size as u32, size as u32, data)
}

fn paint_gouache_stroke(
    data: &mut [u8],
    size: usize,
    x0: f32,
    y0: f32,
    x1: f32,
    y1: f32,
    radius: f32,
    rgb: [f32; 3],
    opacity: f32,
    seed: u32,
) {
    let pad = radius + 6.0;
    let min_x = (x0.min(x1) - pad).max(0.0) as usize;
    let max_x = (x0.max(x1) + pad).min((size - 1) as f32) as usize;
    let min_y = (y0.min(y1) - pad).max(0.0) as usize;
    let max_y = (y0.max(y1) + pad).min((size - 1) as f32) as usize;

    let dx = x1 - x0;
    let dy = y1 - y0;
    let len_sq = (dx * dx + dy * dy).max(0.001);

    for y in min_y..=max_y {
        for x in min_x..=max_x {
            let px = x as f32 - x0;
            let py = y as f32 - y0;
            let t = ((px * dx + py * dy) / len_sq).clamp(0.0, 1.0);
            let cx = x0 + dx * t;
            let cy = y0 + dy * t;
            let dist = ((x as f32 - cx).powi(2) + (y as f32 - cy).powi(2)).sqrt();
            let brush_edge = (smooth_noise(x as f32 * 0.08, y as f32 * 0.08, seed) - 0.5) * 3.5;
            if dist <= radius + brush_edge {
                let edge_soft = ((radius + brush_edge - dist) / 3.5).clamp(0.0, 1.0);
                let bristle = 0.88 + 0.24 * smooth_noise(x as f32 * 0.12, y as f32 * 0.04, seed + 7);
                let a = (opacity * edge_soft * bristle).clamp(0.0, 0.92);
                let idx = (y * size + x) * 4;
                let hi = if dist < radius * 0.4 && py < 0.0 { 1.07 } else { 1.0 };
                data[idx] = (data[idx] as f32 * (1.0 - a) + (rgb[0] * hi).clamp(0.0, 1.0) * 255.0 * a) as u8;
                data[idx + 1] =
                    (data[idx + 1] as f32 * (1.0 - a) + (rgb[1] * hi).clamp(0.0, 1.0) * 255.0 * a) as u8;
                data[idx + 2] =
                    (data[idx + 2] as f32 * (1.0 - a) + (rgb[2] * hi).clamp(0.0, 1.0) * 255.0 * a) as u8;
            }
        }
    }
}

/// Painterly gouache street-art mural painted over weathered industrial brick: broad sunlit
/// color-block washes, bold graphic sweeps, and weathered paint letting brick mortar breathe
/// through — harmonizes seamlessly with the Kuwahara & Voronoi gouache pipeline (no harsh ink!).
pub fn create_graffiti_wall_texture(seed: u32) -> Image {
    let size = 512usize;
    let mut img = create_weathered_brick_wall_texture(seed);
    let data = &mut img.data;

    let palette: [[f32; 3]; 5] = [
        [0.18, 0.64, 0.68], // Sunlit gouache turquoise
        [0.92, 0.68, 0.24], // Warm ochre-mustard gold
        [0.84, 0.32, 0.24], // Gouache coral-vermilion
        [0.32, 0.44, 0.68], // Dusty cobalt-slate blue
        [0.92, 0.87, 0.76], // Creamy chalk white
    ];

    // Broad painterly mural background color blocks with weathered brick showing through
    for i in 0..4i32 {
        let bx0 = (24.0 + hash2(i, 1, seed + 41) * 260.0) as usize;
        let by0 = (150.0 + hash2(i, 2, seed + 42) * 190.0) as usize;
        let bw = (120.0 + hash2(i, 3, seed + 43) * 160.0) as usize;
        let bh = (110.0 + hash2(i, 4, seed + 44) * 150.0) as usize;
        let col = palette[(i as usize + seed as usize) % palette.len()];
        for y in by0..(by0 + bh).min(size) {
            for x in bx0..(bx0 + bw).min(size) {
                let n = gouache_wash(x as f32, y as f32, 0.025, 0.045, seed + 99 + i as u32 * 13);
                if n > 0.30 {
                    let idx = (y * size + x) * 4;
                    let blend = ((n - 0.30) * 1.15).clamp(0.0, 0.62);
                    data[idx] = (data[idx] as f32 * (1.0 - blend) + col[0] * 255.0 * blend) as u8;
                    data[idx + 1] =
                        (data[idx + 1] as f32 * (1.0 - blend) + col[1] * 255.0 * blend) as u8;
                    data[idx + 2] =
                        (data[idx + 2] as f32 * (1.0 - blend) + col[2] * 255.0 * blend) as u8;
                }
            }
        }
    }

    // Sweeping graphic street-art mural geometry (deep slate shadow + vibrant gouache pigment fills)
    let strokes: [([f32; 4], usize); 14] = [
        ([48.0, 236.0, 140.0, 218.0], 0),
        ([140.0, 218.0, 58.0, 344.0], 0),
        ([58.0, 344.0, 148.0, 332.0], 0),
        ([164.0, 354.0, 206.0, 206.0], 1),
        ([206.0, 206.0, 252.0, 354.0], 1),
        ([178.0, 294.0, 238.0, 286.0], 1),
        ([274.0, 212.0, 268.0, 362.0], 2),
        ([274.0, 288.0, 344.0, 218.0], 2),
        ([274.0, 288.0, 352.0, 358.0], 2),
        ([374.0, 224.0, 444.0, 240.0], 4),
        ([444.0, 240.0, 378.0, 354.0], 4),
        ([42.0, 386.0, 462.0, 362.0], 3),
        ([462.0, 362.0, 424.0, 334.0], 3),
        ([96.0, 194.0, 410.0, 180.0], 1),
    ];

    // Deep slate-indigo drop shadow (rich painterly depth, never harsh pure black!)
    for (si, ([x0, y0, x1, y1], _)) in strokes.iter().enumerate() {
        paint_gouache_stroke(
            data,
            size,
            *x0 + 6.0,
            *y0 + 7.0,
            *x1 + 6.0,
            *y1 + 7.0,
            18.0,
            [0.18, 0.20, 0.28],
            0.68,
            seed + 300 + si as u32,
        );
    }
    // Bold gouache pigment strokes
    for (si, ([x0, y0, x1, y1], ci)) in strokes.iter().enumerate() {
        let col = palette[(ci + seed as usize) % palette.len()];
        paint_gouache_stroke(
            data,
            size,
            *x0,
            *y0,
            *x1,
            *y1,
            14.5,
            col,
            0.84,
            seed + 500 + si as u32,
        );
    }
    // Creamy sunlit brush highlight accents
    for (si, ([x0, y0, x1, y1], _)) in strokes.iter().step_by(2).enumerate() {
        paint_gouache_stroke(
            data,
            size,
            *x0 - 3.0,
            *y0 - 3.0,
            *x1 - 3.0,
            *y1 - 3.0,
            3.5,
            [0.95, 0.92, 0.84],
            0.72,
            seed + 700 + si as u32,
        );
    }

    img
}

/// Broad-brush gouache corrugated shipping container steel with warm sunlit rib ridges,
/// cool slate shadow flutes, weathered rust washes, and painted stencil ID markings.
pub fn create_corrugated_container_texture(base_rgb: [f32; 3]) -> Image {
    let size = 256usize;
    let mut data = vec![0u8; size * size * 4];

    for y in 0..size {
        for x in 0..size {
            let fx = x as f32;
            let fy = y as f32;
            let rib_phase = (fx + (smooth_noise(fx * 0.04, fy * 0.04, 811) - 0.5) * 1.4)
                * std::f32::consts::TAU
                / 16.0;
            let rib = rib_phase.sin() * 0.11;
            let wash = (gouache_wash(fx, fy, 0.025, 0.045, 839) - 0.5) * 0.12;
            let rust_n = smooth_noise(fx * 0.045, fy * 0.032, 881);
            let streak = smooth_noise(fx * 0.11, fy * 0.018, 919);

            let mut r = base_rgb[0] + rib * 1.05 + wash;
            let mut g = base_rgb[1] + rib * 0.90 + wash * 0.9;
            let mut b = base_rgb[2] + rib * 0.78 + wash * 0.85;

            // Cool violet-slate tint inside shadowed corrugation troughs
            if rib < -0.04 {
                let s = ((-rib - 0.04) * 2.5).clamp(0.0, 0.25);
                r *= 1.0 - s * 0.35;
                g *= 1.0 - s * 0.22;
                b += s * 0.08;
            }

            // Warm painterly iron-oxide rust streaks
            if rust_n > 0.58 || streak > 0.72 {
                let m = 0.42;
                r = r * (1.0 - m) + 0.48 * m;
                g = g * (1.0 - m) + 0.25 * m;
                b = b * (1.0 - m) + 0.16 * m;
            }

            // Faded creamy stenciled freight ID stripe
            if y > 106 && y < 134 && x > 32 && x < 216 && (x % 22 < 13) && rust_n < 0.64 {
                let m = 0.76;
                r = r * (1.0 - m) + 0.90 * m;
                g = g * (1.0 - m) + 0.86 * m;
                b = b * (1.0 - m) + 0.76 * m;
            }

            let idx = (y * size + x) * 4;
            data[idx] = (r.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 1] = (g.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 2] = (b.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 3] = 255;
        }
    }

    make_repeating_image(size as u32, size as u32, data)
}



/// Large-panel streetwear color-blocked fabric texture (solid bold panels with painterly folds
/// and crisp ink seam — matches Board 1 Images 1, 2, 5, 7).
pub fn create_colorblock_cloth_texture(
    top_rgb: [f32; 3],
    bot_rgb: [f32; 3],
    accent_rgb: [f32; 3],
    seed: u32,
) -> Image {
    let size = 256usize;
    let mut data = vec![0u8; size * size * 4];

    for y in 0..size {
        for x in 0..size {
            let fold = (smooth_noise(x as f32 * 0.045, y as f32 * 0.025, seed + 31) - 0.5) * 0.13;
            let weave = (smooth_noise(x as f32 * 0.35, y as f32 * 0.35, seed + 91) - 0.5) * 0.04;
            let base = if y < 86 {
                top_rgb
            } else if y < 104 {
                accent_rgb
            } else {
                bot_rgb
            };

            let mut r = base[0] + fold + weave;
            let mut g = base[1] + fold + weave;
            let mut b = base[2] + fold + weave;

            // Subtle vertical painterly drapery shading (no distracting horizontal rings!)
            let drape = (smooth_noise(x as f32 * 0.07, y as f32 * 0.015, seed + 55) - 0.5) * 0.09;
            r += drape;
            g += drape;
            b += drape;

            let idx = (y * size + x) * 4;
            data[idx] = (r.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 1] = (g.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 2] = (b.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 3] = 255;
        }
    }

    make_repeating_image(size as u32, size as u32, data)
}

/// High-resolution 512x512 hand-painted anime face texture (Board 1 Images 1, 5, 7):
/// balanced youthful proportions with large expressive eyes, dark lashes, glossy highlights,
/// rosy cheek blush, petite nose, and confident anime smile.
pub fn create_anime_face_texture() -> Image {
    let size = 512usize;
    let mut data = vec![0u8; size * size * 4];

    for y in 0..size {
        for x in 0..size {
            let fy = y as f32 / size as f32;
            let grain = (smooth_noise(x as f32 * 0.15, y as f32 * 0.15, 777) - 0.5) * 0.022;
            let r = (0.96 - fy * 0.04 + grain).clamp(0.0, 1.0);
            let g = (0.79 - fy * 0.05 + grain).clamp(0.0, 1.0);
            let b = (0.68 - fy * 0.05 + grain).clamp(0.0, 1.0);
            let idx = (y * size + x) * 4;
            data[idx] = (r * 255.0) as u8;
            data[idx + 1] = (g * 255.0) as u8;
            data[idx + 2] = (b * 255.0) as u8;
            data[idx + 3] = 255;
        }
    }

    let blend_pixel = |data: &mut [u8], x: usize, y: usize, rgb: [f32; 3], alpha: f32| {
        if x >= size || y >= size || alpha <= 0.001 {
            return;
        }
        let a = alpha.clamp(0.0, 1.0);
        let idx = (y * size + x) * 4;
        data[idx] = (data[idx] as f32 * (1.0 - a) + rgb[0] * 255.0 * a) as u8;
        data[idx + 1] = (data[idx + 1] as f32 * (1.0 - a) + rgb[1] * 255.0 * a) as u8;
        data[idx + 2] = (data[idx + 2] as f32 * (1.0 - a) + rgb[2] * 255.0 * a) as u8;
    };

    // Soft rosy coral anime cheek blush under the eyes
    for cx in [210.0_f32, 302.0] {
        let cy = 314.0_f32;
        for y in 292..338 {
            for x in (cx as usize - 26)..(cx as usize + 26) {
                let dx = (x as f32 - cx) / 21.0;
                let dy = (y as f32 - cy) / 13.0;
                let d2 = dx * dx + dy * dy;
                if d2 < 1.0 {
                    let a = (1.0 - d2).powf(1.5) * 0.42;
                    blend_pixel(&mut data, x, y, [0.95, 0.42, 0.40], a);
                }
            }
        }
    }

    // Large, expressive anime eyes positioned cleanly in mid-face (y = 282, x = 222 & 290)
    for (ei, &ecx) in [221.0_f32, 291.0].iter().enumerate() {
        let ecy = 282.0_f32;
        let side = if ei == 0 { -1.0_f32 } else { 1.0 };

        // 1. Soft eyelid crease
        for dx_i in -18..=18 {
            let x = (ecx + dx_i as f32) as usize;
            let t = dx_i as f32 / 18.0;
            let y = (ecy - 20.0 + t * t * 6.5) as usize;
            blend_pixel(&mut data, x, y, [0.56, 0.32, 0.26], 0.58);
        }

        // 2. White sclera oval
        for y in 260..304 {
            for x in (ecx as usize - 20)..=(ecx as usize + 20) {
                let dx = (x as f32 - ecx) / 17.5;
                let dy = (y as f32 - ecy) / 15.0;
                if dx * dx + dy * dy <= 1.0 {
                    let top_sh = if (y as f32) < ecy - 4.0 { 0.87 } else { 0.99 };
                    blend_pixel(&mut data, x, y, [top_sh * 0.98, top_sh * 0.98, top_sh], 1.0);
                }
            }
        }

        // 3. Large luminous golden-amber anime iris (pops beautifully against teal hair!)
        let icx = ecx - side * 1.2;
        let icy = ecy + 1.5;
        for y in 264..300 {
            for x in (icx as usize - 14)..=(icx as usize + 14) {
                let dx = (x as f32 - icx) / 11.8;
                let dy = (y as f32 - icy) / 13.5;
                let r2 = dx * dx + dy * dy;
                if r2 <= 1.0 {
                    let grad = ((y as f32 - (icy - 12.0)) / 24.0).clamp(0.0, 1.0);
                    let col = if r2 > 0.74 {
                        [0.12, 0.08, 0.11]
                    } else if r2 < 0.20 {
                        [0.07, 0.05, 0.08]
                    } else {
                        [
                            0.28 + grad * 0.66,
                            0.18 + grad * 0.48,
                            0.12 + grad * 0.16,
                        ]
                    };
                    blend_pixel(&mut data, x, y, col, 1.0);
                }
            }
        }

        // 4. Twin crisp glossy anime catchlights
        for &(hx, hy, hr) in &[(icx - 4.2, icy - 5.4, 3.8_f32), (icx + 4.4, icy + 4.8, 2.2)] {
            for y in (hy as usize - 5)..=(hy as usize + 5) {
                for x in (hx as usize - 5)..=(hx as usize + 5) {
                    let d = ((x as f32 - hx).powi(2) + (y as f32 - hy).powi(2)).sqrt();
                    if d <= hr {
                        blend_pixel(&mut data, x, y, [1.0, 1.0, 1.0], 1.0);
                    }
                }
            }
        }

        // 5. Bold dark-ink upper lash arc with stylish winged outer corner
        for dx_i in -21..=21 {
            let fx = dx_i as f32;
            let t = fx / 19.0;
            let x = (ecx + fx) as usize;
            let curve_y = ecy - 14.2 + t * t * 9.5
                - (if fx * side > 11.0 {
                    (fx.abs() - 11.0) * 0.55
                } else {
                    0.0
                });
            let thick = if t.abs() < 0.78 { 5.4 } else { 3.4 };
            for dy_i in -5..=5 {
                let py = curve_y + dy_i as f32;
                let dist = (py - curve_y).abs();
                if dist <= thick * 0.55 {
                    blend_pixel(&mut data, x, py as usize, [0.05, 0.04, 0.07], 1.0);
                }
            }
        }
        // Subtle lower lash line
        for dx_i in -13..=13 {
            let t = dx_i as f32 / 13.0;
            let x = (ecx + dx_i as f32) as usize;
            let y = (ecy + 14.8 - t * t * 3.0) as usize;
            blend_pixel(&mut data, x, y, [0.14, 0.10, 0.13], 0.80);
        }

        // 6. Expressive arched dark-teal eyebrows
        for dx_i in -19..=18 {
            let fx = dx_i as f32;
            let t = fx / 18.0;
            let x = (ecx + fx) as usize;
            let brow_y = ecy - 29.0 + t * t * 5.2 - side * t * 2.5;
            for dy_i in -2..=2 {
                blend_pixel(
                    &mut data,
                    x,
                    (brow_y + dy_i as f32) as usize,
                    [0.06, 0.22, 0.28],
                    0.96,
                );
            }
        }
    }

    // Crisp petite anime nose shadow (x=256, y=318)
    for dy in 0..9 {
        for dx in -2..=2 {
            let x = (256 + dx) as usize;
            let y = (314 + dy) as usize;
            if dx >= 0 {
                blend_pixel(&mut data, x, y, [0.70, 0.44, 0.36], 0.70);
            }
        }
    }

    // Youthful confident anime smile & soft coral lower lip (x=256, y=350)
    for dx_i in -14..=14 {
        let t = dx_i as f32 / 14.0;
        let x = (256 + dx_i) as usize;
        let my = (350.0 - t * t * 3.5 - t * 1.4) as usize;
        blend_pixel(&mut data, x, my, [0.34, 0.14, 0.15], 0.96);
        blend_pixel(&mut data, x, my + 1, [0.54, 0.24, 0.22], 0.70);
        if t.abs() < 0.58 {
            blend_pixel(&mut data, x, my + 3, [0.92, 0.52, 0.48], 0.52);
            blend_pixel(&mut data, x, my + 4, [0.92, 0.52, 0.48], 0.35);
        }
    }

    make_repeating_image(size as u32, size as u32, data)
}

/// Glossy teal-turquoise anime hair strand texture with dark ocean roots, bright cyan sheen halo,
/// and fine directional painted hair-strand streaks (Board 1 Image 7).
pub fn create_anime_hair_texture() -> Image {
    let size = 256usize;
    let mut data = vec![0u8; size * size * 4];

    for y in 0..size {
        for x in 0..size {
            let v = y as f32 / size as f32; // 0 = root/crown, 1 = tip
            let streak = smooth_noise(x as f32 * 0.45, y as f32 * 0.04, 515);

            // Rich teal gradient: deep teal-navy roots/tips, vibrant turquoise mid-length
            let mid = (1.0 - (v - 0.45).abs() * 1.8).clamp(0.0, 1.0);
            let mut r = 0.06 + mid * 0.10 + (streak - 0.5) * 0.06;
            let mut g = 0.34 + mid * 0.32 + (streak - 0.5) * 0.12;
            let mut b = 0.42 + mid * 0.30 + (streak - 0.5) * 0.12;

            // Stylized anime glossy angel-ring highlight band near v = 0.30..0.40
            let halo = (-((v - 0.34) / 0.065).powi(2)).exp();
            let halo_break = if streak > 0.32 { 1.0 } else { 0.35 };
            let h_add = halo * halo_break * 0.32;
            r += h_add * 0.65;
            g += h_add * 1.0;
            b += h_add * 0.95;

            let idx = (y * size + x) * 4;
            data[idx] = (r.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 1] = (g.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 2] = (b.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 3] = 255;
        }
    }

    make_repeating_image(size as u32, size as u32, data)
}

/// Cream-white streetwear graphic crop tee with bold retro red/charcoal street emblem on front chest
/// (Board 1 Image 7).
pub fn create_graphic_tee_texture() -> Image {
    let size = 256usize;
    let mut data = vec![0u8; size * size * 4];

    for y in 0..size {
        for x in 0..size {
            let fold = (smooth_noise(x as f32 * 0.08, y as f32 * 0.04, 303) - 0.5) * 0.06;
            let mut r = 0.95 + fold;
            let mut g = 0.92 + fold;
            let mut b = 0.85 + fold;

            // Front chest is centered around u = 0.5 (x = 128), v = 0.38..0.68 (y = 95..175)
            let dx = x as f32 - 128.0;
            let dy = y as f32 - 135.0;
            // Stylized bold red street graphic swoop + dark charcoal bars
            if dx.abs() < 34.0 && dy.abs() < 26.0 {
                let wave = (dx * 0.14).sin() * 8.0;
                if (dy - wave).abs() < 11.0 {
                    r = 0.86;
                    g = 0.22;
                    b = 0.16;
                } else if dy > 14.0 && dy < 21.0 {
                    r = 0.14;
                    g = 0.18;
                    b = 0.24;
                }
            }

            let idx = (y * size + x) * 4;
            data[idx] = (r.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 1] = (g.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 2] = (b.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 3] = 255;
        }
    }

    make_repeating_image(size as u32, size as u32, data)
}

/// Chunky color-blocked high-top sneaker upper texture with mustard-gold, cream, dark-ink seams,
/// and crisp sneaker laces across the instep (Board 1 Images 2, 3, 6).
pub fn create_sneaker_texture() -> Image {
    let size = 256usize;
    let mut data = vec![0u8; size * size * 4];

    for y in 0..size {
        for x in 0..size {
            // u = 0 is toe tip, u = 1 is heel; v around 0.25 is top instep
            let u = x as f32 / size as f32;
            let v = y as f32 / size as f32;
            let mut r: f32 = 0.92;
            let mut g: f32 = 0.64;
            let mut b: f32 = 0.16;

            // Cream toe cap & side panel swoop
            if u < 0.24 || (u > 0.36 && u < 0.68 && (v > 0.42 && v < 0.72)) {
                r = 0.94;
                g = 0.91;
                b = 0.84;
            }
            // Vermilion-red heel accent
            if u > 0.74 {
                r = 0.82;
                g = 0.22;
                b = 0.16;
            }
            // Dark charcoal lace tongue + crisp cream lace cross-bars along top instep (v ≈ 0.18..0.34)
            if u > 0.26 && u < 0.66 && v > 0.16 && v < 0.36 {
                r = 0.14;
                g = 0.16;
                b = 0.22;
                if (x % 18) < 7 {
                    r = 0.96;
                    g = 0.94;
                    b = 0.88;
                }
            }
            // Ink seam accents
            if (x as i32 - 62).abs() <= 1 || (x as i32 - 190).abs() <= 1 {
                r *= 0.22;
                g *= 0.22;
                b *= 0.26;
            }

            let idx = (y * size + x) * 4;
            data[idx] = (r.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 1] = (g.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 2] = (b.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 3] = 255;
        }
    }

    make_repeating_image(size as u32, size as u32, data)
}

/// Soft alpha-feathered warm golden afternoon sunbeam gradient.
pub fn create_soft_sunbeam_texture() -> Image {
    let size = 256usize;
    let mut data = vec![0u8; size * size * 4];
    for y in 0..size {
        let v = y as f32 / (size - 1) as f32;
        let v_fade = (v / 0.18).clamp(0.0, 1.0) * ((1.0 - v) / 0.58).clamp(0.0, 1.0);
        for x in 0..size {
            let u = x as f32 / (size - 1) as f32;
            let dx = (u - 0.5).abs() * 2.0;
            let h_fade = (1.0 - dx * dx).max(0.0).powf(2.4);
            let streak = 0.78 + 0.22 * (u * 11.0).sin().abs();
            let alpha = (v_fade * h_fade * streak * 0.14).clamp(0.0, 1.0);
            let idx = (y * size + x) * 4;
            data[idx] = 255;
            data[idx + 1] = 236;
            data[idx + 2] = 186;
            data[idx + 3] = (alpha * 255.0) as u8;
        }
    }
    let mut img = Image::new(
        Extent3d {
            width: size as u32,
            height: size as u32,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        data,
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::RENDER_WORLD,
    );
    img.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
        address_mode_u: ImageAddressMode::ClampToEdge,
        address_mode_v: ImageAddressMode::ClampToEdge,
        ..default()
    });
    img
}

/// Subtle soft slate-indigo sole contact shadow (grounds feet without double-darkening inside cast shadows).
pub fn create_contact_shadow_texture() -> Image {
    let size = 128usize;
    let mut data = vec![0u8; size * size * 4];
    for y in 0..size {
        for x in 0..size {
            let u = (x as f32 / (size - 1) as f32) * 2.0 - 1.0;
            let v = (y as f32 / (size - 1) as f32) * 2.0 - 1.0;
            let r2 = (u * u + v * v).min(1.0);
            let core = (1.0 - (r2 * 2.3).min(1.0)).powf(1.8) * 0.28;
            let halo = (1.0 - r2).powf(2.2) * 0.22;
            let alpha = (core + halo).clamp(0.0, 0.46);
            let idx = (y * size + x) * 4;
            data[idx] = 32;
            data[idx + 1] = 34;
            data[idx + 2] = 56;
            data[idx + 3] = (alpha * 255.0) as u8;
        }
    }
    let mut img = Image::new(
        Extent3d {
            width: size as u32,
            height: size as u32,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        data,
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::RENDER_WORLD,
    );
    img.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
        address_mode_u: ImageAddressMode::ClampToEdge,
        address_mode_v: ImageAddressMode::ClampToEdge,
        ..default()
    });
    img
}

/// Broad-brush gouache industrial warehouse launch ramp deck: weathered slate-steel & plywood
/// grip surface with sun-faded ochre-gold hazard stripes along the launch lip.
pub fn create_caution_ramp_texture() -> Image {
    let size = 256usize;
    let mut data = vec![0u8; size * size * 4];
    for y in 0..size {
        for x in 0..size {
            let fx = x as f32;
            let fy = y as f32;
            let grain = gouache_wash(fx, fy, 0.032, 0.065, 823);
            let wear = smooth_noise(fx * 0.06, fy * 0.06, 859);

            // Weathered industrial warm charcoal-slate deck
            let mut r = 0.42 + (grain - 0.5) * 0.12;
            let mut g = 0.43 + (grain - 0.5) * 0.11;
            let mut b = 0.45 + (grain - 0.5) * 0.10;

            // Sun-faded ochre-gold / charcoal hazard bands near top and bottom launch lips
            let v = fy / size as f32;
            if v < 0.18 || v > 0.82 {
                let diag = ((x + y) / 22) % 2 == 0;
                if diag && wear < 0.78 {
                    r = 0.90 + (grain - 0.5) * 0.10;
                    g = 0.68 + (grain - 0.5) * 0.09;
                    b = 0.22 + (grain - 0.5) * 0.06;
                } else {
                    r = 0.24 + (grain - 0.5) * 0.06;
                    g = 0.25 + (grain - 0.5) * 0.06;
                    b = 0.28 + (grain - 0.5) * 0.06;
                }
            } else {
                // Subtle deck plank seams & chalk scuff marks in center runway
                if y % 64 < 3 {
                    r *= 0.78;
                    g *= 0.78;
                    b *= 0.82;
                }
                if wear > 0.66 {
                    let s = ((wear - 0.66) * 1.4).clamp(0.0, 0.22);
                    r += s * 0.28;
                    g += s * 0.26;
                    b += s * 0.22;
                }
            }

            let idx = (y * size + x) * 4;
            data[idx] = (r.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 1] = (g.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 2] = (b.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 3] = 255;
        }
    }
    make_repeating_image(size as u32, size as u32, data)
}

/// Warm honey-cedar courtyard timber slat platform painted in broad gouache washes.
pub fn create_wood_pallet_texture() -> Image {
    let size = 256usize;
    let mut data = vec![0u8; size * size * 4];
    for y in 0..size {
        for x in 0..size {
            let slat = y % 42;
            let slat_id = (y / 42) as i32;
            let sv = hash2(slat_id, 11, 907);
            let grain = gouache_wash(x as f32, y as f32, 0.020, 0.095, 919);
            let mut r = 0.72 + (sv - 0.5) * 0.10 + (grain - 0.5) * 0.12;
            let mut g = 0.55 + (sv - 0.5) * 0.08 + (grain - 0.5) * 0.10;
            let mut b = 0.36 + (sv - 0.5) * 0.06 + (grain - 0.5) * 0.07;
            if slat < 4 {
                r *= 0.62;
                g *= 0.60;
                b *= 0.60;
            }
            let idx = (y * size + x) * 4;
            data[idx] = (r.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 1] = (g.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 2] = (b.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 3] = 255;
        }
    }
    make_repeating_image(size as u32, size as u32, data)
}

/// High-definition 256x256 hand-painted gouache drybrush smear texture.
/// - `U` (0.0 -> 1.0): along the motion arc from leading limb edge (`0.0`) to trailing bristle tips (`1.0`).
/// - `V` (0.0 -> 1.0): across the limb from proximal joint (`0.0`, thigh/bicep) to distal extremity (`1.0`, shoe/fist).
/// Stamps 110 individual tapered, splayed hog-bristle gouache strokes with irregular spacing,
/// varying widths/pigment depths, staggered needle-tip reaches, and paper-tooth dry-skipping so
/// the smear reads as authentic matte-to-fibrous drybrush paint with zero straight quad borders.
pub fn create_dry_brush_smear_texture() -> Image {
    let size = 256usize;
    let mut data = vec![0u8; size * size * 4];

    let smoothstep = |e0: f32, e1: f32, x: f32| -> f32 {
        let t = ((x - e0) / (e1 - e0).max(1e-5)).clamp(0.0, 1.0);
        t * t * (3.0 - 2.0 * t)
    };
    let hash1 = |n: i32, seed: u32| -> f32 {
        let mut h = (n.wrapping_mul(374_761_393)) as u32 ^ seed;
        h = (h ^ (h >> 13)).wrapping_mul(1_274_126_177);
        ((h ^ (h >> 16)) & 0xFFFF) as f32 / 65535.0
    };

    #[derive(Clone, Copy)]
    struct Bristle {
        v0: f32,
        reach: f32,
        half_w: f32,
        splay: f32,
        pigment: f32,
        opacity: f32,
        u_start: f32,
    }

    const COUNT: usize = 110;
    let mut bristles = Vec::with_capacity(COUNT);
    for k in 0..COUNT {
        let ki = k as i32;
        let u_lin = (k as f32 + 0.5) / COUNT as f32;
        let jitter = (hash1(ki, 101) - 0.5) * 0.045;
        let v0 = (0.10 + u_lin * 0.84 + jitter).clamp(0.08, 0.95);
        // Crescent reach envelope: short dry hairs near knee/elbow, sweeping arcs across shin & boot
        let crescent = 0.36 + 0.64 * smoothstep(0.08, 0.52, v0);
        let r_rand = hash1(ki, 211);
        let reach = (crescent * (0.28 + 0.68 * r_rand.powf(0.72))).min(0.94);
        // Mix of thicker loaded gouache strokes and fine dry edge hairs
        let w_rand = hash1(ki, 307);
        let half_w = 0.0045 + w_rand.powf(2.1) * 0.0145;
        // Subtle centrifugal splay curve along the arc
        let splay = (v0 - 0.48) * 0.07 + (hash1(ki, 409) - 0.5) * 0.035;
        let pigment = 0.58 + 0.42 * hash1(ki, 503);
        let opacity = 0.52 + 0.44 * hash1(ki, 607);
        let u_start = if hash1(ki, 709) < 0.78 {
            0.0
        } else {
            hash1(ki, 733) * 0.08
        };
        bristles.push(Bristle {
            v0,
            reach,
            half_w,
            splay,
            pigment,
            opacity,
            u_start,
        });
    }

    for y in 0..size {
        let v = y as f32 / (size - 1) as f32;
        for x in 0..size {
            let u = x as f32 / (size - 1) as f32;
            let lead_in = smoothstep(0.0, 0.055, u);
            let tooth = smooth_noise(u * 26.0, v * 48.0, 919);

            let mut a_acc = 0.0_f32;
            let mut s_acc = 0.0_f32;
            let mut w_acc = 0.0_f32;

            for b in &bristles {
                if u < b.u_start || u > b.reach {
                    continue;
                }
                let t = (u - b.u_start) / (b.reach - b.u_start).max(1e-4);
                let vc = b.v0 + b.splay * (t * t);
                let cur_w = b.half_w * (1.0 - 0.78 * t.powf(1.15));
                let dv = (v - vc).abs();
                if dv >= cur_w * 1.35 {
                    continue;
                }
                let cross = 1.0 - smoothstep(cur_w * 0.35, cur_w * 1.30, dv);
                let skip_env = smoothstep(0.32, 0.92, t);
                let dry_break = smoothstep(
                    0.18 + 0.56 * skip_env,
                    0.45 + 0.48 * skip_env,
                    tooth + (1.0 - t) * 0.45,
                );
                let tip = 1.0 - smoothstep(0.68, 1.0, t);
                let sa = cross
                    * b.opacity
                    * tip
                    * (1.0 - skip_env * 0.55 + skip_env * 0.55 * dry_break);
                let contrib = sa * (1.0 - a_acc);
                a_acc += contrib;
                s_acc += b.pigment * (0.85 + 0.15 * cross) * sa;
                w_acc += sa;
            }

            // Light matte gouache binder wash strictly in the first 18% behind the limb so
            // individual bristles remain crisp without creating a solid cutout fin.
            let binder = smoothstep(0.10, 0.34, v)
                * (1.0 - smoothstep(0.84, 0.96, v))
                * (1.0 - smoothstep(0.04, 0.22, u))
                * 0.42;
            let alpha = (lead_in * (1.0 - (1.0 - a_acc) * (1.0 - binder))).clamp(0.0, 1.0);
            let shade_f = if w_acc > 1e-4 {
                (s_acc / w_acc).clamp(0.48, 1.0)
            } else {
                0.78
            };
            let shade = (shade_f * 255.0) as u8;

            let idx = (y * size + x) * 4;
            data[idx] = shade;
            data[idx + 1] = shade;
            data[idx + 2] = shade;
            data[idx + 3] = (alpha * 255.0) as u8;
        }
    }

    let mut img = Image::new(
        Extent3d {
            width: size as u32,
            height: size as u32,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        data,
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::RENDER_WORLD,
    );
    img.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
        address_mode_u: ImageAddressMode::ClampToEdge,
        address_mode_v: ImageAddressMode::ClampToEdge,
        ..default()
    });
    img
}

/// Soft wispy gouache chalk/dust puff texture (low-opacity feathery wisp — zero opaque worms or bubbles!).
pub fn create_dust_flick_texture() -> Image {
    let size = 128usize;
    let mut data = vec![0u8; size * size * 4];
    for y in 0..size {
        let v = y as f32 / (size - 1) as f32;
        for x in 0..size {
            let u = x as f32 / (size - 1) as f32;
            let dx = (u - 0.5) * 2.0;
            let dy = (v - 0.5) * 2.0;
            let r2 = dx * dx + dy * dy;
            let wisp = smooth_noise(u * 7.0, v * 7.0, 677) * 0.65
                + smooth_noise(u * 15.0 + 3.0, v * 15.0 + 5.0, 719) * 0.35;
            let falloff = (1.0 - r2).max(0.0).powf(2.1);
            let alpha = (falloff * (0.35 + 0.65 * wisp) * 0.52).clamp(0.0, 1.0);
            let idx = (y * size + x) * 4;
            data[idx] = 246;
            data[idx + 1] = 232;
            data[idx + 2] = 204;
            data[idx + 3] = (alpha * 255.0) as u8;
        }
    }
    let mut img = Image::new(
        Extent3d {
            width: size as u32,
            height: size as u32,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        data,
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::RENDER_WORLD,
    );
    img.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
        address_mode_u: ImageAddressMode::ClampToEdge,
        address_mode_v: ImageAddressMode::ClampToEdge,
        ..default()
    });
    img
}

/// Warm painterly umber-ochre tree bark texture (vertical flat-brush gouache bark strokes
/// replacing untextured pale cones!).
pub fn create_tree_bark_texture() -> Image {
    let size = 256usize;
    let mut data = vec![0u8; size * size * 4];
    for y in 0..size {
        for x in 0..size {
            let fx = x as f32;
            let fy = y as f32;
            let ridge = gouache_wash(fx, fy, 0.085, 0.014, 383);
            let moss = smooth_noise(fx * 0.03, fy * 0.02, 401);
            let mut r = 0.44 + (ridge - 0.5) * 0.18;
            let mut g = 0.35 + (ridge - 0.5) * 0.15;
            let mut b = 0.29 + (ridge - 0.5) * 0.12;
            if moss > 0.65 {
                let m = ((moss - 0.65) * 2.0).clamp(0.0, 0.35);
                r = r * (1.0 - m) + 0.36 * m;
                g = g * (1.0 - m) + 0.46 * m;
                b = b * (1.0 - m) + 0.32 * m;
            }
            let idx = (y * size + x) * 4;
            data[idx] = (r.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 1] = (g.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 2] = (b.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 3] = 255;
        }
    }
    make_repeating_image(size as u32, size as u32, data)
}

/// Sun-drenched Mediterranean/Oxford gouache sky dome texture: luminous warm-aqua horizon rising
/// into clean sunlit cerulean sky with perspective-projected horizontal painterly cumulus clouds
/// (zero equirectangular vertical stripes!).
pub fn create_painterly_sky_texture() -> Image {
    let w = 512usize;
    let h = 256usize;
    let mut data = vec![0u8; w * h * 4];

    for y in 0..h {
        let v = y as f32 / (h - 1) as f32;
        let elev = (1.0 - v * 2.0).clamp(0.0, 1.0);
        for x in 0..w {
            let u = x as f32 / w as f32;
            let theta = u * std::f32::consts::TAU;

            let t_sky = elev.powf(0.55);
            let mut r = 0.78 * (1.0 - t_sky) + 0.24 * t_sky;
            let mut g = 0.90 * (1.0 - t_sky) + 0.62 * t_sky;
            let mut b = 0.95 * (1.0 - t_sky) + 0.94 * t_sky;

            let sun_az = (theta - 0.65).cos().max(0.0);
            let horizon_band = (1.0 - elev).powf(2.6);
            let sun_glow = sun_az.powf(3.0) * horizon_band * 0.16;
            r += sun_glow * 1.05;
            g += sun_glow * 0.86;
            b += sun_glow * 0.30;

            // Perspective-projected horizontal sky plane coordinates so clouds float horizontally
            // like real cumulus puffs instead of stretching vertically toward the zenith pole!
            let cloud_band =
                ((elev - 0.14) / 0.14).clamp(0.0, 1.0) * ((0.52 - elev) / 0.22).clamp(0.0, 1.0);
            if cloud_band > 0.01 {
                let sky_r = 1.0 / (elev + 0.32);
                let px = theta.cos() * sky_r * 1.15 + 7.0;
                let py = theta.sin() * sky_r * 1.15 + 7.0;
                let n1 = smooth_noise(px, py, 613);
                let n2 = smooth_noise(px * 2.4 + 13.0, py * 2.4 + 9.0, 647);
                let fbm = n1 * 0.64 + n2 * 0.36;
                let cloud = ((fbm - 0.56) * 3.4 * cloud_band).clamp(0.0, 1.0);
                if cloud > 0.01 {
                    let lit = (0.55 + n2 * 0.45).clamp(0.0, 1.0);
                    let cr = 0.88 + lit * 0.11;
                    let cg = 0.91 + lit * 0.08;
                    let cb = 0.96 + lit * 0.03;
                    let alpha = cloud * 0.42;
                    r = r * (1.0 - alpha) + cr * alpha;
                    g = g * (1.0 - alpha) + cg * alpha;
                    b = b * (1.0 - alpha) + cb * alpha;
                }
            }

            let idx = (y * w + x) * 4;
            data[idx] = (r.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 1] = (g.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 2] = (b.clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 3] = 255;
        }
    }

    let mut img = Image::new(
        Extent3d {
            width: w as u32,
            height: h as u32,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        data,
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::RENDER_WORLD,
    );
    img.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
        address_mode_u: ImageAddressMode::Repeat,
        address_mode_v: ImageAddressMode::ClampToEdge,
        ..default()
    });
    img
}

/// Airy, soft-edged Impressionist/gouache botanical leaf-cluster texture: dozens of small
/// painterly leaf dabs with feathery outer foliage tufts so park crowns feel lush and soft
/// rather than hard polygonal cutouts.
pub fn create_painterly_foliage_cluster_texture() -> Image {
    let size = 256usize;
    let mut data = vec![0u8; size * size * 4];

    let mut dabs: Vec<(f32, f32, f32, f32, f32, [f32; 3])> = Vec::new();
    for i in 0..64i32 {
        let fi = i as f32;
        let angle = fi * 2.39996;
        let ring = if i < 16 {
            0.05 + hash2(i, 1, 311) * 0.14
        } else if i < 40 {
            0.16 + hash2(i, 2, 317) * 0.17
        } else {
            0.28 + hash2(i, 4, 337) * 0.16
        };
        let cx = 0.5 + angle.cos() * ring * 0.92;
        let cy = 0.5 + angle.sin() * ring * 0.88;
        let rx = 0.068 + hash2(i, 3, 331) * 0.052;
        let ry = rx * (0.64 + hash2(i, 5, 349) * 0.44);
        let rot = hash2(i, 7, 367) * std::f32::consts::PI;
        let sun = (1.0 - cy) * 0.65 + hash2(i, 6, 353) * 0.35;
        let col = [
            0.34 + sun * 0.42,
            0.58 + sun * 0.28,
            0.36 + (1.0 - sun) * 0.22,
        ];
        dabs.push((cx, cy, rx, ry, rot, col));
    }

    for y in 0..size {
        let v = y as f32 / (size - 1) as f32;
        for x in 0..size {
            let u = x as f32 / (size - 1) as f32;
            let mut best_cov = 0.0_f32;
            let mut best_col = [0.54_f32, 0.74, 0.46];

            let wobble = (smooth_noise(u * 16.0, v * 16.0, 911) - 0.5) * 0.14;
            let airy_gap = smooth_noise(u * 24.0 + 4.0, v * 24.0 + 9.0, 947);

            for &(cx, cy, rx, ry, rot, col) in &dabs {
                let dx = u - cx;
                let dy = v - cy;
                let (sr, cr) = rot.sin_cos();
                let lx = (dx * cr + dy * sr) / rx;
                let ly = (-dx * sr + dy * cr) / ry;
                let d2 = lx * lx + ly * ly;
                let cov = (1.02 - d2 + wobble).clamp(0.0, 1.0);
                if cov > best_cov {
                    best_cov = cov;
                    best_col = col;
                }
            }

            let dist_c = ((u - 0.5).powi(2) + (v - 0.5).powi(2)).sqrt();
            let rim_perforation = if dist_c > 0.26 { airy_gap * 0.32 } else { 0.0 };
            let alpha = ((best_cov - 0.24 - rim_perforation) * 2.5).clamp(0.0, 1.0);

            let idx = (y * size + x) * 4;
            data[idx] = (best_col[0].clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 1] = (best_col[1].clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 2] = (best_col[2].clamp(0.0, 1.0) * 255.0) as u8;
            data[idx + 3] = (alpha * 255.0) as u8;
        }
    }

    let mut img = Image::new(
        Extent3d {
            width: size as u32,
            height: size as u32,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        data,
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::RENDER_WORLD,
    );
    img.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
        address_mode_u: ImageAddressMode::ClampToEdge,
        address_mode_v: ImageAddressMode::ClampToEdge,
        ..default()
    });
    img
}



