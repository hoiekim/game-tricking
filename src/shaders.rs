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
    pub rim_color: Vec4,
    pub shadow_tint: Vec4,
    /// x: bands, y: rim_power, z: brush_strength, w: ink_strength
    pub params: Vec4,
}

#[derive(Asset, AsBindGroup, Reflect, Debug, Clone)]
pub struct PainterlyToonExtension {
    #[uniform(100)]
    pub uniform: PainterlyToonUniform,
}

impl Default for PainterlyToonExtension {
    fn default() -> Self {
        Self {
            uniform: PainterlyToonUniform {
                rim_color: Vec4::new(1.0, 0.88, 0.64, 0.35),
                shadow_tint: Vec4::new(0.11, 0.19, 0.27, 1.0),
                params: Vec4::new(3.5, 3.0, 0.18, 0.45),
            },
        }
    }
}

impl MaterialExtension for PainterlyToonExtension {
    fn fragment_shader() -> ShaderRef {
        "shaders/painterly_toon.wgsl".into()
    }
}

/// Build an illustrated sunlit painterly cel-shaded material.
pub fn painterly_mat(
    base_color: Color,
    perceptual_roughness: f32,
    metallic: f32,
    emissive: LinearRgba,
    rim_color: Vec4,
    ink_strength: f32,
    texture: Option<Handle<Image>>,
) -> PainterlyMaterial {
    ExtendedMaterial {
        base: StandardMaterial {
            base_color,
            base_color_texture: texture,
            perceptual_roughness,
            metallic,
            emissive,
            ..default()
        },
        extension: PainterlyToonExtension {
            uniform: PainterlyToonUniform {
                rim_color,
                shadow_tint: Vec4::new(0.10, 0.17, 0.25, 1.0),
                params: Vec4::new(3.5, 3.0, 0.16, ink_strength),
            },
        },
    }
}

/// Build an AAA stylized satin PBR character material that preserves all glTF PBR maps
/// (BaseColor, Tangent-Space Normal Map, Metallic/Roughness, Occlusion) while adding a clean
/// sunlit rim light and gentle cool-sky shadow bounce — zero cheek banding or blotchy grain!
pub fn character_stylized_pbr_mat(mut std_mat: StandardMaterial) -> PainterlyMaterial {
    std_mat.base_color = Color::WHITE;
    std_mat.cull_mode = None;
    ExtendedMaterial {
        base: std_mat,
        extension: PainterlyToonExtension {
            uniform: PainterlyToonUniform {
                rim_color: Vec4::new(1.0, 0.94, 0.80, 0.30),
                shadow_tint: Vec4::new(0.24, 0.32, 0.42, 1.0),
                // x = 0.0 activates AAA Stylized Satin PBR Character Mode in painterly_toon.wgsl
                params: Vec4::new(0.0, 3.2, 0.0, 0.0),
            },
        },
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

/// Weathered sunlit concrete warehouse floor with subtle painted tricking-court accents,
/// oil/scuff wear, hairline cracks, and organic moss seams (Board 2 Image 4).
pub fn create_warehouse_floor_texture() -> Image {
    let size = 512usize;
    let mut data = vec![0u8; size * size * 4];

    for y in 0..size {
        for x in 0..size {
            let fx = x as f32;
            let fy = y as f32;

            let n1 = smooth_noise(fx * 0.018, fy * 0.018, 11);
            let n2 = smooth_noise(fx * 0.075, fy * 0.075, 29);
            let n3 = smooth_noise(fx * 0.24, fy * 0.24, 73);
            let grime = smooth_noise(fx * 0.012 + 4.0, fy * 0.012 + 9.0, 137);
            let base = 0.42 + (n1 * 0.50 + n2 * 0.32 + n3 * 0.18 - 0.5) * 0.24 - (grime - 0.5).max(0.0) * 0.14;

            let mut r = base * 0.96;
            let mut g = base * 0.97;
            let mut b = base * 1.02;

            // Concrete expansion joints (larger 128px architectural slabs, softer worn edges)
            let tile = 128;
            let bx = x % tile;
            let by = y % tile;
            if bx < 2 || by < 2 {
                r *= 0.52;
                g *= 0.54;
                b *= 0.58;
            } else if ((x % 256) >= 4 && (x % 256) <= 8) || ((y % 256) >= 4 && (y % 256) <= 8) {
                // Faded painted ochre-terracotta industrial bay lane stripe (chipped by wear)
                if n2 > 0.34 {
                    let paint = ((n2 - 0.30) * 2.2).clamp(0.0, 0.72);
                    r = r * (1.0 - paint) + 0.74 * paint;
                    g = g * (1.0 - paint) + 0.34 * paint;
                    b = b * (1.0 - paint) + 0.18 * paint;
                }
            }

            // Hairline diagonal concrete weathering cracks
            let crack_val = (smooth_noise(fx * 0.055, fy * 0.055, 619) - 0.5).abs();
            if crack_val < 0.012 && n1 > 0.42 {
                r *= 0.62;
                g *= 0.63;
                b *= 0.66;
            }

            // Organic moss/dust pockets tucked along expansion joints
            let moss_n = smooth_noise(fx * 0.05, fy * 0.05, 401);
            let near_crack = bx < 9 || by < 9 || bx > tile - 8 || by > tile - 8;
            if near_crack && moss_n > 0.62 {
                let m = ((moss_n - 0.60) * 2.4).clamp(0.0, 0.68);
                r = r * (1.0 - m) + 0.22 * m;
                g = g * (1.0 - m) + 0.38 * m;
                b = b * (1.0 - m) + 0.15 * m;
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

/// Weathered concrete & exposed red-brick architectural wall (for upper piers & columns, no stretched graffiti).
pub fn create_weathered_brick_wall_texture(seed: u32) -> Image {
    let size = 512usize;
    let mut data = vec![0u8; size * size * 4];

    for y in 0..size {
        for x in 0..size {
            let fx = x as f32;
            let fy = y as f32;
            let n1 = smooth_noise(fx * 0.03, fy * 0.03, seed);
            let n2 = smooth_noise(fx * 0.12, fy * 0.12, seed + 17);
            let streak = smooth_noise(fx * 0.16, fy * 0.02, seed + 53);

            // Weathered industrial gray-taupe plaster with water streaks
            let mut r = 0.48 + (n1 - 0.5) * 0.18 - streak * 0.14;
            let mut g = 0.47 + (n1 - 0.5) * 0.16 - streak * 0.13;
            let mut b = 0.45 + (n1 - 0.5) * 0.14 - streak * 0.11;

            // Exposed red-brown industrial brick patches
            if n1 < 0.42 {
                let row = y / 16;
                let bx = (x + (row % 2) * 16) % 32;
                let by = y % 16;
                if bx < 2 || by < 2 {
                    r = 0.28;
                    g = 0.26;
                    b = 0.25;
                } else {
                    r = 0.50 + (n2 - 0.5) * 0.14;
                    g = 0.24 + (n2 - 0.5) * 0.08;
                    b = 0.18 + (n2 - 0.5) * 0.06;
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

fn draw_thick_segment(
    data: &mut [u8],
    size: usize,
    x0: f32,
    y0: f32,
    x1: f32,
    y1: f32,
    radius: f32,
    rgb: [f32; 3],
    outline: bool,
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
            let idx = (y * size + x) * 4;
            if dist <= radius {
                let hi = if dist < radius * 0.35 && py < 0.0 { 1.12 } else { 1.0 };
                data[idx] = ((rgb[0] * hi).clamp(0.0, 1.0) * 255.0) as u8;
                data[idx + 1] = ((rgb[1] * hi).clamp(0.0, 1.0) * 255.0) as u8;
                data[idx + 2] = ((rgb[2] * hi).clamp(0.0, 1.0) * 255.0) as u8;
            } else if outline && dist <= radius + 4.0 {
                data[idx] = 18;
                data[idx + 1] = 18;
                data[idx + 2] = 22;
            }
        }
    }
}

/// Sharp angular wildstyle street-art graffiti mural painted over weathered brick & concrete
/// (Board 2 Image 4 & Board 1 Image 7 — bold block lettering, diagonal slashes, arrows, drips).
pub fn create_graffiti_wall_texture(seed: u32) -> Image {
    let size = 512usize;
    let mut img = create_weathered_brick_wall_texture(seed);
    let data = &mut img.data;

    let palette: [[f32; 3]; 5] = [
        [0.10, 0.72, 0.76], // Street turquoise
        [0.94, 0.70, 0.14], // Mustard gold
        [0.86, 0.22, 0.16], // Vermilion red
        [0.94, 0.46, 0.16], // Coral orange
        [0.92, 0.90, 0.84], // Cream white
    ];

    // Bold background spray-paint color blocks (like Board 1 Image 7's yellow/red painted brick!)
    for i in 0..4i32 {
        let bx0 = (30.0 + hash2(i, 1, seed + 41) * 280.0) as usize;
        let by0 = (160.0 + hash2(i, 2, seed + 42) * 180.0) as usize;
        let bw = (110.0 + hash2(i, 3, seed + 43) * 140.0) as usize;
        let bh = (110.0 + hash2(i, 4, seed + 44) * 140.0) as usize;
        let col = palette[(i as usize + seed as usize) % palette.len()];
        for y in by0..(by0 + bh).min(size) {
            for x in bx0..(bx0 + bw).min(size) {
                let n = smooth_noise(x as f32 * 0.08, y as f32 * 0.08, seed + 99);
                if n > 0.26 {
                    let idx = (y * size + x) * 4;
                    let blend = 0.72;
                    data[idx] = (data[idx] as f32 * (1.0 - blend) + col[0] * 255.0 * blend) as u8;
                    data[idx + 1] =
                        (data[idx + 1] as f32 * (1.0 - blend) + col[1] * 255.0 * blend) as u8;
                    data[idx + 2] =
                        (data[idx + 2] as f32 * (1.0 - blend) + col[2] * 255.0 * blend) as u8;
                }
            }
        }
    }

    // Angular wildstyle graffiti lettering strokes ("Z", "A", "K", "R", "N", diagonal arrows)
    // First pass: dark black drop-shadow/outline, second pass: vibrant fill strokes
    let letter_strokes: [([f32; 4], usize); 18] = [
        // Letter 1 (bold Z-slash)
        ([45.0, 230.0, 125.0, 222.0], 0),
        ([125.0, 222.0, 52.0, 340.0], 0),
        ([52.0, 340.0, 138.0, 332.0], 0),
        // Letter 2 (angular A)
        ([142.0, 355.0, 182.0, 205.0], 1),
        ([182.0, 205.0, 224.0, 355.0], 1),
        ([155.0, 295.0, 212.0, 288.0], 1),
        // Letter 3 (sharp K / arrow)
        ([245.0, 210.0, 240.0, 365.0], 2),
        ([245.0, 288.0, 315.0, 215.0], 2),
        ([245.0, 288.0, 322.0, 362.0], 2),
        // Letter 4 (block R / tag)
        ([340.0, 215.0, 340.0, 360.0], 4),
        ([340.0, 215.0, 412.0, 232.0], 4),
        ([412.0, 232.0, 342.0, 290.0], 4),
        ([352.0, 286.0, 422.0, 360.0], 4),
        // Dynamic wildstyle arrow & underline swooshes
        ([35.0, 385.0, 455.0, 365.0], 3),
        ([455.0, 365.0, 422.0, 338.0], 3),
        ([455.0, 365.0, 428.0, 396.0], 3),
        ([90.0, 192.0, 390.0, 182.0], 0),
        ([390.0, 182.0, 445.0, 212.0], 1),
    ];

    // Black ink outline pass
    for ([x0, y0, x1, y1], _) in &letter_strokes {
        draw_thick_segment(
            data,
            size,
            *x0 + 5.0,
            *y0 + 6.0,
            *x1 + 5.0,
            *y1 + 6.0,
            19.0,
            [0.07, 0.07, 0.09],
            false,
        );
    }
    // Vibrant fill pass with crisp ink border
    for ([x0, y0, x1, y1], ci) in &letter_strokes {
        let col = palette[(ci + seed as usize) % palette.len()];
        draw_thick_segment(data, size, *x0, *y0, *x1, *y1, 14.0, col, true);
    }

    // Crisp white inner highlight slashes on letters
    for ([x0, y0, x1, y1], _) in letter_strokes.iter().step_by(2) {
        draw_thick_segment(
            data,
            size,
            *x0 - 3.0,
            *y0 - 3.0,
            *x1 - 3.0,
            *y1 - 3.0,
            3.0,
            [0.96, 0.95, 0.90],
            false,
        );
    }

    // Spray-paint drips
    for i in 0..38i32 {
        let sx = (hash2(i, 9, seed + 707) * (size - 4) as f32) as usize;
        let sy = (210.0 + hash2(i, 10, seed + 808) * 210.0) as usize;
        let len = (14.0 + hash2(i, 11, seed + 909) * 52.0) as usize;
        let col = palette[(i as usize) % palette.len()];
        for dy in 0..len {
            let y = (sy + dy).min(size - 1);
            for dx in 0..2 {
                let x = (sx + dx).min(size - 1);
                let idx = (y * size + x) * 4;
                data[idx] = (col[0] * 240.0) as u8;
                data[idx + 1] = (col[1] * 240.0) as u8;
                data[idx + 2] = (col[2] * 240.0) as u8;
            }
        }
    }

    img
}

/// Corrugated rusted shipping container texture with white spray tags (Board 2 Image 3).
pub fn create_corrugated_container_texture(base_rgb: [f32; 3]) -> Image {
    let size = 256usize;
    let mut data = vec![0u8; size * size * 4];

    for y in 0..size {
        for x in 0..size {
            let rib = ((x as f32 * std::f32::consts::TAU / 16.0).sin() * 0.5 + 0.5) * 0.24 - 0.12;
            let rust_n = smooth_noise(x as f32 * 0.06, y as f32 * 0.04, 881);
            let streak = smooth_noise(x as f32 * 0.14, y as f32 * 0.02, 919);

            let mut r = base_rgb[0] + rib;
            let mut g = base_rgb[1] + rib * 0.8;
            let mut b = base_rgb[2] + rib * 0.7;

            if rust_n > 0.56 || streak > 0.70 {
                let m = 0.48;
                r = r * (1.0 - m) + 0.34 * m;
                g = g * (1.0 - m) + 0.16 * m;
                b = b * (1.0 - m) + 0.11 * m;
            }

            if y > 108 && y < 138 && x > 36 && x < 214 && (x % 24 < 14) && rust_n < 0.65 {
                r = 0.88;
                g = 0.86;
                b = 0.80;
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

/// Soft alpha-feathered diagonal sunbeam gradient (dissolves smoothly to 0 at all edges — no hard boxes!).
pub fn create_soft_sunbeam_texture() -> Image {
    let size = 256usize;
    let mut data = vec![0u8; size * size * 4];
    for y in 0..size {
        let v = y as f32 / (size - 1) as f32; // 0 = top skylight, 1 = floor fade
        let v_fade = (v / 0.14).clamp(0.0, 1.0) * ((1.0 - v) / 0.55).clamp(0.0, 1.0);
        for x in 0..size {
            let u = x as f32 / (size - 1) as f32;
            let dx = (u - 0.5).abs() * 2.0; // 0 at center, 1 at edge
            let h_fade = (1.0 - dx * dx).max(0.0).powf(2.2);
            let streak = 0.72 + 0.28 * (u * 14.0).sin().abs();
            let alpha = (v_fade * h_fade * streak * 0.16).clamp(0.0, 1.0);
            let idx = (y * size + x) * 4;
            data[idx] = 255;
            data[idx + 1] = 242;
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

/// Soft radial contact shadow disc for crisp spatial depth grounding beneath the character's feet.
pub fn create_contact_shadow_texture() -> Image {
    let size = 128usize;
    let mut data = vec![0u8; size * size * 4];
    for y in 0..size {
        for x in 0..size {
            let u = (x as f32 / (size - 1) as f32) * 2.0 - 1.0;
            let v = (y as f32 / (size - 1) as f32) * 2.0 - 1.0;
            let r2 = (u * u + v * v).min(1.0);
            let alpha = (1.0 - r2).powf(2.1) * 0.62;
            let idx = (y * size + x) * 4;
            data[idx] = 14;
            data[idx + 1] = 18;
            data[idx + 2] = 26;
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

/// Weathered skate/parkour kicker ramp plywood deck with ochre/black caution chevrons & grip scuffs.
pub fn create_caution_ramp_texture() -> Image {
    let size = 256usize;
    let mut data = vec![0u8; size * size * 4];
    for y in 0..size {
        for x in 0..size {
            let fx = x as f32;
            let fy = y as f32;
            let u = fx / size as f32;
            let v = fy / size as f32;
            let grain = smooth_noise(fx * 0.04, fy * 0.25, 811);
            let wear = smooth_noise(fx * 0.08, fy * 0.08, 823);

            // Warm weathered birch/plywood base
            let mut r = 0.56 + (grain - 0.5) * 0.16;
            let mut g = 0.43 + (grain - 0.5) * 0.13;
            let mut b = 0.29 + (grain - 0.5) * 0.09;

            // Painted safety hazard stripe band along the top takeoff lip (v < 0.18) and side borders
            if v < 0.18 || u < 0.08 || u > 0.92 {
                let diag = ((x + y) / 18) % 2 == 0;
                if diag {
                    r = 0.92 * (0.85 + 0.15 * wear);
                    g = 0.66 * (0.85 + 0.15 * wear);
                    b = 0.16 * (0.85 + 0.15 * wear);
                } else {
                    r = 0.14;
                    g = 0.15;
                    b = 0.18;
                }
            } else {
                // Center chalk/rubber sneaker scuff tracks pointing up the ramp
                let center_dist = (u - 0.5).abs();
                if center_dist < 0.22 && wear > 0.42 {
                    r *= 0.84;
                    g *= 0.84;
                    b *= 0.86;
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

/// Weathered industrial wood pallet slat texture for environmental storytelling props.
pub fn create_wood_pallet_texture() -> Image {
    let size = 256usize;
    let mut data = vec![0u8; size * size * 4];
    for y in 0..size {
        for x in 0..size {
            let slat = y % 42;
            let grain = smooth_noise(x as f32 * 0.03, y as f32 * 0.35, 907);
            let mut r = 0.46 + (grain - 0.5) * 0.18;
            let mut g = 0.35 + (grain - 0.5) * 0.14;
            let mut b = 0.23 + (grain - 0.5) * 0.10;
            if slat < 5 {
                r *= 0.32;
                g *= 0.32;
                b *= 0.34;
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

