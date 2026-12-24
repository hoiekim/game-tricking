//! A small canvas: lines, discs, text and pictures, all with smooth edges.

use std::cell::RefCell;
use std::collections::HashMap;
use std::path::Path;

use swash::scale::{Render, ScaleContext, Source};
use swash::zeno::Format;
use swash::FontRef;

pub type Color = [u8; 3];

const REGULAR: &[u8] = include_bytes!("font/DejaVuSans-subset.ttf");
const BOLD: &[u8] = include_bytes!("font/DejaVuSans-Bold-subset.ttf");

/// Left, top, right and bottom edge; nothing is drawn outside.
#[derive(Clone, Copy)]
pub struct Area {
    pub x0: f32,
    pub y0: f32,
    pub x1: f32,
    pub y1: f32,
}

pub struct Canvas {
    pub w: usize,
    pub h: usize,
    pub rgb: Vec<u8>,
    pub clip: Area,
}

struct Glyph {
    left: i32,
    top: i32,
    w: usize,
    alpha: Vec<u8>,
    advance: f32,
}

thread_local! {
    static GLYPHS: RefCell<HashMap<(char, bool, u32), Glyph>> = RefCell::new(HashMap::new());
}

/// Looks the glyph up, drawing it the first time.
fn with_glyph<T>(c: char, bold: bool, size: f32, f: impl FnOnce(&Glyph) -> T) -> T {
    GLYPHS.with(|g| {
        let mut g = g.borrow_mut();
        let glyph = g.entry((c, bold, (size * 4.0) as u32)).or_insert_with(|| {
            let font = FontRef::from_index(if bold { BOLD } else { REGULAR }, 0).expect("the guard's font");
            let id = font.charmap().map(c);
            let advance = font.glyph_metrics(&[]).scale(size).advance_width(id);
            let mut context = ScaleContext::new();
            let mut scaler = context.builder(font).size(size).build();
            let image = Render::new(&[Source::Outline]).format(Format::Alpha).render(&mut scaler, id);
            match image {
                Some(i) => Glyph {
                    left: i.placement.left,
                    top: i.placement.top,
                    w: i.placement.width as usize,
                    alpha: i.data,
                    advance,
                },
                None => Glyph { left: 0, top: 0, w: 0, alpha: Vec::new(), advance },
            }
        });
        f(glyph)
    })
}

pub fn text_width(text: &str, size: f32, bold: bool) -> f32 {
    text.chars().map(|c| with_glyph(c, bold, size, |g| g.advance)).sum()
}

/// The text cut to `width`, with dots where something is missing.
pub fn fit(text: &str, size: f32, bold: bool, width: f32) -> String {
    if text_width(text, size, bold) <= width {
        return text.into();
    }
    let mut out = String::new();
    let mut x = text_width("...", size, bold);
    for c in text.chars() {
        x += with_glyph(c, bold, size, |g| g.advance);
        if x > width {
            break;
        }
        out.push(c);
    }
    format!("{}...", out.trim_end())
}

impl Canvas {
    pub fn new(w: usize, h: usize, back: Color) -> Self {
        let rgb = back.iter().copied().cycle().take(3 * w * h).collect();
        Self { w, h, rgb, clip: Area { x0: 0.0, y0: 0.0, x1: w as f32, y1: h as f32 } }
    }

    pub fn whole(&self) -> Area {
        Area { x0: 0.0, y0: 0.0, x1: self.w as f32, y1: self.h as f32 }
    }

    fn mix(&mut self, x: i32, y: i32, c: Color, a: f32) {
        if a <= 0.0 || x < 0 || y < 0 || x >= self.w as i32 || y >= self.h as i32 {
            return;
        }
        let (fx, fy) = (x as f32, y as f32);
        if fx < self.clip.x0 || fx >= self.clip.x1 || fy < self.clip.y0 || fy >= self.clip.y1 {
            return;
        }
        let i = 3 * (y as usize * self.w + x as usize);
        for k in 0..3 {
            let old = self.rgb[i + k] as f32;
            self.rgb[i + k] = (old + (c[k] as f32 - old) * a.min(1.0)).round() as u8;
        }
    }

    /// Pixels whose distance to a shape, given by `far`, is less than half of `width`.
    fn stroke(&mut self, lo: [f32; 2], hi: [f32; 2], width: f32, c: Color, far: impl Fn(f32, f32) -> f32) {
        let r = 0.5 * width + 1.0;
        let x0 = (lo[0] - r).max(self.clip.x0).floor() as i32;
        let x1 = (hi[0] + r).min(self.clip.x1).ceil() as i32;
        let y0 = (lo[1] - r).max(self.clip.y0).floor() as i32;
        let y1 = (hi[1] + r).min(self.clip.y1).ceil() as i32;
        for y in y0..y1 {
            for x in x0..x1 {
                let d = far(x as f32 + 0.5, y as f32 + 0.5);
                self.mix(x, y, c, 0.5 * width + 0.5 - d);
            }
        }
    }

    /// A line with round ends.
    pub fn line(&mut self, a: [f32; 2], b: [f32; 2], width: f32, c: Color) {
        // Only the part near the visible area, so that long lines stay cheap.
        let Some((a, b)) = self.near(a, b, width) else { return };
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let len2 = (dx * dx + dy * dy).max(1e-6);
        let lo = [a[0].min(b[0]), a[1].min(b[1])];
        let hi = [a[0].max(b[0]), a[1].max(b[1])];
        self.stroke(lo, hi, width, c, |x, y| {
            let u = (((x - a[0]) * dx + (y - a[1]) * dy) / len2).clamp(0.0, 1.0);
            (x - a[0] - u * dx).hypot(y - a[1] - u * dy)
        });
    }

    fn near(&self, a: [f32; 2], b: [f32; 2], width: f32) -> Option<([f32; 2], [f32; 2])> {
        let lo = [self.clip.x0 - width, self.clip.y0 - width];
        let hi = [self.clip.x1 + width, self.clip.y1 + width];
        let (mut t0, mut t1) = (0.0f32, 1.0f32);
        for k in 0..2 {
            let d = b[k] - a[k];
            if d.abs() < 1e-6 {
                if a[k] < lo[k] || a[k] > hi[k] {
                    return None;
                }
                continue;
            }
            let (u, v) = ((lo[k] - a[k]) / d, (hi[k] - a[k]) / d);
            t0 = t0.max(u.min(v));
            t1 = t1.min(u.max(v));
        }
        let at = |t: f32| [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
        (t0 < t1).then(|| (at(t0), at(t1)))
    }

    pub fn ring(&mut self, at: [f32; 2], r: f32, width: f32, c: Color) {
        self.stroke([at[0] - r, at[1] - r], [at[0] + r, at[1] + r], width, c, |x, y| {
            ((x - at[0]).hypot(y - at[1]) - r).abs()
        });
    }

    pub fn disc(&mut self, at: [f32; 2], r: f32, c: Color) {
        self.stroke(at, at, 2.0 * r, c, |x, y| (x - at[0]).hypot(y - at[1]));
    }

    pub fn fill(&mut self, a: Area, c: Color) {
        for y in a.y0.max(0.0) as i32..a.y1 as i32 {
            for x in a.x0.max(0.0) as i32..a.x1 as i32 {
                self.mix(x, y, c, 1.0);
            }
        }
    }

    /// Text with its baseline at `y`; returns where it ends.
    pub fn text(&mut self, x: f32, y: f32, text: &str, size: f32, bold: bool, c: Color) -> f32 {
        let mut pen = x;
        for ch in text.chars() {
            pen += with_glyph(ch, bold, size, |g| {
                let (gx, gy) = (pen.round() as i32 + g.left, y.round() as i32 - g.top);
                for (i, &a) in g.alpha.iter().enumerate() {
                    if a > 0 {
                        self.mix(gx + (i % g.w) as i32, gy + (i / g.w) as i32, c, a as f32 / 255.0);
                    }
                }
                g.advance
            });
        }
        pen
    }

    /// Copies a picture, made `1 / shrink` as large.
    pub fn picture(&mut self, x0: usize, y0: usize, rgb: &[u8], w: usize, shrink: usize) {
        let h = rgb.len() / 3 / w;
        for y in 0..(h / shrink).min(self.h.saturating_sub(y0)) {
            for x in 0..(w / shrink).min(self.w.saturating_sub(x0)) {
                let to = 3 * ((y0 + y) * self.w + x0 + x);
                for k in 0..3 {
                    let mut sum = 0u32;
                    for v in 0..shrink {
                        for u in 0..shrink {
                            sum += rgb[3 * ((y * shrink + v) * w + x * shrink + u) + k] as u32;
                        }
                    }
                    self.rgb[to + k] = (sum / (shrink * shrink) as u32) as u8;
                }
            }
        }
    }

    pub fn save_png(&self, path: &Path) -> Result<(), String> {
        let file = std::fs::File::create(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let mut encoder = png::Encoder::new(std::io::BufWriter::new(file), self.w as u32, self.h as u32);
        encoder.set_color(png::ColorType::Rgb);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header().map_err(|e| e.to_string())?;
        writer.write_image_data(&self.rgb).map_err(|e| e.to_string())
    }
}
