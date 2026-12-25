use std::f64::consts::PI;

use tiny_skia::{
    Color, FillRule, LineCap, LineJoin, Mask, Paint, Path, PathBuilder, Pixmap, Stroke, Transform,
};

use crate::core::coats::Rgb;

#[derive(Clone)]
struct SavedState {
    transform: Transform,
    alpha: f32,
    mask: Option<Mask>,
}

/// Canvas2D-compatible immediate vector painter backed by `tiny-skia`.
pub struct Canvas2D {
    pub pixmap: Pixmap,
    pub transform: Transform,
    pub alpha: f32,
    pub mask: Option<Mask>,
    stack: Vec<SavedState>,
}

impl Canvas2D {
    pub fn new(width: u32, height: u32) -> Self {
        let w = width.max(1);
        let h = height.max(1);
        Self {
            pixmap: Pixmap::new(w, h).expect("pixmap allocation"),
            transform: Transform::identity(),
            alpha: 1.0,
            mask: None,
            stack: Vec::with_capacity(8),
        }
    }

    pub fn ensure_size(&mut self, width: u32, height: u32) {
        let w = width.max(1);
        let h = height.max(1);
        if self.pixmap.width() != w || self.pixmap.height() != h {
            self.pixmap = Pixmap::new(w, h).expect("pixmap resize");
        }
    }

    pub fn clear(&mut self) {
        self.pixmap.fill(Color::TRANSPARENT);
        self.transform = Transform::identity();
        self.alpha = 1.0;
        self.mask = None;
        self.stack.clear();
    }

    pub fn save(&mut self) {
        self.stack.push(SavedState {
            transform: self.transform,
            alpha: self.alpha,
            mask: self.mask.clone(),
        });
    }

    pub fn restore(&mut self) {
        if let Some(st) = self.stack.pop() {
            self.transform = st.transform;
            self.alpha = st.alpha;
            self.mask = st.mask;
        }
    }

    pub fn translate(&mut self, tx: f64, ty: f64) {
        self.transform = self.transform.pre_translate(tx as f32, ty as f32);
    }

    pub fn scale(&mut self, sx: f64, sy: f64) {
        self.transform = self.transform.pre_scale(sx as f32, sy as f32);
    }

    pub fn rotate(&mut self, rad: f64) {
        let deg = (rad * 180.0 / PI) as f32;
        self.transform = self.transform.pre_rotate(deg);
    }

    pub fn concat_matrix(&mut self, sx: f64, ky: f64, kx: f64, sy: f64, tx: f64, ty: f64) {
        let m = Transform::from_row(sx as f32, ky as f32, kx as f32, sy as f32, tx as f32, ty as f32);
        self.transform = self.transform.pre_concat(m);
    }

    pub fn current_scale(&self) -> f64 {
        (self.transform.sx as f64).hypot(self.transform.ky as f64).max(1e-3)
    }

    pub fn set_clip_path(&mut self, path: &Path) {
        let mut mask = match self.mask.take() {
            Some(m) => m,
            None => Mask::new(self.pixmap.width(), self.pixmap.height()).expect("mask alloc"),
        };
        mask.clear();
        mask.fill_path(path, FillRule::Winding, true, self.transform);
        self.mask = Some(mask);
    }

    pub fn fill_rgb(&mut self, path: &Path, rgb: Rgb, extra_alpha: f32) {
        let a = (self.alpha * extra_alpha).clamp(0.0, 1.0);
        if a <= 0.001 {
            return;
        }
        let mut paint = Paint::default();
        paint.anti_alias = true;
        paint.set_color_rgba8(rgb.0, rgb.1, rgb.2, (a * 255.0).round() as u8);
        self.pixmap.fill_path(
            path,
            &paint,
            FillRule::Winding,
            self.transform,
            self.mask.as_ref(),
        );
    }

    pub fn stroke_rgb(&mut self, path: &Path, rgb: Rgb, extra_alpha: f32, width: f64) {
        let a = (self.alpha * extra_alpha).clamp(0.0, 1.0);
        if a <= 0.001 || width <= 0.0 {
            return;
        }
        let mut paint = Paint::default();
        paint.anti_alias = true;
        paint.set_color_rgba8(rgb.0, rgb.1, rgb.2, (a * 255.0).round() as u8);
        let stroke = Stroke {
            width: width as f32,
            line_cap: LineCap::Round,
            line_join: LineJoin::Round,
            ..Default::default()
        };
        self.pixmap
            .stroke_path(path, &paint, &stroke, self.transform, self.mask.as_ref());
    }

    /// Convert premultiplied RGBA pixmap into straight RGBA8 `image::RgbaImage`
    /// (for PNG export and tests).
    pub fn to_straight_rgba_image(&self) -> image::RgbaImage {
        let w = self.pixmap.width();
        let h = self.pixmap.height();
        let src = self.pixmap.data();
        let mut dst = vec![0u8; src.len()];
        for (s, d) in src.chunks_exact(4).zip(dst.chunks_exact_mut(4)) {
            let a = s[3];
            if a == 0 {
                continue;
            }
            if a == 255 {
                d.copy_from_slice(s);
            } else {
                let a32 = a as u32;
                d[0] = ((s[0] as u32 * 255 + a32 / 2) / a32).min(255) as u8;
                d[1] = ((s[1] as u32 * 255 + a32 / 2) / a32).min(255) as u8;
                d[2] = ((s[2] as u32 * 255 + a32 / 2) / a32).min(255) as u8;
                d[3] = a;
            }
        }
        image::RgbaImage::from_raw(w, h, dst).expect("rgba image dims match")
    }

    /// Convert premultiplied RGBA pixmap into straight BGRA8 `image::RgbaImage`
    /// matching GPUI's `RenderImage` (`swap_rgba_pa_to_bgra`) convention, using
    /// a fixed-point reciprocal LUT to eliminate per-pixel division.
    pub fn to_gpui_bgra_image(&self) -> image::RgbaImage {
        let w = self.pixmap.width();
        let h = self.pixmap.height();
        let src = self.pixmap.data();
        let mut dst = vec![0u8; src.len()];
        convert_premul_rgba_to_bgra(src, &mut dst);
        image::RgbaImage::from_raw(w, h, dst).expect("bgra image dims match")
    }

    /// Tightly crops the non-transparent region of the pixmap (padded by 2px) and converts
    /// only that sub-rectangle to straight BGRA8 for GPU upload. This reduces CPU conversion
    /// and GPU DirectX texture atlas bandwidth by ~5-10x per frame.
    ///
    /// Returns `Some((offset_x, offset_y, cropped_image))` or `None` if completely transparent.
    pub fn to_gpui_bgra_cropped(&self) -> Option<(u32, u32, image::RgbaImage)> {
        let w = self.pixmap.width() as usize;
        let h = self.pixmap.height() as usize;
        let src = self.pixmap.data();

        let mut min_x = w;
        let mut min_y = h;
        let mut max_x = 0usize;
        let mut max_y = 0usize;

        for y in 0..h {
            let row = &src[y * w * 4..(y + 1) * w * 4];
            let mut row_first = w;
            let mut row_last = 0usize;
            for (x, px) in row.chunks_exact(4).enumerate() {
                if px[3] != 0 {
                    if row_first == w {
                        row_first = x;
                    }
                    row_last = x;
                }
            }
            if row_first < w {
                min_x = min_x.min(row_first);
                max_x = max_x.max(row_last);
                if min_y == h {
                    min_y = y;
                }
                max_y = y;
            }
        }

        if min_y == h {
            return None;
        }

        let x0 = min_x.saturating_sub(2);
        let y0 = min_y.saturating_sub(2);
        let x1 = (max_x + 3).min(w);
        let y1 = (max_y + 3).min(h);
        let cw = x1 - x0;
        let ch = y1 - y0;

        let mut dst = vec![0u8; cw * ch * 4];
        for row_i in 0..ch {
            let sy = (y0 + row_i) * w * 4;
            let s_slice = &src[sy + x0 * 4..sy + x1 * 4];
            let d_slice = &mut dst[row_i * cw * 4..(row_i + 1) * cw * 4];
            convert_premul_rgba_to_bgra(s_slice, d_slice);
        }

        let img = image::RgbaImage::from_raw(cw as u32, ch as u32, dst)
            .expect("cropped bgra dims match");
        Some((x0 as u32, y0 as u32, img))
    }

    pub fn visible_pixel_count(&self) -> usize {
        self.pixmap
            .data()
            .chunks_exact(4)
            .filter(|px| px[3] > 0)
            .count()
    }
}

const INV_ALPHA_LUT: [u32; 256] = {
    let mut lut = [0u32; 256];
    let mut a = 1u32;
    while a < 256 {
        lut[a as usize] = ((255u32 << 16) + a / 2) / a;
        a += 1;
    }
    lut
};

#[inline]
fn convert_premul_rgba_to_bgra(src: &[u8], dst: &mut [u8]) {
    for (s, d) in src.chunks_exact(4).zip(dst.chunks_exact_mut(4)) {
        let a = s[3];
        if a == 0 {
            continue;
        }
        if a == 255 {
            d[0] = s[2];
            d[1] = s[1];
            d[2] = s[0];
            d[3] = 255;
        } else {
            let inv = INV_ALPHA_LUT[a as usize];
            d[0] = (((s[2] as u32 * inv + 32768) >> 16).min(255)) as u8;
            d[1] = (((s[1] as u32 * inv + 32768) >> 16).min(255)) as u8;
            d[2] = (((s[0] as u32 * inv + 32768) >> 16).min(255)) as u8;
            d[3] = a;
        }
    }
}

pub fn circle_path(cx: f64, cy: f64, r: f64) -> Option<Path> {
    PathBuilder::from_circle(cx as f32, cy as f32, r as f32)
}

pub fn ellipse_path(cx: f64, cy: f64, rx: f64, ry: f64) -> Option<Path> {
    let mut pb = PathBuilder::new();
    let k = 0.552_284_749_8_f64;
    let ox = rx * k;
    let oy = ry * k;
    pb.move_to((cx + rx) as f32, cy as f32);
    pb.cubic_to(
        (cx + rx) as f32,
        (cy + oy) as f32,
        (cx + ox) as f32,
        (cy + ry) as f32,
        cx as f32,
        (cy + ry) as f32,
    );
    pb.cubic_to(
        (cx - ox) as f32,
        (cy + ry) as f32,
        (cx - rx) as f32,
        (cy + oy) as f32,
        (cx - rx) as f32,
        cy as f32,
    );
    pb.cubic_to(
        (cx - rx) as f32,
        (cy - oy) as f32,
        (cx - ox) as f32,
        (cy - ry) as f32,
        cx as f32,
        (cy - ry) as f32,
    );
    pb.cubic_to(
        (cx + ox) as f32,
        (cy - ry) as f32,
        (cx + rx) as f32,
        (cy - oy) as f32,
        (cx + rx) as f32,
        cy as f32,
    );
    pb.close();
    pb.finish()
}

pub fn arc_path(cx: f64, cy: f64, r: f64, a0: f64, a1: f64, steps: usize) -> Option<Path> {
    let mut pb = PathBuilder::new();
    let n = steps.max(4);
    for i in 0..=n {
        let a = a0 + (a1 - a0) * (i as f64 / n as f64);
        let x = (cx + a.cos() * r) as f32;
        let y = (cy + a.sin() * r) as f32;
        if i == 0 {
            pb.move_to(x, y);
        } else {
            pb.line_to(x, y);
        }
    }
    pb.finish()
}
