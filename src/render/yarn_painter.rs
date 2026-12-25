use tiny_skia::PathBuilder;

use crate::core::coats::{COLOR_STICKER, Rgb};
use crate::core::math::{cos_e, sin_e};
use crate::core::yarn::YarnSim;

use super::canvas2d::{Canvas2D, circle_path, ellipse_path};

const YARN_GOLD: Rgb = Rgb::hex(0xE9B53A);
const YARN_LINE: Rgb = Rgb::hex(0xB98717);
const SHADOW_RGB: Rgb = Rgb(0, 0, 0);

fn tail_curve_path(pts: &[(f64, f64)]) -> Option<tiny_skia::Path> {
    if pts.len() < 2 {
        return None;
    }
    let mut pb = PathBuilder::new();
    pb.move_to(pts[0].0 as f32, pts[0].1 as f32);
    for m in 1..pts.len() - 1 {
        let mx = (pts[m].0 + pts[m + 1].0) * 0.5;
        let my = (pts[m].1 + pts[m + 1].1) * 0.5;
        pb.quad_to(pts[m].0 as f32, pts[m].1 as f32, mx as f32, my as f32);
    }
    let last = pts[pts.len() - 1];
    pb.line_to(last.0 as f32, last.1 as f32);
    pb.finish()
}

pub fn draw_yarn(canvas: &mut Canvas2D, yarn: &YarnSim, opacity: f32) {
    let va = sin_e();
    let ce = cos_e();
    let s = yarn.b.r;
    let (ux, uy) = yarn.center();

    canvas.save();
    canvas.alpha *= opacity.clamp(0.0, 1.0);

    // 6-layer soft shadow
    let sx = yarn.b.x + s * 0.5 + yarn.b.y * 0.34;
    let sy = yarn.b.z * va + s * 0.1 + yarn.b.y * 0.08;
    for d in 0..6 {
        let rad = s * (1.22 - d as f64 * 0.12);
        if let Some(p) = ellipse_path(sx, sy, rad, rad * va) {
            canvas.fill_rgb(&p, SHADOW_RGB, 0.03);
        }
    }

    // Tail polyline
    let mut tail_pts = Vec::with_capacity(yarn.b.tail.len() + 1);
    tail_pts.push((yarn.b.x, yarn.b.z * va - 2.0));
    for t in &yarn.b.tail {
        tail_pts.push((t.x, t.z * va - 1.5));
    }
    let tail_path = tail_curve_path(&tail_pts);

    // White sticker outline for tail and ball
    if let Some(ref tp) = tail_path {
        canvas.stroke_rgb(tp, COLOR_STICKER, 1.0, s * 0.135 + 5.0);
    }
    if let Some(p) = circle_path(ux, uy, s + 3.4) {
        canvas.fill_rgb(&p, COLOR_STICKER, 1.0);
    }

    // Golden tail & ball body
    if let Some(ref tp) = tail_path {
        canvas.stroke_rgb(tp, YARN_GOLD, 1.0, s * 0.135);
    }
    if let Some(ball_p) = circle_path(ux, uy, s) {
        canvas.fill_rgb(&ball_p, YARN_GOLD, 1.0);
        // Clip 3D yarn strands inside ball circle
        canvas.set_clip_path(&ball_p);
        let mut pb = PathBuilder::new();
        let m = yarn.b.m;
        for strand in &yarn.strands {
            let mut pen = false;
            for f in strand {
                let v = m[0] * f[0] + m[1] * f[1] + m[2] * f[2];
                let ba = m[3] * f[0] + m[4] * f[1] + m[5] * f[2];
                let ua = m[6] * f[0] + m[7] * f[1] + m[8] * f[2];
                if ua * ce + ba * va < 0.0 {
                    pen = false;
                    continue;
                }
                let px = (ux + v * s) as f32;
                let py = (uy + (ua * va - ba * ce) * s) as f32;
                if pen {
                    pb.line_to(px, py);
                } else {
                    pb.move_to(px, py);
                }
                pen = true;
            }
        }
        if let Some(lines) = pb.finish() {
            canvas.stroke_rgb(&lines, YARN_LINE, 1.0, (s * 0.085).max(1.3));
        }
    }

    canvas.restore();
}
