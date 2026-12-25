use std::f64::consts::PI;

use tiny_skia::{Path, PathBuilder};

use crate::core::coats::{
    COLOR_AMBER, COLOR_GREY, COLOR_IMPACT_DARK, COLOR_INK, COLOR_STICKER, COLOR_TONGUE,
    COLOR_WHITE, COLOR_ZZZ, CoatId, CoatSpec, Rgb,
};
use crate::core::math::{
    Proj2, TAU, Vec3, clamp, cos_e, lerp, project, sin_e, smoothstep,
};
use crate::core::pose::CatPose;
use crate::core::rig::{
    DIR_N, DecalPt, PART_EAR_L, PART_TAIL, RigWorkspace, SkullDecal, SolvedRig, eval_rim_segments,
    prepare_shadows, solve_rig_for,
};

use super::animal_painter::{draw_animal_face, paint_animal_markings};
use super::canvas2d::{Canvas2D, arc_path, circle_path};

#[derive(Debug, Clone, Copy)]
pub struct CatDrawOptions {
    pub x: f64,
    pub y: f64,
    pub scale: f64,
    pub coat: CoatId,
    pub view: Option<[f64; 4]>,
}

fn contours_to_path(loops: &[Vec<f64>]) -> Option<Path> {
    let mut pb = PathBuilder::new();
    let mut any = false;
    for poly in loops {
        let len = poly.len();
        if len < 4 {
            continue;
        }
        any = true;
        pb.move_to(
            ((poly[len - 2] + poly[0]) * 0.5) as f32,
            ((poly[len - 1] + poly[1]) * 0.5) as f32,
        );
        let mut j = 0;
        while j < len {
            let g = (j + 2) % len;
            pb.quad_to(
                poly[j] as f32,
                poly[j + 1] as f32,
                ((poly[j] + poly[g]) * 0.5) as f32,
                ((poly[j + 1] + poly[g + 1]) * 0.5) as f32,
            );
            j += 2;
        }
        pb.close();
    }
    if any { pb.finish() } else { None }
}

fn draw_shadow(canvas: &mut Canvas2D, ws: &mut RigWorkspace, pose: &CatPose, hi: bool) {
    let f = clamp(pose.shadow.alpha, 0.0, 1.0) * 0.16;
    if f <= 0.002 {
        return;
    }
    let j_scale = pose.shadow.scale;
    let layers = if hi { 11 } else { 8 };
    prepare_shadows(ws, pose, j_scale);
    let layer_alpha = (1.0 - (1.0 - f).powf(1.0 / layers as f64)) as f32;

    canvas.save();
    canvas.concat_matrix(1.0, 0.0, 0.0, sin_e(), 0.0, 0.0);
    for a in 0..layers {
        let c = lerp(-4.5, 4.5, a as f64 / (layers - 1) as f64);
        let mut pb = PathBuilder::new();
        let mut any = false;
        for grp in &ws.groups {
            let step = if grp.part >= PART_EAR_L && grp.b > grp.a {
                grp.b - grp.a
            } else if grp.a == grp.b {
                1
            } else if grp.part == PART_TAIL {
                2
            } else {
                1
            };
            let end = grp.b.max(grp.a + 1);
            let mut r = grp.a;
            while r < end {
                let ia = (r + step).min(grp.b);
                let w0 = r * DIR_N;
                let w1 = ia * DIR_N;
                let qa = c * (0.55 + ws.py[r].max(0.0) / 38.0);
                let qi = c * (0.55 + ws.py[ia].max(0.0) / 38.0);
                if !(qa < -ws.sh_min[r] && qi < -ws.sh_min[ia]) {
                    let mut i = 0;
                    while i < DIR_N {
                        let dc = ws.dir_cos[i];
                        let ds = ws.dir_sin[i];
                        let u = ws.sup_d[w0 + i];
                        let m = ws.sup_d[w1 + i];
                        let d0 = qa.max(-ws.sup_w[w0 + i]);
                        let d1 = qi.max(-ws.sup_w[w1 + i]);
                        let pick0 = u + d0 >= m + d1;
                        let fi = (if pick0 { w0 } else { w1 }) + i;
                        let v = if pick0 { d0 } else { d1 };
                        let px = (ws.sup_x[fi] + dc * v) as f32;
                        let py = (ws.sup_y[fi] + ds * v) as f32;
                        if i == 0 {
                            pb.move_to(px, py);
                        } else {
                            pb.line_to(px, py);
                        }
                        i += 4;
                    }
                    pb.close();
                    any = true;
                }
                r += step;
            }
        }
        if any {
            if let Some(path) = pb.finish() {
                canvas.fill_rgb(&path, Rgb(0, 0, 0), layer_alpha);
            }
        }
    }
    canvas.restore();
}

#[derive(Clone, Copy)]
struct BandSample {
    k: f64,
    p: Vec3,
    t: Vec3,
    q: Proj2,
    no: u8,
}

fn add_band<F>(
    pb: &mut PathBuilder,
    ws: &RigWorkspace,
    sample_fn: F,
    width: f64,
    steps: usize,
    depth_bias: f64,
    taper: bool,
) where
    F: Fn(f64) -> (Vec3, Vec3, Vec3),
{
    let se = sin_e();
    let ce = cos_e();
    let eval = |k: f64| -> BandSample {
        let (p, n, t) = sample_fn(k);
        let q = project(p);
        let no = if n.y * se + n.z * ce < -0.12 {
            1
        } else if ws.depth_at(q.x, q.y, 0) > q.depth + depth_bias {
            2
        } else {
            0
        };
        BandSample { k, p, t, q, no }
    };
    let bisect = |ok_s: BandSample, bad_s: BandSample| -> (BandSample, bool) {
        let mut r = ok_s;
        let mut ia = bad_s;
        for _ in 0..4 {
            let b = eval((r.k + ia.k) * 0.5);
            if b.no != 0 {
                ia = b;
            } else {
                r = b;
            }
        }
        (r, ia.no == 2)
    };

    let mut run: Vec<BandSample> = Vec::with_capacity(steps + 2);
    let mut start_cut = false;
    let flush = |pb: &mut PathBuilder, run: &mut Vec<BandSample>, start_cut: bool, end_cut: bool| {
        let t_len = run.len();
        if t_len < 2 {
            run.clear();
            return;
        }
        let mut arc = Vec::with_capacity(t_len);
        arc.push(0.0);
        for i in 1..t_len {
            arc.push(arc[i - 1] + (run[i].q.x - run[i - 1].q.x).hypot(run[i].q.y - run[i - 1].q.y));
        }
        let total = arc[t_len - 1];
        let w_env = smoothstep(width * 1.4, width * 4.0, total);
        let cap_len = width * 4.0;
        if w_env > 0.05 {
            let mut left = Vec::with_capacity(t_len);
            let mut right = Vec::with_capacity(t_len);
            for (s, e) in run.iter().enumerate() {
                let mut u = width * w_env * if taper { (1.0 - e.k * e.k).max(0.0).powf(0.6) } else { 1.0 };
                if taper && start_cut {
                    u *= (arc[s] / cap_len).min(1.0).sqrt();
                }
                if taper && end_cut {
                    u *= ((total - arc[s]) / cap_len).min(1.0).sqrt();
                }
                left.push(project(e.p.add_scaled(e.t, u)));
                right.push(project(e.p.add_scaled(e.t, -u)));
            }
            pb.move_to(left[0].x as f32, left[0].y as f32);
            for s in 1..t_len {
                pb.quad_to(
                    left[s - 1].x as f32,
                    left[s - 1].y as f32,
                    ((left[s - 1].x + left[s].x) * 0.5) as f32,
                    ((left[s - 1].y + left[s].y) * 0.5) as f32,
                );
            }
            pb.line_to(left[t_len - 1].x as f32, left[t_len - 1].y as f32);
            right.reverse();
            pb.line_to(right[0].x as f32, right[0].y as f32);
            for s in 1..t_len {
                pb.quad_to(
                    right[s - 1].x as f32,
                    right[s - 1].y as f32,
                    ((right[s - 1].x + right[s].x) * 0.5) as f32,
                    ((right[s - 1].y + right[s].y) * 0.5) as f32,
                );
            }
            pb.line_to(right[t_len - 1].x as f32, right[t_len - 1].y as f32);
            pb.close();
        }
        run.clear();
    };

    let mut prev: Option<BandSample> = None;
    for p in 0..=steps {
        let cur = eval(p as f64 / steps as f64 * 2.0 - 1.0);
        if cur.no != 0 {
            if let Some(h) = prev {
                if h.no == 0 {
                    let (bp, cut) = bisect(h, cur);
                    if (bp.k - h.k).abs() > 1e-9 {
                        run.push(bp);
                    }
                    flush(pb, &mut run, start_cut, cut);
                }
            }
        } else {
            if let Some(h) = prev {
                if h.no != 0 {
                    let (bp, cut) = bisect(cur, h);
                    start_cut = cut;
                    if (bp.k - cur.k).abs() > 1e-9 {
                        run.push(bp);
                    }
                }
            } else {
                start_cut = false;
            }
            run.push(cur);
        }
        prev = Some(cur);
    }
    flush(pb, &mut run, start_cut, false);
}

fn draw_stripes(
    canvas: &mut Canvas2D,
    ws: &RigWorkspace,
    rig: &SolvedRig,
    pose: &CatPose,
    stripe_rgb: Rgb,
    hi: bool,
) {
    let steps = if hi { 28 } else { 16 };
    let bez_tan = |a: Vec3, b: Vec3, c: Vec3, k: f64| {
        Vec3::bez3(a, b, c, (k + 0.05).min(1.0))
            .sub(Vec3::bez3(a, b, c, (k - 0.05).max(0.0)))
            .normalize(Vec3::new(0.0, 0.0, 1.0))
    };
    let ring_fn = |center: Vec3, tang: Vec3, up_ref: Vec3, rad: f64, span: f64| {
        let v = up_ref
            .add_scaled(tang, -up_ref.dot(tang))
            .normalize(Vec3::new(0.0, 1.0, 0.0));
        let ba = tang.cross(v);
        move |ua: f64| -> (Vec3, Vec3, Vec3) {
            let aa = ua * span;
            let n = Vec3::new(v.x * aa.cos(), v.y * aa.cos(), v.z * aa.cos()).add_scaled(ba, aa.sin());
            (center.add_scaled(n, rad), n, tang)
        }
    };

    let mut pb = PathBuilder::new();
    let up = rig.up;
    let c_scale = clamp((28.0 / rig.spine_len.max(8.0)).powf(0.25), 0.93, 1.13);
    let r_pel = lerp(14.8, 19.0, up) * c_scale;
    let r_mid = lerp(14.4, 19.0, up) * c_scale;
    let r_ch = lerp(14.6, 16.4, up) * c_scale;
    for (m, span, w) in [
        (-0.02, 1.5, 1.9),
        (0.24, 1.95, 2.1),
        (0.49, 1.5, 2.1),
        (0.74, 1.95, 2.1),
        (0.98, 1.45, 1.9),
    ] {
        let pos = Vec3::bez3(rig.pelvis, rig.mid, rig.chest, m);
        let rad = (1.0 - m) * (1.0 - m) * r_pel + 2.0 * m * (1.0 - m) * r_mid + m * m * r_ch;
        let t = bez_tan(rig.pelvis, rig.mid, rig.chest, clamp(m, 0.0, 1.0));
        add_band(&mut pb, ws, ring_fn(pos, t, rig.back, rad, span), w, steps, 4.0, true);
    }

    for leg in &rig.legs {
        let anchor = if leg.front { rig.chest } else { rig.pelvis };
        let u = leg.hip.lerp(anchor, 0.22);
        let k_dir = rig.frame.dir(Vec3::new(leg.side, 0.0, 0.35));
        let f_mid = Vec3::new(
            leg.knee.x * 1.7 - (leg.hip.x + leg.paw.x) * 0.35,
            leg.knee.y * 1.7 - (leg.hip.y + leg.paw.y) * 0.35,
            leg.knee.z * 1.7 - (leg.hip.z + leg.paw.z) * 0.35,
        );
        let v = if leg.front { 7.4 } else { lerp(8.6, 12.0, up) };
        let ba = if leg.front { 6.4 } else { lerp(7.2, 9.5, up) };
        for ua in [0.56, 0.86] {
            let pos = Vec3::bez3(u, f_mid, leg.paw, ua);
            let t = bez_tan(u, f_mid, leg.paw, ua);
            let rad = (1.0 - ua) * (1.0 - ua) * v + 2.0 * ua * (1.0 - ua) * ba + ua * ua * 5.1;
            add_band(&mut pb, ws, ring_fn(pos, t, k_dir, rad, 1.35), 1.35, 10, 2.5, true);
        }
    }

    let tail_n = rig.spec.dim.tail_n;
    for m in [2.5_f64, 4.7, 6.9, 9.1] {
        let d = m.floor() as usize;
        let u = rig.tail[d].lerp(rig.tail[d + 1], m - d as f64);
        let t = rig.tail[d + 1].sub(rig.tail[d]).normalize(Vec3::new(0.0, 1.0, 0.0));
        let up_v = Vec3::new(0.0, sin_e(), cos_e());
        add_band(
            &mut pb,
            ws,
            ring_fn(u, t, up_v, rig.tail_r(m), 1.75),
            1.25,
            10,
            2.0,
            false,
        );
    }
    if let Some(p) = pb.finish() {
        canvas.fill_rgb(&p, stripe_rgb, 1.0);
    }

    // Tail tip dots
    let tip_p = project(rig.tail[tail_n]);
    if ws.depth_at(tip_p.x, tip_p.y, 1 << PART_TAIL) < tip_p.depth + 1.0 {
        for u in [10.9_f64, 11.4, 12.0] {
            let k = (u.floor() as usize).min(tail_n - 1);
            let f = project(rig.tail[k].lerp(rig.tail[k + 1], u - k as f64));
            if let Some(cp) = circle_path(f.x, f.y, rig.tail_r(u) + 0.9) {
                canvas.fill_rgb(&cp, stripe_rgb, 1.0);
            }
        }
    }

    // Head stripes
    let sk = rig.spec.dim.skull;
    let ax = [
        rig.head_axes.x.normalize(Vec3::new(1.0, 0.0, 0.0)),
        rig.head_axes.y.normalize(Vec3::new(0.0, 1.0, 0.0)),
        rig.head_axes.z.normalize(Vec3::new(0.0, 0.0, 1.0)),
    ];
    let skull_pt = |m: f64, d: f64| -> (Vec3, Vec3) {
        let u = sk[0] * m.sin();
        let k = sk[1] * m.cos() * d.sin();
        let f = sk[2] * m.cos() * d.cos();
        let v = u / (sk[0] * sk[0]);
        let ba = k / (sk[1] * sk[1]);
        let ua = f / (sk[2] * sk[2]);
        let n = Vec3::new(ax[0].x * v, ax[0].y * v, ax[0].z * v)
            .add_scaled(ax[1], ba)
            .add_scaled(ax[2], ua)
            .normalize(Vec3::new(0.0, 0.0, 1.0));
        (rig.hp(u, k, f), n)
    };
    let head_band = |pb: &mut PathBuilder, m0: f64, d0: f64, m1: f64, d1: f64, w: f64, st: usize| {
        add_band(
            pb,
            ws,
            |ba| {
                let ua = (ba + 1.0) * 0.5;
                let (p0, n0) = skull_pt(lerp(m0, m1, ua), lerp(d0, d1, ua));
                let (p1, _) = skull_pt(lerp(m0, m1, ua + 0.03), lerp(d0, d1, ua + 0.03));
                let tang = p1.sub(p0).cross(n0).normalize(Vec3::new(1.0, 0.0, 0.0));
                (p0, n0, tang)
            },
            w,
            st,
            1.2,
            true,
        );
    };

    let mut hpb = PathBuilder::new();
    for s in [1.0, -1.0] {
        head_band(&mut hpb, s * 0.98, 0.02, s * 1.5, -0.25, 1.25, 8);
        head_band(&mut hpb, s * 0.94, -0.42, s * 1.42, -0.95, 1.2, 8);
        head_band(&mut hpb, s * 0.36, 1.85, s * 0.42, 2.75, 1.5, 10);
    }
    head_band(&mut hpb, 0.0, 1.75, 0.0, 2.95, 1.7, 12);
    if let Some(p) = hpb.finish() {
        canvas.fill_rgb(&p, stripe_rgb, 1.0);
    }

    let forehead_alpha = (1.0 - clamp(pose.spinner.alpha, 0.0, 1.0)) as f32;
    if forehead_alpha > 0.01 {
        let mut fpb = PathBuilder::new();
        head_band(&mut fpb, 0.0, 0.62, 0.0, 1.6, 1.7, 12);
        for s in [1.0, -1.0] {
            head_band(&mut fpb, s * 0.27, 0.68, s * 0.3, 1.5, 1.5, 12);
        }
        if let Some(p) = fpb.finish() {
            canvas.fill_rgb(&p, stripe_rgb, forehead_alpha);
        }
    }
}

fn stroke_decal(
    canvas: &mut Canvas2D,
    pts: &[DecalPt],
    closed: bool,
    width: f64,
    min_w: f64,
    rgb: Rgb,
    alpha: f32,
) {
    let g = pts.len();
    let mut sum_f = 0.0;
    let mut ok_n = 0usize;
    for e in pts {
        if e.ok {
            sum_f += e.f;
            ok_n += 1;
        }
    }
    if ok_n < 2 {
        return;
    }
    let lw = min_w.max(width * (0.45 + 0.55 * clamp(sum_f / ok_n as f64 * 1.15, 0.0, 1.0)));
    let mut pb = PathBuilder::new();
    if closed && ok_n == g {
        for (i, e) in pts.iter().enumerate() {
            if i == 0 {
                pb.move_to(e.u as f32, e.v as f32);
            } else {
                pb.line_to(e.u as f32, e.v as f32);
            }
        }
        pb.close();
    } else {
        let mut start = 0;
        if closed {
            while start < g && pts[start].ok {
                start += 1;
            }
        }
        let mut pen = false;
        for c in 0..g {
            let h = pts[(start + c) % g];
            if h.ok {
                if pen {
                    pb.line_to(h.u as f32, h.v as f32);
                } else {
                    pb.move_to(h.u as f32, h.v as f32);
                }
                pen = true;
            } else {
                pen = false;
            }
        }
    }
    if let Some(path) = pb.finish() {
        canvas.stroke_rgb(&path, rgb, alpha, lw);
    }
}

fn draw_face(
    canvas: &mut Canvas2D,
    ws: &RigWorkspace,
    rig: &SolvedRig,
    pose: &CatPose,
    coat: &CoatSpec,
    eff_scale: f64,
    hi: bool,
) {
    let dim = &rig.spec.dim;
    let eyes = pose.eyes;
    let min_w = 0.95 / eff_scale;
    let open = clamp(eyes.open, 0.0, 1.25);
    let happy = clamp(eyes.happy, 0.0, 1.0);
    let dizzy = clamp(eyes.dizzy, 0.0, 1.0);

    for side in [1.0_f64, -1.0_f64] {
        let decal = SkullDecal::new(
            rig,
            ws,
            side * dim.eye_az + clamp(eyes.look_x, -1.0, 1.0) * 0.09,
            dim.eye_el + clamp(eyes.look_y, -1.0, 1.0) * 0.09,
            0.3,
        );
        let vis = smoothstep(0.08, 0.26, decal.eval(0.0, 0.0).f) as f32;
        if vis <= 0.0 {
            continue;
        }
        let closed_i = happy.max(1.0 - smoothstep(0.3, 0.55, open));
        let stroke_col = if dizzy > 0.5 || closed_i > 0.5 {
            coat.lid
        } else {
            coat.eye
        };
        if dizzy > 0.5 {
            let k = if hi { 44 } else { 30 };
            let phase = eyes.phase * side;
            let rad = dim.eye_r + 0.5;
            let mut pts = Vec::with_capacity(k + 1);
            for ba in 0..=k {
                let ua = ba as f64 / k as f64;
                let aa = ua * TAU * 2.15 + phase;
                let n = rad * (0.06 + 0.94 * ua);
                pts.push(decal.eval(aa.cos() * n * side, aa.sin() * n));
            }
            stroke_decal(canvas, &pts, false, dim.eye_w * 0.92, min_w, stroke_col, vis);
            continue;
        }
        let rad = dim.eye_r * lerp(1.0, 0.75, dizzy * 2.0);
        let segs = if hi { 40 } else { 26 };
        let s = open.min(1.0);
        let mut u_top = if s > 0.12 {
            lerp(0.3, 1.0, (s - 0.12) / 0.88)
        } else {
            lerp(-0.5, 0.3, s / 0.12)
        };
        let mut m_bot = lerp(-0.5, -1.0, (s / 0.3).min(1.0));
        let slant = 0.16 * smoothstep(0.0, 0.3, s) * (1.0 - smoothstep(0.45, 0.95, s)) * (1.0 - happy) * side;
        if open > 1.0 {
            u_top = open;
            m_bot = -open;
        }
        u_top = lerp(u_top, 0.62, happy);
        m_bot = lerp(m_bot, 0.62, happy);
        let y_off = lerp(lerp(1.2, 0.0, s), -2.0, happy);
        let x_stretch = lerp(1.0, 1.04, happy.max(1.0 - s));

        let mut pts = Vec::with_capacity(segs);
        for k in 0..segs {
            let ang = k as f64 / segs as f64 * TAU;
            let sv = ang.sin();
            let cv = ang.cos();
            let px = cv * rad * x_stretch;
            let py = y_off
                + rad
                    * ((if sv > 0.0 { u_top * sv } else { -m_bot * sv })
                        - if sv > 0.0 { slant * cv * sv } else { 0.0 });
            pts.push(decal.eval(px, py));
        }
        if let Some(pupil_rgb) = coat.pupil {
            if closed_i <= 0.5 {
                let ok_pts: Vec<_> = pts.iter().filter(|p| p.ok).collect();
                if ok_pts.len() > 5 {
                    let mut pb = PathBuilder::new();
                    for (idx, p) in ok_pts.iter().enumerate() {
                        if idx == 0 {
                            pb.move_to(p.u as f32, p.v as f32);
                        } else {
                            pb.line_to(p.u as f32, p.v as f32);
                        }
                    }
                    pb.close();
                    if let Some(path) = pb.finish() {
                        canvas.fill_rgb(&path, pupil_rgb, vis);
                    }
                }
            }
        }
        stroke_decal(
            canvas,
            &pts,
            true,
            dim.eye_w * lerp(1.0, 1.12, happy),
            min_w,
            stroke_col,
            vis,
        );
    }

    // Custom animal face details (hamster nose/buck teeth, rabbit nose)
    draw_animal_face(canvas, ws, rig, pose, coat);

    // Cat mouth (only for animals with `draw_cat_mouth == true`)
    let m_open = clamp(pose.mouth.open, 0.0, 1.15);
    if rig.spec.draw_cat_mouth && m_open > 0.03 {
        let decal = SkullDecal::new(rig, ws, 0.0, -0.3, 0.6);
        let vis = smoothstep(0.06, 0.24, decal.eval(0.0, 0.0).f) as f32;
        if vis > 0.0 {
            let b = lerp(2.8, 8.0, m_open.min(1.0).sqrt());
            let qa = 12.5 * m_open;
            let base_y = 3.2;
            let segs = if hi { 36 } else { 22 };
            let fill_poly = |canvas: &mut Canvas2D, pts: &[(f64, f64)], col: Rgb| {
                let ok: Vec<_> = pts.iter().map(|&(x, y)| decal.eval(x, y)).filter(|p| p.ok).collect();
                if ok.len() < 3 {
                    return;
                }
                let mut pb = PathBuilder::new();
                for (i, p) in ok.iter().enumerate() {
                    if i == 0 {
                        pb.move_to(p.u as f32, p.v as f32);
                    } else {
                        pb.line_to(p.u as f32, p.v as f32);
                    }
                }
                pb.close();
                if let Some(path) = pb.finish() {
                    canvas.fill_rgb(&path, col, vis);
                }
            };
            let outer: Vec<_> = (0..segs)
                .map(|i| {
                    let ang = i as f64 / segs as f64 * TAU;
                    let sv = ang.sin();
                    (
                        ang.cos() * b * if sv < 0.0 { 1.0 - 0.1 * sv * sv } else { 1.0 },
                        base_y - 1.6 * m_open + sv * if sv > 0.0 { 2.2 * m_open } else { qa },
                    )
                })
                .collect();
            fill_poly(canvas, &outer, coat.mouth);
            let tongue: Vec<_> = (0..segs)
                .map(|i| {
                    let ang = i as f64 / segs as f64 * TAU;
                    let sv = ang.sin();
                    (
                        ang.cos() * b * 0.62,
                        base_y - 1.6 * m_open - qa * 0.72 + sv * qa * if sv > 0.0 { 0.26 } else { 0.2 },
                    )
                })
                .collect();
            fill_poly(canvas, &tongue, COLOR_TONGUE);
            if m_open > 0.35 {
                for s in [1.0, -1.0] {
                    fill_poly(
                        canvas,
                        &[
                            (s * b * 0.74, base_y - 0.5 * m_open),
                            (s * b * 0.34, base_y + 0.3 * m_open),
                            (s * b * 0.52, base_y - 4.2 * m_open),
                        ],
                        COLOR_WHITE,
                    );
                }
            }
        }
    }

    // Loading spinner
    let sp = pose.spinner;
    let sp_a = clamp(sp.alpha, 0.0, 1.0)
        * smoothstep(-0.5, -0.15, rig.head_axes.z.y * sin_e() + rig.head_axes.z.z * cos_e());
    if sp_a > 0.01 {
        let decal = SkullDecal::new(rig, ws, 0.0, dim.spin_el, 5.0);
        let w_rad = dim.spin_r;
        let half_l = (dim.spoke_l - dim.spoke_w) * 0.5;
        let half_w = dim.spoke_w * 0.5;
        let phase = sp.phase.rem_euclid(1.0);
        for i in 0..8 {
            let ang = i as f64 / 8.0 * TAU;
            let sa = ang.sin();
            let ca = ang.cos();
            let pt = |ba: f64, ua: f64| decal.eval(-(sa * ba) - ca * ua, ca * ba - sa * ua);
            let center = pt(w_rad, 0.0);
            let u = if center.ok {
                smoothstep(0.16, 0.42, center.f)
            } else {
                0.0
            };
            if u < 0.02 {
                continue;
            }
            let k = (phase - i as f64 / 8.0).rem_euclid(1.0);
            let f = smoothstep(0.12, 0.98, k);
            let col = Rgb(
                lerp(coat.spin[0].0 as f64, coat.spin[1].0 as f64, f).round() as u8,
                lerp(coat.spin[0].1 as f64, coat.spin[1].1 as f64, f).round() as u8,
                lerp(coat.spin[0].2 as f64, coat.spin[1].2 as f64, f).round() as u8,
            );
            let mut pb = PathBuilder::new();
            for ba in 0..14 {
                let ua = if ba < 7 { 1.0 } else { -1.0 };
                let aa = (ba % 7) as f64 / 6.0 * PI - PI * 0.5 + if ua < 0.0 { PI } else { 0.0 };
                let n = pt(w_rad + ua * half_l + aa.cos() * half_w, aa.sin() * half_w);
                if ba == 0 {
                    pb.move_to(n.u as f32, n.v as f32);
                } else {
                    pb.line_to(n.u as f32, n.v as f32);
                }
            }
            pb.close();
            if let Some(path) = pb.finish() {
                canvas.fill_rgb(&path, col, (sp_a * u) as f32);
            }
        }
    }
}

fn sticker_draw(
    canvas: &mut Canvas2D,
    path: &Path,
    fill: Option<Rgb>,
    stroke: Option<(Rgb, f64)>,
    alpha: f32,
) {
    let sw = stroke.map(|s| s.1).unwrap_or(0.0);
    canvas.stroke_rgb(path, COLOR_STICKER, alpha, sw + 2.6);
    if let Some(f) = fill {
        canvas.fill_rgb(path, f, alpha);
    }
    if let Some((sc, w)) = stroke {
        canvas.stroke_rgb(path, sc, alpha, w);
    }
}

fn hash_noise(x: f64) -> f64 {
    let q = (x * 127.1 + 3.7).sin() * 43758.5453;
    (q - q.floor()) * 2.0 - 1.0
}

fn draw_ink_line(canvas: &mut Canvas2D, pts: &[(f64, f64)], width_fn: impl Fn(f64) -> f64, col: Rgb, alpha: f32) {
    let n = pts.len();
    if n < 2 {
        return;
    }
    let mut left = Vec::with_capacity(n);
    let mut right = Vec::with_capacity(n);
    for (i, &(x, y)) in pts.iter().enumerate() {
        let p0 = pts[i.saturating_sub(1)];
        let p1 = pts[(i + 1).min(n - 1)];
        let len = (p1.0 - p0.0).hypot(p1.1 - p0.1).max(1.0);
        let hw = width_fn(i as f64 / (n - 1) as f64) * 0.5;
        let nx = -(p1.1 - p0.1) / len * hw;
        let ny = (p1.0 - p0.0) / len * hw;
        left.push((x + nx, y + ny));
        right.push((x - nx, y - ny));
    }
    let mut pb = PathBuilder::new();
    for (i, &(x, y)) in left.iter().chain(right.iter().rev()).enumerate() {
        if i == 0 {
            pb.move_to(x as f32, y as f32);
        } else {
            pb.line_to(x as f32, y as f32);
        }
    }
    pb.close();
    if let Some(path) = pb.finish() {
        canvas.fill_rgb(&path, col, alpha);
    }
    for (pt, u) in [(pts[0], 0.0), (pts[n - 1], 1.0)] {
        if let Some(cp) = circle_path(pt.0, pt.1, width_fn(u) * 0.5) {
            canvas.fill_rgb(&cp, col, alpha);
        }
    }
}

fn letter_glyph(ch: char) -> (f64, &'static [&'static [(f64, f64)]]) {
    const M_0: &[(f64, f64)] = &[(0.2, 10.3), (0.9, 0.1), (4.7, 6.6), (8.5, -0.3), (9.5, 10.0)];
    const E_0: &[(f64, f64)] = &[(6.3, 0.2), (0.5, 0.0), (0.0, 9.8), (6.6, 10.1)];
    const E_1: &[(f64, f64)] = &[(-0.3, 5.1), (5.3, 4.6)];
    const O_0: &[(f64, f64)] = &[
        (5.4, -0.2),
        (1.5, 0.9),
        (-0.1, 5.2),
        (1.8, 9.4),
        (5.2, 10.1),
        (8.8, 8.0),
        (9.3, 4.0),
        (7.3, 0.6),
        (4.0, 0.1),
    ];
    const W_0: &[(f64, f64)] = &[(0.0, -0.2), (2.8, 10.1), (6.0, 2.6), (8.9, 9.8), (12.1, -0.6)];
    const B_0: &[(f64, f64)] = &[(0.9, -0.9), (0.4, 6.3)];
    const B_1: &[(f64, f64)] = &[(0.1, 9.7), (0.4, 10.0)];
    // Dog / Pug / Dachshund letters: F, A, R
    const F_0: &[(f64, f64)] = &[(6.4, 0.0), (0.4, 0.2), (0.1, 10.3)];
    const F_1: &[(f64, f64)] = &[(-0.2, 5.2), (5.0, 4.7)];
    const A_0: &[(f64, f64)] = &[(-0.2, 10.2), (4.4, -0.3), (8.7, 9.9)];
    const A_1: &[(f64, f64)] = &[(1.9, 6.7), (6.9, 6.3)];
    const R_0: &[(f64, f64)] = &[(0.3, 10.3), (0.2, 0.1)];
    const R_1: &[(f64, f64)] = &[(-0.3, 0.3), (4.4, -0.2), (6.4, 2.4), (4.2, 5.1), (0.4, 5.5)];
    const R_2: &[(f64, f64)] = &[(2.9, 5.4), (7.1, 10.2)];
    // Hamster letters: S, Q, U, K
    const S_0: &[(f64, f64)] = &[
        (6.9, 1.6),
        (5.4, 0.1),
        (2.6, -0.1),
        (0.5, 1.7),
        (1.1, 3.9),
        (3.6, 5.0),
        (6.1, 6.3),
        (6.6, 8.3),
        (4.7, 10.0),
        (2.0, 10.0),
        (-0.2, 8.3),
    ];
    const Q_0: &[(f64, f64)] = &[
        (5.4, -0.2),
        (2.3, 0.4),
        (0.3, 2.8),
        (0.0, 6.0),
        (1.5, 9.0),
        (4.4, 10.2),
        (7.4, 9.0),
        (9.1, 6.2),
        (9.0, 3.0),
        (7.1, 0.6),
        (4.2, -0.1),
    ];
    const Q_1: &[(f64, f64)] = &[(5.4, 6.9), (9.8, 10.9)];
    const U_0: &[(f64, f64)] = &[
        (0.1, -0.2),
        (0.0, 4.2),
        (0.5, 7.6),
        (1.9, 9.6),
        (4.1, 10.2),
        (6.3, 9.6),
        (7.8, 7.5),
        (8.2, 4.0),
        (8.3, -0.4),
    ];
    const K_0: &[(f64, f64)] = &[(0.4, -0.3), (0.2, 10.2)];
    const K_1: &[(f64, f64)] = &[(7.0, -0.2), (0.6, 5.6)];
    const K_2: &[(f64, f64)] = &[(2.5, 4.2), (7.6, 10.2)];
    // Rabbit letters: T, H, P
    const T_0: &[(f64, f64)] = &[(-0.2, 0.3), (8.3, -0.1)];
    const T_1: &[(f64, f64)] = &[(4.2, 0.2), (3.9, 10.3)];
    const H_0: &[(f64, f64)] = &[(0.3, -0.3), (0.1, 10.2)];
    const H_1: &[(f64, f64)] = &[(8.0, -0.2), (8.1, 10.0)];
    const H_2: &[(f64, f64)] = &[(0.2, 5.2), (8.0, 4.8)];
    const P_0: &[(f64, f64)] = &[(0.4, 10.3), (0.2, 0.0)];
    const P_1: &[(f64, f64)] = &[
        (0.1, 0.2),
        (4.4, -0.1),
        (6.6, 1.2),
        (6.8, 3.4),
        (5.2, 5.2),
        (0.4, 5.8),
    ];
    match ch {
        'M' => (10.6, &[M_0]),
        'E' => (6.6, &[E_0, E_1]),
        'O' => (9.4, &[O_0]),
        'W' => (12.0, &[W_0]),
        'F' => (6.4, &[F_0, F_1]),
        'A' => (8.6, &[A_0, A_1]),
        'R' => (7.0, &[R_0, R_1, R_2]),
        'S' => (7.0, &[S_0]),
        'Q' => (10.2, &[Q_0, Q_1]),
        'U' => (8.4, &[U_0]),
        'K' => (7.4, &[K_0, K_1, K_2]),
        'T' => (8.0, &[T_0, T_1]),
        'H' => (8.2, &[H_0, H_1, H_2]),
        'P' => (7.0, &[P_0, P_1]),
        _ => (1.2, &[B_0, B_1]),
    }
}

fn draw_meow_bubble(
    canvas: &mut Canvas2D,
    rig: &SolvedRig,
    pose: &CatPose,
    view: Option<[f64; 4]>,
) {
    let fx = pose.fx;
    let loud = clamp(fx.loud, 0.0, 1.0);
    let meow = clamp(fx.meow, 0.0, 1.0);
    let word_buf = if loud > 0.5 {
        format!("{}!", rig.spec.word)
    } else {
        rig.spec.word.to_string()
    };
    let word = word_buf.as_str();
    let e_gap = 3.1;
    let seed = fx.boil * 31.0;
    let c = lerp(0.72, 1.0, loud) * lerp(0.35, 1.0, meow);
    let total_w: f64 = word.chars().map(|ch| letter_glyph(ch).0 + e_gap).sum::<f64>() - e_gap;
    let p_rad = (total_w * 0.5 + 10.5) * c;
    let t_rad = 13.6 * c;
    let head2 = project(rig.head);
    let side = clamp(rig.head_axes.z.x / rig.spec.head_scale * 1.5, -1.0, 1.0);
    let mut bx = head2.x + side * 24.0;
    let mut by = head2.y - 53.5 - 4.0 * loud - rig.spec.bubble_offset;
    if let Some(v) = view {
        bx = clamp(bx, v[0] + p_rad + 5.0, v[2] - p_rad - 5.0);
        by = clamp(by, v[1] + t_rad + 4.5, v[3]);
    }

    let alpha = smoothstep(0.05, 0.4, meow) as f32;
    if alpha <= 0.01 {
        return;
    }

    let draw_blob = |canvas: &mut Canvas2D, dx: f64, dy: f64, rx: f64, ry: f64, v: f64, wob: f64, over: f64, lw: f64| {
        let shape_pt = |ang: f64| -> (f64, f64) {
            let ca = ang.cos();
            let sa = ang.sin();
            let o = 1.0 + wob * ((2.0 * ang + v).sin() * 0.5 + (3.0 * ang + v * 1.7).sin() * 0.35 + (5.0 * ang + v * 2.3).sin() * 0.18);
            let pw = if rx > 9.0 * c { 0.86 } else { 1.0 };
            (
                dx + ca.signum() * ca.abs().powf(pw) * rx * o,
                dy + sa.signum() * sa.abs().powf(pw) * ry * o,
            )
        };
        let segs = if rx > 9.0 * c { 64 } else { 24 };
        let h0 = -2.2;
        let mut pb = PathBuilder::new();
        for i in 0..segs {
            let pt = shape_pt(h0 + i as f64 / segs as f64 * TAU);
            if i == 0 {
                pb.move_to(pt.0 as f32, pt.1 as f32);
            } else {
                pb.line_to(pt.0 as f32, pt.1 as f32);
            }
        }
        pb.close();
        if let Some(path) = pb.finish() {
            canvas.fill_rgb(&path, COLOR_WHITE, alpha);
            if rx < 9.0 * c {
                canvas.stroke_rgb(&path, COLOR_WHITE, alpha, lw + 3.0 * c);
            }
        }
        let mut ring = Vec::with_capacity(segs + 1);
        for i in 0..=segs {
            let x = i as f64 / segs as f64;
            let pt = shape_pt(h0 + x * (TAU + over));
            let na = 1.0 + wob * 1.5 * (smoothstep(0.8, 1.0, x) - smoothstep(0.86, 1.0, 1.0 - x) * 0.5);
            ring.push((dx + (pt.0 - dx) * na, dy + (pt.1 - dy) * na));
        }
        draw_ink_line(
            canvas,
            &ring,
            |u| lw * (0.8 + 0.3 * (u * 9.0 + v).sin() * (u * 4.0 + 1.0).sin()) * (0.45 + 0.55 * smoothstep(0.0, 0.09, u.min(1.0 - u))),
            COLOR_INK,
            alpha,
        );
    };

    let ix = head2.x + side * 5.0;
    let ex = bx + clamp((ix - bx) * 0.55, -p_rad * 0.62, p_rad * 0.62);
    let sy = t_rad * (1.0 - ((ex - bx) / p_rad).powi(2)).max(0.0).sqrt() + 1.2 * c;
    let ux = clamp(ix - ex, -8.0, 8.0) * c;
    draw_blob(canvas, ex + ux * 0.35, by + sy + 4.6 * c, 3.9 * c, 3.0 * c, 1.3 + seed, 0.1, 0.4, 1.7 * c);
    draw_blob(canvas, ex + ux, by + sy + 11.2 * c, 2.2 * c, 1.8 * c, 4.1 + seed, 0.1, 0.4, 1.4 * c);
    draw_blob(canvas, bx, by, p_rad, t_rad, 0.6 + seed * 0.4, 0.045, 0.3, 3.0 * c);

    const JITTER: [(f64, f64); 5] = [(-7.0, 0.7), (4.0, -0.8), (-3.0, 0.5), (6.0, -0.3), (9.0, -0.9)];
    let mut cursor_x = bx - total_w * 0.5 * c;
    for (u, ch) in word.chars().enumerate() {
        let (kw, strokes) = letter_glyph(ch);
        let jv = JITTER[u % JITTER.len()];
        let ang = (jv.0 + 1.6 * hash_noise(u as f64 + seed)) * PI / 180.0;
        let (ca, sa) = (ang.cos(), ang.sin());
        for (oi, pts) in strokes.iter().enumerate() {
            let transformed: Vec<(f64, f64)> = pts
                .iter()
                .enumerate()
                .map(|(xi, &(px, py))| {
                    let ga = (u * 40 + oi * 9 + xi) as f64 + seed;
                    let tx = (px - kw * 0.5 + hash_noise(ga) * 0.32) * c;
                    let ty = (py - 5.0 + hash_noise(ga + 0.5) * 0.32) * c;
                    (cursor_x + kw * 0.5 * c + tx * ca - ty * sa, by + jv.1 * c + tx * sa + ty * ca)
                })
                .collect();
            let lw = (2.45 + 0.35 * hash_noise((u * 3 + oi) as f64)) * c;
            let mut pb = PathBuilder::new();
            pb.move_to(transformed[0].0 as f32, transformed[0].1 as f32);
            for ai in 1..transformed.len() {
                let prev = transformed[ai - 1];
                let cur = transformed[ai];
                if ch == 'O' {
                    if let Some(&nxt) = transformed.get(ai + 1) {
                        pb.quad_to(
                            cur.0 as f32,
                            cur.1 as f32,
                            ((cur.0 + nxt.0) * 0.5) as f32,
                            ((cur.1 + nxt.1) * 0.5) as f32,
                        );
                    } else {
                        pb.line_to(cur.0 as f32, cur.1 as f32);
                    }
                } else {
                    let ga = 0.045 * hash_noise((u * 7 + oi * 3 + ai) as f64);
                    let cx = (prev.0 + cur.0) * 0.5 - (cur.1 - prev.1) * ga;
                    let cy = (prev.1 + cur.1) * 0.5 + (cur.0 - prev.0) * ga;
                    pb.quad_to(cx as f32, cy as f32, cur.0 as f32, cur.1 as f32);
                }
            }
            if let Some(path) = pb.finish() {
                canvas.stroke_rgb(&path, COLOR_INK, alpha, lw);
            }
        }
        cursor_x += (kw + e_gap) * c;
    }
}

fn draw_fx(
    canvas: &mut Canvas2D,
    rig: &SolvedRig,
    pose: &CatPose,
    front_layer: bool,
    view: Option<[f64; 4]>,
) {
    let fx = pose.fx;
    if !(fx.zzz > 0.01
        || fx.hearts > 0.01
        || fx.stars > 0.01
        || fx.impact_l > 0.01
        || fx.impact_r > 0.01
        || fx.purr > 0.01
        || fx.meow > 0.01)
    {
        return;
    }
    let phase = fx.phase.rem_euclid(1.0);
    let draw_front = front_layer;
    let draw_back = !front_layer;
    let head2 = project(rig.head);

    // Dizzy stars
    if fx.stars > 0.01 {
        let rad = 24.0 * (0.7 + 0.3 * fx.stars);
        let y_h = rig.head.y + 40.0;
        let mut stars: Vec<Vec3> = (0..5)
            .map(|e| {
                let s = (e as f64 / 5.0 + phase) * TAU;
                Vec3::new(
                    rig.head.x + s.cos() * rad,
                    y_h + 1.5 * (s * 2.0).sin(),
                    rig.head.z + s.sin() * rad,
                )
            })
            .collect();
        stars.sort_by(|a, b| a.z.total_cmp(&b.z));
        let sa = clamp(fx.stars * 1.5, 0.0, 1.0) as f32;
        for st in stars {
            let is_behind = st.z < rig.head.z;
            if is_behind && !draw_back {
                continue;
            }
            if !is_behind && !draw_front {
                continue;
            }
            let u = project(st);
            let m = 4.1 * (0.85 + 0.15 * (st.z - rig.head.z) / rad) * lerp(0.4, 1.0, fx.stars);
            let mut pb = PathBuilder::new();
            for d in 0..10 {
                let ang = -PI * 0.5 + d as f64 * PI / 5.0;
                let k = if d & 1 != 0 { m * 0.52 } else { m };
                let px = (u.x + ang.cos() * k) as f32;
                let py = (u.y + ang.sin() * k) as f32;
                if d == 0 {
                    pb.move_to(px, py);
                } else {
                    pb.line_to(px, py);
                }
            }
            pb.close();
            if let Some(path) = pb.finish() {
                sticker_draw(canvas, &path, Some(COLOR_AMBER), None, sa);
            }
        }
    }

    // ZZZ
    if draw_front && fx.zzz > 0.01 {
        for b in 0..3 {
            let qa = (phase + b as f64 / 3.0) % 1.0;
            let a = smoothstep(0.0, 0.18, qa) * (1.0 - smoothstep(0.72, 1.0, qa)) * fx.zzz;
            if a < 0.02 {
                continue;
            }
            let sz = lerp(2.4, 5.4, qa);
            let ex = head2.x + 17.0 + qa * 17.0 + (qa * 7.0).sin() * 2.2;
            let sy = head2.y - 20.0 - qa * 30.0;
            let rot = -0.14 + 0.1 * (qa * 6.0).sin();
            canvas.save();
            canvas.translate(ex, sy);
            canvas.rotate(rot);
            let mut pb = PathBuilder::new();
            pb.move_to((-sz * 0.8) as f32, (-sz) as f32);
            pb.line_to((sz * 0.8) as f32, (-sz) as f32);
            pb.line_to((-sz * 0.8) as f32, sz as f32);
            pb.line_to((sz * 0.8) as f32, sz as f32);
            if let Some(path) = pb.finish() {
                sticker_draw(canvas, &path, None, Some((COLOR_ZZZ, lerp(1.5, 2.2, qa))), a as f32);
            }
            canvas.restore();
        }
    }

    // Hearts
    if draw_front && fx.hearts > 0.01 {
        for b in 0..3 {
            let qa = (phase + b as f64 / 3.0) % 1.0;
            let a = smoothstep(0.0, 0.15, qa) * (1.0 - smoothstep(0.7, 1.0, qa)) * fx.hearts;
            if a < 0.02 {
                continue;
            }
            let side = if b == 1 { -1.0 } else { 1.0 };
            let sc = lerp(2.6, 4.8, smoothstep(0.0, 0.5, qa));
            let sx = head2.x + side * (22.0 + 9.0 * qa + 2.5 * (qa * 9.0 + b as f64).sin());
            let sy = head2.y - 14.0 - qa * 32.0;
            canvas.save();
            canvas.translate(sx, sy);
            canvas.rotate(0.16 * (qa * 8.0 + b as f64).sin());
            canvas.scale(sc, sc);
            let mut pb = PathBuilder::new();
            pb.move_to(0.0, 1.0);
            pb.cubic_to(-1.5, -0.05, -1.15, -1.15, -0.5, -1.05);
            pb.cubic_to(-0.2, -1.0, 0.0, -0.75, 0.0, -0.5);
            pb.cubic_to(0.0, -0.75, 0.2, -1.0, 0.5, -1.05);
            pb.cubic_to(1.15, -1.15, 1.5, -0.05, 0.0, 1.0);
            pb.close();
            if let Some(path) = pb.finish() {
                canvas.stroke_rgb(&path, COLOR_STICKER, a as f32, 2.6 / sc);
                canvas.fill_rgb(&path, COLOR_AMBER, a as f32);
            }
            canvas.restore();
        }
    }

    // MEOW bubble
    if draw_front && fx.meow > 0.01 {
        draw_meow_bubble(canvas, rig, pose, view);
    }

    // Purr arcs (back layer)
    if draw_back && fx.purr > 0.01 {
        let b = project(rig.chest.lerp(rig.head, 0.15));
        let lo = (rig.pelvis.x - 17.0).min(rig.chest.x - 18.0).min(head2.x - 24.0);
        let hi = (rig.pelvis.x + 17.0).max(rig.chest.x + 18.0).max(head2.x + 24.0);
        for side in [-1.0_f64, 1.0_f64] {
            for u in 0..3 {
                let m = (phase * 2.0 + u as f64 / 3.0) % 1.0;
                let r = 29.0 + m * 11.0;
                let a = smoothstep(0.0, 0.25, m) * (1.0 - smoothstep(0.55, 1.0, m)) * fx.purr;
                if a < 0.02 {
                    continue;
                }
                let k = 0.3;
                let (cx, a0, a1) = if side > 0.0 {
                    (hi - 24.0, -k, k)
                } else {
                    (lo + 24.0, PI - k, PI + k)
                };
                if let Some(path) = arc_path(cx, b.y, r, a0, a1, 10) {
                    canvas.stroke_rgb(&path, COLOR_GREY, a as f32, 1.5);
                }
            }
        }
    }

    // Paw impact burst
    let fwd = rig.frame.dir(Vec3::new(0.0, 0.0, 1.0));
    let il = fx.impact_l;
    let ir = fx.impact_r;
    let both = il > 0.01 && ir > 0.01;
    let want_impact = if fwd.z > 0.1 { draw_front } else { draw_back };
    if want_impact {
        let items: [(f64, Vec3); 2] = if both {
            [(il.max(ir), rig.legs[0].foot.lerp(rig.legs[1].foot, 0.5)), (0.0, Vec3::default())]
        } else {
            [(il, rig.legs[0].foot), (ir, rig.legs[1].foot)]
        };
        let se = sin_e();
        let ce = cos_e();
        for (b, foot) in items {
            if b < 0.01 {
                continue;
            }
            let r0 = (if both { 17.0 } else { 11.0 }) + (1.0 - b) * 7.0;
            let len = (3.0 + 5.0 * b) * if both { 1.15 } else { 1.0 };
            let base_ang = fwd.x.atan2(fwd.z);
            let a = clamp(b * 1.8, 0.0, 1.0) as f32;
            let mut pb = PathBuilder::new();
            for d in -2..=2 {
                let u = base_ang + d as f64 * 0.62;
                let k = if d & 1 != 0 { 0.6 } else { 1.0 };
                let su = u.sin();
                let cu = u.cos();
                pb.move_to(
                    (foot.x + su * r0) as f32,
                    ((foot.z + cu * r0) * se - pose.root.y * ce) as f32,
                );
                pb.line_to(
                    (foot.x + su * (r0 + len * k)) as f32,
                    ((foot.z + cu * (r0 + len * k)) * se - pose.root.y * ce) as f32,
                );
            }
            if let Some(path) = pb.finish() {
                canvas.stroke_rgb(&path, COLOR_STICKER, a, 4.4);
                canvas.stroke_rgb(&path, COLOR_IMPACT_DARK, a, 2.0);
            }
        }
    }
}

pub fn draw_cat(
    canvas: &mut Canvas2D,
    ws: &mut RigWorkspace,
    pose: &CatPose,
    opts: CatDrawOptions,
) {
    let animal = opts.coat.animal();
    let coat = opts.coat.spec();
    let (mut rig, adapted_pose) = solve_rig_for(animal, pose);
    let pose = &adapted_pose;
    let j = opts.scale * rig.spec.render_scale;
    let eff_scale = j * canvas.current_scale();
    let hi = eff_scale > 3.0;
    let dir_step = if hi { 1 } else { 2 };

    ws.build_primitives(&mut rig, pose, false);

    canvas.save();
    canvas.translate(opts.x, opts.y);
    canvas.scale(j, j);

    draw_shadow(canvas, ws, pose, hi);
    draw_fx(canvas, &rig, pose, false, None);

    if hi {
        ws.build_primitives(&mut rig, pose, true);
    }
    ws.precompute_supports(dir_step);
    ws.build_sdf(eff_scale, dir_step, &rig, pose);

    // White sticker outline
    let out_loops = ws.extract_contours(None, rig.spec.dim.outline as f32, 6, None);
    if let Some(path) = contours_to_path(&out_loops) {
        canvas.fill_rgb(&path, COLOR_STICKER, 1.0);
    }

    // Fur silhouette + clipped stripes / custom animal markings
    let fur_loops = ws.extract_contours(None, 0.0, 1, None);
    if let Some(fur_path) = contours_to_path(&fur_loops) {
        canvas.fill_rgb(&fur_path, coat.fur, 1.0);
        if let Some(stripe_rgb) = coat.stripe {
            canvas.save();
            canvas.set_clip_path(&fur_path);
            draw_stripes(canvas, ws, &rig, pose, stripe_rgb, hi);
            canvas.restore();
        } else if animal != crate::core::coats::AnimalId::Cat {
            canvas.save();
            canvas.set_clip_path(&fur_path);
            paint_animal_markings(canvas, ws, &rig, pose, coat, hi);
            canvas.restore();
        }
    }

    // Face (eyes, mouth, spinner)
    draw_face(canvas, ws, &rig, pose, coat, eff_scale, hi);

    // Rim highlight
    let rim_polys = eval_rim_segments(ws, &rig, eff_scale);
    if !rim_polys.is_empty() {
        let mut pb = PathBuilder::new();
        for poly in rim_polys {
            if poly.len() < 3 {
                continue;
            }
            for (i, &(x, y)) in poly.iter().enumerate() {
                if i == 0 {
                    pb.move_to(x as f32, y as f32);
                } else {
                    pb.line_to(x as f32, y as f32);
                }
            }
            pb.close();
        }
        if let Some(path) = pb.finish() {
            canvas.fill_rgb(&path, coat.rim, 1.0);
        }
    }

    // Front FX
    let local_view = opts.view.map(|v| {
        [
            (v[0] - opts.x) / j,
            (v[1] - opts.y) / j,
            (v[2] - opts.x) / j,
            (v[3] - opts.y) / j,
        ]
    });
    draw_fx(canvas, &rig, pose, true, local_view);

    canvas.restore();
}
