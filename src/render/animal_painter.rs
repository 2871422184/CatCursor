//! Custom per-animal 2D vector painters (markings, snouts, ears, noses, paws, cotton tail)
//! ported verbatim from `Resources/cat.js` (`dog.js`, `hamster.js`, `rabbit.js`).

use std::f64::consts::PI;
use std::sync::OnceLock;

use tiny_skia::PathBuilder;

use crate::core::animals::{
    AnimalEarSlice, DogCfg, HAM_BODY_R, HeadBlob, RAB_CHEEK, RAB_HEAD, dog_cfg, dog_ear_slices,
    dog_jaw_blobs, dog_mouth_cavity_blobs, dog_mouth_open, dog_tongue_blobs, dog_tongue_weight,
    hamster_cheek_blob, hamster_ear_meta, rabbit_ear_chain,
};
use crate::core::coats::{AnimalId, COLOR_WHITE, CoatSpec, Rgb};
use crate::core::math::{Proj2, TAU, Vec3, clamp, cos_e, lerp, project, sin_e, smoothstep};
use crate::core::pose::CatPose;
use crate::core::rig::{
    PART_BODY, PART_EAR_L, PART_EAR_R, PART_SKULL, PART_TAIL, RigWorkspace, SkullDecal, SolvedRig,
};

use super::canvas2d::{Canvas2D, circle_path};

// ============================================================================
// Shared 2D/3D ellipsoid silhouette helpers
// ============================================================================

const RING_N: usize = 24;

fn ring_table() -> &'static ([f64; RING_N], [f64; RING_N]) {
    static TBL: OnceLock<([f64; RING_N], [f64; RING_N])> = OnceLock::new();
    TBL.get_or_init(|| {
        let mut c = [0.0; RING_N];
        let mut s = [0.0; RING_N];
        for i in 0..RING_N {
            let a = i as f64 / RING_N as f64 * TAU;
            c[i] = a.cos();
            s[i] = a.sin();
        }
        (c, s)
    })
}

struct SupportRing {
    px: [f64; RING_N],
    py: [f64; RING_N],
    h: [f64; RING_N],
}

fn head_blob_ring(
    rig: &SolvedRig,
    x: f64,
    y: f64,
    z: f64,
    r: [f64; 3],
    a_rot: f64,
    b_rot: f64,
    pad: f64,
    scale: f64,
) -> SupportRing {
    let (rc, rs) = ring_table();
    let ax = rig.head_axes.x;
    let ay = rig.head_axes.y;
    let az = rig.head_axes.z;
    let w = project(rig.hp(x, y, z));
    let (pa, ea) = (a_rot.cos(), a_rot.sin());
    let (zb, ib) = (b_rot.cos(), b_rot.sin());
    let se = sin_e();
    let ce = cos_e();

    let mut za = 0.0;
    let mut rq = 0.0;
    let mut na = 0.0;
    let dirs = [
        (zb, ib, 0.0, r[0]),
        (-pa * ib, pa * zb, ea, r[1]),
        (ea * ib, -ea * zb, pa, r[2]),
    ];
    for (ya, vq, hq, oq) in dirs {
        let xa = ax.x * ya + ay.x * vq + az.x * hq;
        let sq = ax.y * ya + ay.y * vq + az.y * hq;
        let fa = ax.z * ya + ay.z * vq + az.z * hq;
        let p_a = xa * oq * scale;
        let m_q = (fa * se - sq * ce) * oq * scale;
        za += p_a * p_a;
        rq += p_a * m_q;
        na += m_q * m_q;
    }

    let mut px = [0.0; RING_N];
    let mut py = [0.0; RING_N];
    let mut h = [0.0; RING_N];
    for i in 0..RING_N {
        let vq = rc[i];
        let hq = rs[i];
        let oq = za * vq + rq * hq;
        let xa = rq * vq + na * hq;
        let sq = (oq * vq + xa * hq).max(1e-12).sqrt();
        px[i] = w.x + oq / sq + pad * vq;
        py[i] = w.y + xa / sq + pad * hq;
        h[i] = px[i] * vq + py[i] * hq;
    }
    SupportRing { px, py, h }
}

fn sphere_ring(pos: Vec3, radius: f64) -> SupportRing {
    let (rc, rs) = ring_table();
    let q = project(pos);
    let mut px = [0.0; RING_N];
    let mut py = [0.0; RING_N];
    let mut h = [0.0; RING_N];
    for i in 0..RING_N {
        px[i] = q.x + radius * rc[i];
        py[i] = q.y + radius * rs[i];
        h[i] = px[i] * rc[i] + py[i] * rs[i];
    }
    SupportRing { px, py, h }
}

fn add_ring_chain(pb: &mut PathBuilder, chain: &[SupportRing]) {
    if chain.is_empty() {
        return;
    }
    let segs = chain.len().saturating_sub(1).max(1);
    for l in 0..segs {
        let q = &chain[l];
        let v = if l + 1 < chain.len() {
            &chain[l + 1]
        } else {
            q
        };
        let last = RING_N - 1;
        let r0 = if q.h[last] >= v.h[last] { q } else { v };
        let mut gx = r0.px[last];
        let mut gy = r0.py[last];
        for w in 0..=RING_N {
            let idx = w % RING_N;
            let p = if q.h[idx] >= v.h[idx] { q } else { v };
            let ex = p.px[idx];
            let ey = p.py[idx];
            if w == 0 {
                pb.move_to(((gx + ex) * 0.5) as f32, ((gy + ey) * 0.5) as f32);
            } else {
                pb.quad_to(gx as f32, gy as f32, ((gx + ex) * 0.5) as f32, ((gy + ey) * 0.5) as f32);
            }
            gx = ex;
            gy = ey;
        }
        pb.close();
    }
}

fn fill_ring_chains(canvas: &mut Canvas2D, col: Rgb, chains: &[Vec<SupportRing>]) {
    let mut pb = PathBuilder::new();
    for ch in chains {
        add_ring_chain(&mut pb, ch);
    }
    if let Some(path) = pb.finish() {
        canvas.fill_rgb(&path, col, 1.0);
    }
}

fn add_poly(pb: &mut PathBuilder, pts: &[(f64, f64)]) {
    if pts.len() < 3 {
        return;
    }
    for (i, &(x, y)) in pts.iter().enumerate() {
        if i == 0 {
            pb.move_to(x as f32, y as f32);
        } else {
            pb.line_to(x as f32, y as f32);
        }
    }
    pb.close();
}

fn add_capsule_2d(pb: &mut PathBuilder, a: Proj2, ra: f64, b: Proj2, rb: f64) {
    if ra <= 0.05 && rb <= 0.05 {
        return;
    }
    let dist = (b.x - a.x).hypot(b.y - a.y);
    if dist <= (ra - rb).abs() + 1e-4 {
        let (c, r) = if ra >= rb { (a, ra) } else { (b, rb) };
        if r > 0.05 {
            let steps = 20;
            for i in 0..steps {
                let ang = i as f64 / steps as f64 * TAU;
                let x = (c.x + ang.cos() * r) as f32;
                let y = (c.y + ang.sin() * r) as f32;
                if i == 0 {
                    pb.move_to(x, y);
                } else {
                    pb.line_to(x, y);
                }
            }
            pb.close();
        }
        return;
    }
    let ang = (b.y - a.y).atan2(b.x - a.x);
    let s = clamp((ra - rb) / dist.max(1e-3), -1.0, 1.0).acos();
    let a0 = ang + s;
    let a1 = ang - s + TAU;
    let b0 = ang - s;
    let b1 = ang + s;
    let mut pts = Vec::with_capacity(28);
    let n1 = 14usize;
    for i in 0..=n1 {
        let t = a0 + (a1 - a0) * (i as f64 / n1 as f64);
        pts.push((a.x + t.cos() * ra, a.y + t.sin() * ra));
    }
    let n2 = 12usize;
    for i in 0..=n2 {
        let t = b0 + (b1 - b0) * (i as f64 / n2 as f64);
        pts.push((b.x + t.cos() * rb, b.y + t.sin() * rb));
    }
    add_poly(pb, &pts);
}

struct EllipsoidProj {
    q: Vec3,
    e1: Vec3,
    e2: Vec3,
    s: Proj2,
    t: [Proj2; 3],
    depth: f64,
}

impl EllipsoidProj {
    fn new(center: Vec3, axes: [Vec3; 3]) -> Self {
        let view = Vec3::new(0.0, sin_e(), cos_e());
        let q = Vec3::new(
            axes[0].dot(view) / axes[0].dot(axes[0]).max(1e-9),
            axes[1].dot(view) / axes[1].dot(axes[1]).max(1e-9),
            axes[2].dot(view) / axes[2].dot(axes[2]).max(1e-9),
        )
        .normalize(Vec3::new(0.0, 0.0, 1.0));
        let ref_v = if q.y.abs() < 0.9 {
            Vec3::new(0.0, 1.0, 0.0)
        } else {
            Vec3::new(1.0, 0.0, 0.0)
        };
        let e1 = ref_v.cross(q).normalize(Vec3::new(1.0, 0.0, 0.0));
        let e2 = q.cross(e1);
        let s = project(center);
        let t = [project(axes[0]), project(axes[1]), project(axes[2])];
        Self {
            q,
            e1,
            e2,
            s,
            t,
            depth: s.depth,
        }
    }

    #[inline]
    fn at(&self, l: f64, q: f64, v: f64) -> (f64, f64) {
        (
            self.s.x + self.t[0].x * l + self.t[1].x * q + self.t[2].x * v,
            self.s.y + self.t[0].y * l + self.t[1].y * q + self.t[2].y * v,
        )
    }

    #[inline]
    fn rim(&self, ang: f64) -> (f64, f64) {
        let c = ang.cos();
        let s = ang.sin();
        self.at(
            self.e1.x * c + self.e2.x * s,
            self.e1.y * c + self.e2.y * s,
            self.e1.z * c + self.e2.z * s,
        )
    }
}

fn fill_ellipsoid_rim(canvas: &mut Canvas2D, ep: &EllipsoidProj, col: Rgb, steps: usize) {
    let mut pb = PathBuilder::new();
    let pts: Vec<(f64, f64)> = (0..steps)
        .map(|i| ep.rim(i as f64 / steps as f64 * TAU))
        .collect();
    add_poly(&mut pb, &pts);
    if let Some(p) = pb.finish() {
        canvas.fill_rgb(&p, col, 1.0);
    }
}

/// Spherical cap painted onto a projected 3D ellipsoid (matching `tA` in hamster.js / `Qq` in rabbit.js).
fn fill_ellipsoid_cap(
    canvas: &mut Canvas2D,
    ep: &EllipsoidProj,
    dir_in: Vec3,
    cos_thresh: f64,
    col: Rgb,
    segs: usize,
) {
    let d = dir_in.normalize(Vec3::new(0.0, 0.0, 1.0));
    let s = ep.q;
    let t = d.dot(s);
    let l = (1.0 - cos_thresh * cos_thresh).max(0.0).sqrt();
    let q = s.sub(Vec3::new(d.x * t, d.y * t, d.z * t));
    let v = q.len();
    let fallback = if d.y.abs() < 0.9 {
        Vec3::new(d.z, 0.0, -d.x).normalize(Vec3::new(1.0, 0.0, 0.0))
    } else {
        Vec3::new(1.0, 0.0, 0.0)
    };
    let r = q.normalize(fallback);
    let g = d.cross(r);
    let c = if v < 1e-5 {
        if t > 0.0 { -2.0 } else { 2.0 }
    } else {
        -cos_thresh * t / (l * v).max(1e-9)
    };
    if c >= 1.0 && t < cos_thresh {
        return;
    }
    let big_l = if c >= 1.0 {
        0.0
    } else if c <= -1.0 {
        PI
    } else {
        c.acos()
    };
    if big_l == 0.0 {
        fill_ellipsoid_rim(canvas, ep, col, 40);
        return;
    }
    let p_fn = |ea: f64| -> Vec3 {
        let z = l * ea.cos();
        let ia = l * ea.sin();
        Vec3::new(
            d.x * cos_thresh + r.x * z + g.x * ia,
            d.y * cos_thresh + r.y * z + g.y * ia,
            d.z * cos_thresh + r.z * z + g.z * ia,
        )
    };
    let ea = ((segs as f64 * big_l / PI).ceil() as usize).max(6);
    let mut w = Vec::with_capacity(ea + 20);
    for z in 0..=ea {
        let pt = p_fn(big_l * (2.0 * z as f64 / ea as f64 - 1.0));
        w.push(ep.at(pt.x, pt.y, pt.z));
    }
    if big_l < PI {
        let z = p_fn(big_l);
        let ia = z.dot(ep.e2).atan2(z.dot(ep.e1));
        let za = d.dot(ep.e2).atan2(d.dot(ep.e1)) - ia;
        let rq = za.sin().atan2(za.cos());
        let na = (rq.abs() * 6.0).ceil() as usize;
        for va in 1..(2 * na) {
            w.push(ep.rim(ia + rq * va as f64 / na.max(1) as f64));
        }
    }
    let mut pb = PathBuilder::new();
    add_poly(&mut pb, &w);
    if let Some(path) = pb.finish() {
        canvas.fill_rgb(&path, col, 1.0);
    }
}

fn fill_mask_loop(canvas: &mut Canvas2D, ep: &EllipsoidProj, loop_pts: &[Vec3], col: Rgb) {
    let n = loop_pts.len();
    let dots: Vec<f64> = loop_pts.iter().map(|p| p.dot(ep.q)).collect();
    let mut s = 0usize;
    while s < n && dots[s] > 0.0 {
        s += 1;
    }
    if s < n {
        let mut g = 0usize;
        while g < n && dots[(s + g) % n] <= 0.0 {
            g += 1;
        }
        if g == n {
            return;
        }
    }
    let crossing = |a: usize, b: usize| -> f64 {
        let w = dots[a] / (dots[a] - dots[b]);
        let pt = loop_pts[a].lerp(loop_pts[b], w);
        pt.dot(ep.e2).atan2(pt.dot(ep.e1))
    };
    let mut poly = Vec::with_capacity(n + 24);
    let mut q_ang: Option<f64> = None;
    let mut v_ang: Option<f64> = None;
    let push_arc = |poly: &mut Vec<(f64, f64)>, a: f64, b: f64| {
        let mut w = (b - a) % TAU;
        if w < 0.0 {
            w += TAU;
        }
        if w > PI * 1.5 {
            w -= TAU;
        }
        let steps = (w.abs() * 6.0).ceil() as usize;
        for p in 1..steps {
            poly.push(ep.rim(a + w * p as f64 / steps as f64));
        }
    };
    for g in 0..n {
        let c = (s + g) % n;
        let w = (c + 1) % n;
        if dots[c] > 0.0 {
            poly.push(ep.at(loop_pts[c].x, loop_pts[c].y, loop_pts[c].z));
        }
        if (dots[c] > 0.0) != (dots[w] > 0.0) {
            let ang = crossing(c, w);
            if dots[w] > 0.0 {
                if let Some(qa) = q_ang {
                    push_arc(&mut poly, qa, ang);
                } else {
                    v_ang = Some(ang);
                }
            } else {
                q_ang = Some(ang);
            }
            poly.push(ep.rim(ang));
        }
    }
    if let (Some(qa), Some(va)) = (q_ang, v_ang) {
        push_arc(&mut poly, qa, va);
    }
    let mut pb = PathBuilder::new();
    add_poly(&mut pb, &poly);
    if let Some(path) = pb.finish() {
        canvas.fill_rgb(&path, col, 1.0);
    }
}

fn add_head_lump(
    pb: &mut PathBuilder,
    rig: &SolvedRig,
    x: f64,
    y: f64,
    z: f64,
    rx: f64,
    ry: f64,
    rz: f64,
) {
    let ring = head_blob_ring(rig, x, y, z, [rx, ry, rz], 0.0, 0.0, 0.0, 1.0);
    add_ring_chain(pb, &[ring]);
}

fn add_paired_cheek_hull(
    pb: &mut PathBuilder,
    rig: &SolvedRig,
    cheek: HeadBlob,
    scale: f64,
    ensure_cw: bool,
) {
    let ha = rig.head_axes;
    let yp = [project(ha.x), project(ha.y), project(ha.z)];
    let s = project(rig.hp(0.0, cheek.y * scale, cheek.z * scale));
    let tx = yp[0].x * cheek.x * scale;
    let ty = yp[0].y * cheek.x * scale;
    let mut pts = Vec::with_capacity(40);
    for v in 0..40 {
        let r = v as f64 / 40.0 * TAU;
        let (cr, sr) = (r.cos(), r.sin());
        let w0 = (yp[0].x * cr + yp[0].y * sr) * cheek.r[0] * scale;
        let w1 = (yp[1].x * cr + yp[1].y * sr) * cheek.r[1] * scale;
        let w2 = (yp[2].x * cr + yp[2].y * sr) * cheek.r[2] * scale;
        let l = (w0 * w0 + w1 * w1 + w2 * w2).sqrt().max(1e-9);
        let sign = if tx * cr + ty * sr > 0.0 { 1.0 } else { -1.0 };
        let ex = s.x
            + sign * tx
            + yp[0].x * cheek.r[0] * scale * w0 / l
            + yp[1].x * cheek.r[1] * scale * w1 / l
            + yp[2].x * cheek.r[2] * scale * w2 / l;
        let ey = s.y
            + sign * ty
            + yp[0].y * cheek.r[0] * scale * w0 / l
            + yp[1].y * cheek.r[1] * scale * w1 / l
            + yp[2].y * cheek.r[2] * scale * w2 / l;
        pts.push((ex, ey));
    }
    if ensure_cw {
        let mut area = 0.0;
        for i in 0..pts.len() {
            let nxt = pts[(i + 1) % pts.len()];
            area += pts[i].0 * nxt.1 - nxt.0 * pts[i].1;
        }
        if area < 0.0 {
            pts.reverse();
        }
    }
    add_poly(pb, &pts);
}

// ============================================================================
// Dog / Pug / Dachshund custom painter (04_dog.js qV)
// ============================================================================

fn paint_dog_family(
    canvas: &mut Canvas2D,
    ws: &RigWorkspace,
    rig: &SolvedRig,
    pose: &CatPose,
    coat: &CoatSpec,
    cfg: &DogCfg,
    hi: bool,
) {
    let open = dog_mouth_open(pose);
    let view = Vec3::new(0.0, sin_e(), cos_e());
    let up = rig.up;
    let sk = cfg.sk;
    let body = &rig.spec.body;
    let jq = 0.12;
    let tan_col = coat.tan.unwrap_or(coat.fur);
    let nose_col = coat.nose.unwrap_or(coat.fur);
    let tongue_col = coat.tongue.unwrap_or(coat.mouth);

    let skip_all_except = |parts: &[u8]| -> u32 {
        let mut mask = 511u32;
        for &p in parts {
            mask &= !(1u32 << p);
        }
        mask
    };

    let part_chain = |pid: u8| -> Vec<SupportRing> {
        if pid == PART_TAIL {
            return rig
                .tail
                .iter()
                .enumerate()
                .map(|(i, &pt)| sphere_ring(pt, rig.tail_r(i as f64)))
                .collect();
        }
        if pid == PART_BODY {
            let r_pel = lerp(body.pelvis[0], body.pelvis[1], up);
            let r_mid = lerp(body.mid[0], body.mid[1], up);
            let r_ch = lerp(body.chest[0], body.chest[1], up);
            return [0.0, 0.25, 0.5, 0.75, 1.0]
                .iter()
                .map(|&g| {
                    let x = (1.0 - g) * (1.0 - g);
                    let a = 2.0 * g * (1.0 - g);
                    let e = g * g;
                    sphere_ring(
                        Vec3::bez3(rig.pelvis, rig.mid, rig.chest, g),
                        (x * r_pel + a * r_mid + e * r_ch) * 0.96,
                    )
                })
                .collect();
        }
        let leg = rig.legs[(pid - 1) as usize];
        let anchor = if leg.front { rig.chest } else { rig.pelvis };
        let hq = leg.hip.lerp(anchor, 0.22);
        let q = Vec3::new(
            leg.knee.x * 1.7 - (leg.hip.x + leg.paw.x) * 0.35,
            leg.knee.y * 1.7 - (leg.hip.y + leg.paw.y) * 0.35,
            leg.knee.z * 1.7 - (leg.hip.z + leg.paw.z) * 0.35,
        );
        let f0 = if leg.front {
            body.front[0]
        } else {
            lerp(body.back[0][0], body.back[0][1], up)
        };
        let f1 = if leg.front {
            body.front[1]
        } else {
            lerp(body.back[1][0], body.back[1][1], up)
        };
        let mut out: Vec<SupportRing> = [0.0, 0.25, 0.5, 0.75, 1.0]
            .iter()
            .map(|&g| {
                sphere_ring(
                    Vec3::bez3(hq, q, leg.paw, g),
                    (1.0 - g) * (1.0 - g) * f0 + 2.0 * g * (1.0 - g) * f1 + g * g * body.paw,
                )
            })
            .collect();
        out.push(sphere_ring(leg.foot, 5.0));
        out
    };

    let occlude_over = |canvas: &mut Canvas2D, pts: &[Proj2], parts: &[u8]| {
        let hq_mask = skip_all_except(parts);
        let mut remaining: Vec<u8> = parts.to_vec();
        let mut hit_parts: Vec<u8> = Vec::new();
        for pt in pts {
            if !remaining.is_empty() && ws.depth_at(pt.x, pt.y, hq_mask) > pt.depth + 1.0 {
                let mut i = 0;
                while i < remaining.len() {
                    let f = remaining[i];
                    if ws.depth_at(pt.x, pt.y, skip_all_except(&[f])) > pt.depth + 1.0 {
                        hit_parts.push(f);
                        remaining.remove(i);
                    } else {
                        i += 1;
                    }
                }
            }
        }
        if !hit_parts.is_empty() {
            let chains: Vec<Vec<SupportRing>> = hit_parts.into_iter().map(part_chain).collect();
            fill_ring_chains(canvas, coat.fur, &chains);
        }
    };

    let all_non_head = [PART_BODY, 1, 2, 3, 4, PART_TAIL];
    let skull_ring = |pad: f64, sc: f64| {
        head_blob_ring(rig, 0.0, 0.0, 0.0, sk, 0.0, 0.0, pad, sc)
    };
    let blob_ring = |b: HeadBlob, pad: f64| {
        head_blob_ring(rig, b.x, b.y, b.z, b.r, 0.0, 0.0, pad, 1.0)
    };
    let ear_slice_ring = |e: AnimalEarSlice, pad: f64| {
        head_blob_ring(rig, e.x, e.y, e.z, [e.hw, e.hh, e.th], e.a, e.b, pad, 1.0)
    };

    let skull_cover = |canvas: &mut Canvas2D, dot_v: f64| {
        if dot_v < jq {
            let kq = lerp(0.74, 1.0, smoothstep(-jq, 0.38 - jq, -dot_v));
            fill_ring_chains(canvas, coat.fur, &[vec![skull_ring(0.0, kq)]]);
        }
    };

    let paint_tail_tip = |canvas: &mut Canvas2D| {
        if !cfg.tip {
            return;
        }
        let tn = rig.spec.dim.tail_n;
        let hq = project(rig.tail[tn]);
        if ws.depth_at(hq.x, hq.y, 1 << PART_TAIL) > hq.depth + 14.0 {
            return;
        }
        let pts_3d: Vec<Vec3> = [0.72, 0.8, 0.88, 0.94, 1.0]
            .iter()
            .map(|&q| {
                let y = ((q * tn as f64).floor() as usize).min(tn - 1);
                rig.tail[y].lerp(rig.tail[y + 1], q * tn as f64 - y as f64)
            })
            .collect();
        let rings: Vec<SupportRing> = pts_3d
            .iter()
            .enumerate()
            .map(|(y, &pt)| sphere_ring(pt, 4.6 + 0.4 * (y + 1) as f64 / 5.0))
            .collect();
        fill_ring_chains(canvas, tan_col, &[rings]);
        let proj_pts: Vec<Proj2> = pts_3d.iter().map(|&p| project(p)).collect();
        occlude_over(canvas, &proj_pts, &[PART_BODY, 1, 2, 3, 4]);
        if proj_pts
            .iter()
            .any(|p| ws.depth_at(p.x, p.y, skip_all_except(&[PART_SKULL])) > p.depth)
        {
            fill_ring_chains(canvas, coat.fur, &[vec![skull_ring(1.2, 1.0)]]);
        }
    };

    let paint_pug_swirl = |canvas: &mut Canvas2D, in_front: bool| {
        let Some(na) = cfg.swirl else { return };
        let tn = rig.spec.dim.tail_n;
        if tn < 5 || na >= tn {
            return;
        }
        let nq = rig.tail[1]
            .sub(rig.tail[0])
            .cross(rig.tail[4].sub(rig.tail[3]))
            .normalize(Vec3::new(0.0, 1.0, 0.0));
        let zq = 1.5 * smoothstep(0.2, 0.5, (nq.y * sin_e() + nq.z * cos_e()).abs());
        if zq < 0.1 {
            return;
        }
        let mut pts = Vec::new();
        for aq in na..tn {
            let dq = rig.tail[aq].sub(rig.tail[aq - 1]);
            let lq = rig.tail[aq + 1].sub(rig.tail[aq]);
            let nv = lq.sub(dq);
            let sv = nv.len().max(1e-9);
            let ev = rig.tail_r(aq as f64) * lerp(0.4, 0.95, aq as f64 / tn as f64);
            pts.push(project(Vec3::new(
                rig.tail[aq].x + nv.x / sv * ev,
                rig.tail[aq].y + nv.y / sv * ev,
                rig.tail[aq].z + nv.z / sv * ev,
            )));
        }
        if pts.len() >= 2 {
            let mut pb = PathBuilder::new();
            pb.move_to(pts[0].x as f32, pts[0].y as f32);
            for i in 1..(pts.len() - 1) {
                pb.quad_to(
                    pts[i].x as f32,
                    pts[i].y as f32,
                    ((pts[i].x + pts[i + 1].x) * 0.5) as f32,
                    ((pts[i].y + pts[i + 1].y) * 0.5) as f32,
                );
            }
            if let Some(last) = pts.last() {
                pb.line_to(last.x as f32, last.y as f32);
            }
            if let Some(path) = pb.finish() {
                canvas.stroke_rgb(&path, coat.rim, 1.0, zq);
            }
        }
        for p in &mut pts {
            p.depth += 8.0;
        }
        occlude_over(canvas, &pts, &[PART_BODY, 1, 2, 3, 4]);
        if !in_front
            && pts
                .iter()
                .any(|p| ws.depth_at(p.x, p.y, 1 << PART_SKULL) > p.depth)
        {
            fill_ring_chains(canvas, coat.fur, &[vec![skull_ring(1.2, 1.0)]]);
        }
    };

    let paint_socks = |canvas: &mut Canvas2D| {
        let Some(va) = cfg.socks else { return };
        let dir_dot = |a: Vec3, b: Vec3| {
            let d = a.sub(b);
            (d.y * sin_e() + d.z * cos_e()) / d.len().max(1e-9)
        };
        let ba = dir_dot(rig.chest, rig.pelvis);
        let xq = dir_dot(rig.legs[0].hip, rig.legs[1].hip);
        let mut items: Vec<(usize, Proj2, f64)> = (0..4)
            .map(|zq| {
                let leg = rig.legs[zq];
                let dq = (if zq < 2 { -ba } else { ba }).max(0.0)
                    + (if zq % 2 == 1 { xq } else { -xq }).max(0.0);
                let lq = 1.0 - smoothstep(0.68, 0.86, dq);
                let mut nv = project(leg.paw);
                nv.depth += 12.0;
                (zq, nv, lq)
            })
            .collect();
        items.sort_by(|a, b| a.1.depth.total_cmp(&b.1.depth));
        for (idx, q, w) in items {
            if w < 0.05 {
                continue;
            }
            let leg = rig.legs[idx];
            let mk = |ev: f64| {
                vec![
                    sphere_ring(leg.paw.lerp(leg.knee, va), 6.6 * w + ev),
                    sphere_ring(leg.paw, 7.2 * w + ev),
                    sphere_ring(leg.foot, 7.0 * w + ev),
                ]
            };
            fill_ring_chains(canvas, coat.fur, &[mk(1.3 * w)]);
            fill_ring_chains(canvas, tan_col, &[mk(0.0)]);
            let others: Vec<u8> = [PART_BODY, 1, 2, 3, 4]
                .into_iter()
                .filter(|&p| p != idx as u8 + 1)
                .collect();
            occlude_over(canvas, &[q], &others);
        }
    };

    let paint_marks = |canvas: &mut Canvas2D| {
        if cfg.marks.is_empty() {
            return;
        }
        let ha = rig.head_axes;
        let qx = Vec3::new(ha.x.x * sk[0], ha.x.y * sk[0], ha.x.z * sk[0]);
        let qy = Vec3::new(ha.y.x * sk[1], ha.y.y * sk[1], ha.y.z * sk[1]);
        let qz = Vec3::new(ha.z.x * sk[2], ha.z.y * sk[2], ha.z.z * sk[2]);
        let l_raw = [
            qx.dot(view) / qx.dot(qx).max(1e-9),
            qy.dot(view) / qy.dot(qy).max(1e-9),
            qz.dot(view) / qz.dot(qz).max(1e-9),
        ];
        let p_len = (l_raw[0] * l_raw[0] + l_raw[1] * l_raw[1] + l_raw[2] * l_raw[2])
            .sqrt()
            .max(1e-9);
        let ea = [l_raw[0] / p_len, l_raw[1] / p_len, l_raw[2] / p_len];

        let mut pb = PathBuilder::new();
        let mut occ_pts = Vec::new();
        for &(aq, dq, rad) in cfg.marks {
            let sides: &[f64] = if aq != 0.0 { &[1.0, -1.0] } else { &[1.0] };
            for &nv in sides {
                let g = [nv * aq.sin() * dq.cos(), dq.sin(), aq.cos() * dq.cos()];
                let gl = (g[0] * g[0] + g[1] * g[1] + g[2] * g[2]).sqrt().max(1e-9);
                let ia = [g[0] / gl, g[1] / gl, g[2] / gl];
                let za = if ia[1].abs() < 0.9 {
                    [0.0, 1.0, 0.0]
                } else {
                    [1.0, 0.0, 0.0]
                };
                let cross3 = |a: [f64; 3], b: [f64; 3]| {
                    [
                        a[1] * b[2] - a[2] * b[1],
                        a[2] * b[0] - a[0] * b[2],
                        a[0] * b[1] - a[1] * b[0],
                    ]
                };
                let mut na = cross3(ia, za);
                let nl = (na[0] * na[0] + na[1] * na[1] + na[2] * na[2]).sqrt().max(1e-9);
                na = [na[0] / nl, na[1] / nl, na[2] / nl];
                let va = cross3(ia, na);
                let (wa, jq_s) = (rad.cos(), rad.sin());
                let mut vq = ia[0] * ea[0] + ia[1] * ea[1] + ia[2] * ea[2] > 0.0;
                let mut pts = Vec::with_capacity(28);
                for oq in 0..28 {
                    let ang = oq as f64 / 28.0 * TAU;
                    let xa = ang.sin() * jq_s;
                    let sq = ang.cos() * jq_s;
                    let mut fa = [
                        ia[0] * wa + na[0] * sq + va[0] * xa,
                        ia[1] * wa + na[1] * sq + va[1] * xa,
                        ia[2] * wa + na[2] * sq + va[2] * xa,
                    ];
                    let pa = fa[0] * ea[0] + fa[1] * ea[1] + fa[2] * ea[2];
                    if pa > 0.0 {
                        vq = true;
                    } else {
                        fa = [fa[0] - pa * ea[0], fa[1] - pa * ea[1], fa[2] - pa * ea[2]];
                        let mq = (fa[0] * fa[0] + fa[1] * fa[1] + fa[2] * fa[2]).sqrt().max(1e-9);
                        fa = [fa[0] / mq * 1.05, fa[1] / mq * 1.05, fa[2] / mq * 1.05];
                    }
                    let mut pr = project(Vec3::new(
                        rig.head.x + qx.x * fa[0] + qy.x * fa[1] + qz.x * fa[2],
                        rig.head.y + qx.y * fa[0] + qy.y * fa[1] + qz.y * fa[2],
                        rig.head.z + qx.z * fa[0] + qy.z * fa[1] + qz.z * fa[2],
                    ));
                    if oq % 4 == 0 {
                        pr.depth += 1.5;
                        occ_pts.push(pr);
                    }
                    pts.push(pr);
                }
                if vq && pts.len() == 28 {
                    let hq = pts[27];
                    pb.move_to(((hq.x + pts[0].x) * 0.5) as f32, ((hq.y + pts[0].y) * 0.5) as f32);
                    for i in 0..28 {
                        let nxt = pts[(i + 1) % 28];
                        pb.quad_to(
                            pts[i].x as f32,
                            pts[i].y as f32,
                            ((pts[i].x + nxt.x) * 0.5) as f32,
                            ((pts[i].y + nxt.y) * 0.5) as f32,
                        );
                    }
                    pb.close();
                }
            }
        }
        if let Some(path) = pb.finish() {
            canvas.fill_rgb(&path, tan_col, 1.0);
        }
        occlude_over(canvas, &occ_pts, &all_non_head);
    };

    let tail_tip = rig.tail[rig.spec.dim.tail_n];
    let tail_in_front =
        tail_tip.z * cos_e() + tail_tip.y * sin_e() > rig.head.z * cos_e() + rig.head.y * sin_e();
    if !tail_in_front {
        paint_tail_tip(canvas);
        paint_pug_swirl(canvas, false);
    }

    // Ears sorted back-to-front
    let mut ears: Vec<(Vec<AnimalEarSlice>, f64)> = [1.0_f64, -1.0_f64]
        .iter()
        .map(|&side| {
            let ear_p = if side > 0.0 { pose.ear_l } else { pose.ear_r };
            let slices = dog_ear_slices(
                cfg,
                side,
                ear_p,
                pose.extra.dog_ear_g,
                pose.extra.dog_ear_floor,
                hi,
            );
            let half = (slices.len() >> 1) + 1;
            let (mut qx, mut qy, mut qz) = (0.0, 0.0, 0.0);
            for sl in slices.iter().take(half) {
                qx += sl.x / sk[0];
                qy += sl.y / sk[1];
                qz += sl.z / sk[2];
            }
            let ha = rig.head_axes;
            let v = Vec3::new(
                ha.x.x * qx + ha.y.x * qy + ha.z.x * qz,
                ha.x.y * qx + ha.y.y * qy + ha.z.y * qz,
                ha.x.z * qx + ha.y.z * qy + ha.z.z * qz,
            );
            let f_dot = v.dot(view) / cfg.head / (qx * qx + qy * qy + qz * qz).sqrt().max(1e-9);
            (slices, f_dot)
        })
        .collect();
    ears.sort_by(|a, b| a.1.total_cmp(&b.1));

    let paint_ear = |canvas: &mut Canvas2D, slices: &[AnimalEarSlice]| {
        if let Some(ear_col) = coat.ear {
            let rings: Vec<SupportRing> = slices.iter().map(|&s| ear_slice_ring(s, 0.6)).collect();
            fill_ring_chains(canvas, ear_col, &[rings]);
        }
    };
    let occlude_ear = |canvas: &mut Canvas2D, slices: &[AnimalEarSlice]| {
        if coat.ear.is_none() {
            return;
        }
        let hz = rig.head_axes.z;
        let mut pts = Vec::new();
        for (qi, sl) in slices.iter().enumerate() {
            if qi % 2 == 0 {
                for y in [-0.75_f64, 0.0, 0.75] {
                    let mut p = project(rig.hp(sl.x, sl.y, sl.z).add_scaled(hz, sl.th * y));
                    p.depth += 2.0;
                    pts.push(p);
                }
            }
        }
        occlude_over(canvas, &pts, &all_non_head);
    };

    let rq = rig.head_axes.z.dot(view) / cfg.head;
    let jaw_opt = if open > 0.02 {
        Some(dog_jaw_blobs(cfg, open))
    } else {
        None
    };
    let tw = if jaw_opt.is_some() {
        dog_tongue_weight(pose, open)
    } else {
        0.0
    };

    let paint_snout = |canvas: &mut Canvas2D| {
        let mut layers: Vec<(Rgb, Vec<HeadBlob>, f64)> = Vec::new();
        if let Some(jb) = jaw_opt {
            layers.push((tan_col, jb.to_vec(), 0.7));
            layers.push((coat.mouth, dog_mouth_cavity_blobs(cfg, open).to_vec(), 0.2));
            if tw > 0.02 {
                layers.push((tongue_col, dog_tongue_blobs(cfg, open, tw).to_vec(), 0.2));
            }
        }
        layers.push((tan_col, cfg.upper[1..].to_vec(), 0.7));
        layers.push((nose_col, vec![cfg.nose], 0.2));
        if rq < -0.1 {
            let nose_l = layers.pop().unwrap();
            let tongue_l = if layers.len() >= 3 && layers[2].0 == tongue_col {
                Some(layers.remove(2))
            } else {
                None
            };
            if let Some(tl) = tongue_l {
                layers.insert(0, tl);
            }
            layers.insert(0, nose_l);
        }
        if cfg.socks.is_some() {
            let mut fur_chains = vec![cfg.upper[1..].iter().map(|&b| blob_ring(b, 2.2)).collect()];
            if let Some(jb) = jaw_opt {
                fur_chains.push(jb.iter().map(|&b| blob_ring(b, 2.2)).collect());
            }
            fill_ring_chains(canvas, coat.fur, &fur_chains);
        }
        for (col, blobs, pad) in layers {
            let chain: Vec<SupportRing> = blobs.iter().map(|&b| blob_ring(b, pad)).collect();
            fill_ring_chains(canvas, col, &[chain]);
        }
    };

    let occlude_snout = |canvas: &mut Canvas2D| {
        let mut pts = Vec::new();
        for b in cfg.upper[1..].iter().chain(std::iter::once(&cfg.nose)) {
            let mut p = project(rig.hp(b.x, b.y, b.z));
            p.depth += b.r[2] * 0.6;
            pts.push(p);
        }
        occlude_over(canvas, &pts, &all_non_head);
    };

    let paint_pug_mask_cover = |canvas: &mut Canvas2D| {
        if cfg.mask && rq < 0.3 {
            let sc = lerp(0.05, 1.0, smoothstep(-0.3, 0.12, -rq));
            fill_ring_chains(canvas, coat.fur, &[vec![skull_ring(0.0, sc)]]);
        }
    };

    if rq < 0.0 {
        paint_snout(canvas);
        if cfg.mask {
            paint_pug_mask_cover(canvas);
        } else {
            skull_cover(canvas, rq);
        }
    }
    for (slices, f_dot) in &ears {
        if *f_dot < jq {
            paint_ear(canvas, slices);
            occlude_ear(canvas, slices);
            skull_cover(canvas, *f_dot);
        }
    }
    paint_socks(canvas);
    paint_marks(canvas);
    if rq >= 0.0 {
        paint_snout(canvas);
        paint_pug_mask_cover(canvas);
    }
    occlude_snout(canvas);
    for (slices, f_dot) in &ears {
        if *f_dot >= jq {
            if coat.ear == coat.tan {
                let rings: Vec<SupportRing> = slices.iter().map(|&s| ear_slice_ring(s, 2.4)).collect();
                fill_ring_chains(canvas, coat.fur, &[rings]);
            }
            paint_ear(canvas, slices);
            occlude_ear(canvas, slices);
        }
    }
    if tail_in_front {
        paint_tail_tip(canvas);
        paint_pug_swirl(canvas, true);
    }
}

// ============================================================================
// Hamster custom painter & face (05_hamster.js gV & uV)
// ============================================================================

fn hamster_mask_loop() -> &'static [Vec3] {
    static LOOP: OnceLock<Vec<Vec3>> = OnceLock::new();
    LOOP.get_or_init(|| {
        let norm3 = |a: [f64; 3]| {
            let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
            [a[0] / l, a[1] / l, a[2] / l]
        };
        let dot3 = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let cones = [
            (norm3([0.62, -0.5, 0.62]), 0.79),
            (norm3([-0.62, -0.5, 0.62]), 0.79),
            (norm3([0.0, -0.6, 1.0]), 0.82),
        ];
        let n = norm3([0.0, -0.62, 1.0]);
        let y = [1.0, 0.0, 0.0];
        let s = [0.0, n[2], -n[1]];
        let dir = |l: f64, q: f64| -> [f64; 3] {
            let (cl, sl, cq, sq) = (l.cos(), l.sin(), q.cos(), q.sin());
            [
                n[0] * cq + (y[0] * cl + s[0] * sl) * sq,
                n[1] * cq + (y[1] * cl + s[1] * sl) * sq,
                n[2] * cq + (y[2] * cl + s[2] * sl) * sq,
            ]
        };
        let mut d = vec![0.0; 64];
        for l in 0..64 {
            let mut q = 1.6_f64;
            while q > 0.1 && !cones.iter().any(|&(v, r)| dot3(dir(l as f64 / 64.0 * TAU, q), v) > r) {
                q -= 0.005;
            }
            d[l] = q;
        }
        for _ in 0..5 {
            let prev = d.clone();
            for v in 0..64 {
                d[v] = (prev[(v + 63) % 64] + 2.0 * prev[v] + prev[(v + 1) % 64]) * 0.25;
            }
        }
        d.into_iter()
            .enumerate()
            .map(|(q, l)| {
                let v = dir(q as f64 / 64.0 * TAU, l);
                Vec3::new(v[0], v[1], v[2])
            })
            .collect()
    })
}

fn paint_hamster(
    canvas: &mut Canvas2D,
    ws: &RigWorkspace,
    rig: &SolvedRig,
    pose: &CatPose,
    coat: &CoatSpec,
) {
    let cream = coat.cream.unwrap_or(COLOR_WHITE);
    let pink = coat.pink.unwrap_or(coat.mouth);
    let t = rig.head_axes;
    let sk = rig.spec.dim.skull;
    let q_head = project(rig.head).depth;
    let spine_dir = rig.chest.sub(rig.pelvis).normalize(Vec3::new(0.0, 1.0, 0.0));
    let back = rig.back;
    let side_v = back.cross(spine_dir);
    let half_len = rig.chest.sub(rig.pelvis).len() * 0.5;
    let w = HAM_BODY_R + 1.5;
    let up = rig.up;
    let scale_v = |v: Vec3, s: f64| Vec3::new(v.x * s, v.y * s, v.z * s);
    let body_ep = EllipsoidProj::new(
        rig.pelvis.lerp(rig.chest, 0.5),
        [scale_v(side_v, w), scale_v(back, w), scale_v(spine_dir, half_len + w)],
    );

    struct HamLegDraw {
        front: bool,
        jq: Proj2,
        ya: Proj2,
        xa: Proj2,
        oq: EllipsoidProj,
        sq: f64,
        depth: f64,
        over_body: f64,
        over_head: f64,
    }
    impl HamLegDraw {
        fn draw_fur(&self, canvas: &mut Canvas2D, fur: Rgb, uq: f64) {
            if uq <= 0.0 || self.sq <= 0.0 {
                return;
            }
            let mut pb = PathBuilder::new();
            if self.front {
                add_capsule_2d(&mut pb, self.jq, 5.0 * self.sq * uq, self.ya, 4.6 * self.sq * uq);
            } else {
                add_capsule_2d(&mut pb, self.jq, 8.2 * uq, self.ya, 5.0 * uq);
            }
            if let Some(p) = pb.finish() {
                canvas.fill_rgb(&p, fur, 1.0);
            }
        }
        fn draw_paw(&self, canvas: &mut Canvas2D, pink: Rgb, uq: f64) {
            if uq <= 0.0 {
                return;
            }
            let pts: Vec<(f64, f64)> = (0..20)
                .map(|j| {
                    let r = self.oq.rim(j as f64 / 20.0 * TAU);
                    (self.xa.x + (r.0 - self.xa.x) * uq, self.xa.y + (r.1 - self.xa.y) * uq)
                })
                .collect();
            let mut pb = PathBuilder::new();
            add_poly(&mut pb, &pts);
            if let Some(p) = pb.finish() {
                canvas.fill_rgb(&p, pink, 1.0);
            }
        }
    }

    let mut legs_draw: Vec<HamLegDraw> = rig
        .legs
        .iter()
        .map(|leg| {
            let jq = project(if leg.front {
                leg.hip.lerp(rig.chest, 0.22)
            } else {
                leg.knee
            });
            let ya = project(leg.paw);
            let vq = leg.dir;
            let hq = Vec3::new(0.0, 1.0, 0.0)
                .cross(vq)
                .normalize(Vec3::new(1.0, 0.0, 0.0));
            let oq = EllipsoidProj::new(
                leg.foot,
                [scale_v(hq, 5.4), scale_v(vq.cross(hq), 4.8), scale_v(vq, 7.2)],
            );
            let xa = project(leg.foot);
            let sq = if leg.front {
                smoothstep(12.0, 26.0, leg.paw.y - pose.root.y)
            } else {
                1.0
            };
            let fa = smoothstep(-7.0, -1.0, oq.depth - body_ep.depth);
            let pa = fa.min(smoothstep(3.0, 9.0, oq.depth - q_head));
            HamLegDraw {
                front: leg.front,
                jq,
                ya,
                xa,
                depth: oq.depth,
                oq,
                sq,
                over_body: fa,
                over_head: pa,
            }
        })
        .collect();
    legs_draw.sort_by(|a, b| a.depth.total_cmp(&b.depth));

    let cheek = hamster_cheek_blob(pose);
    let head_ep = EllipsoidProj::new(
        rig.head,
        [
            scale_v(t.x, sk[0] * 1.14),
            scale_v(t.y, sk[1] * 1.06),
            scale_v(t.z, sk[2] * 1.05),
        ],
    );
    let draw_head_mask = |canvas: &mut Canvas2D, va: f64| {
        if va <= 0.0 {
            return;
        }
        let mut pb = PathBuilder::new();
        add_head_lump(&mut pb, rig, 0.0, 0.0, 0.0, sk[0] * va, sk[1] * va, sk[2] * va);
        add_paired_cheek_hull(&mut pb, rig, cheek, va, false);
        if let Some(head_path) = pb.finish() {
            canvas.save();
            canvas.fill_rgb(&head_path, coat.fur, 1.0);
            canvas.set_clip_path(&head_path);
            fill_mask_loop(canvas, &head_ep, hamster_mask_loop(), cream);
            canvas.restore();
        }
    };

    let na = smoothstep(-8.0, 0.0, q_head - body_ep.depth);
    for l in &legs_draw {
        l.draw_fur(canvas, coat.fur, if l.over_body < 1.0 { 1.0 } else { 0.0 });
    }
    for l in &legs_draw {
        l.draw_paw(canvas, pink, if l.over_body < 1.0 { 1.0 } else { 0.0 });
    }
    if na < 1.0 {
        draw_head_mask(canvas, 1.0);
    }
    fill_ellipsoid_rim(canvas, &body_ep, coat.fur, 28);
    fill_ellipsoid_cap(
        canvas,
        &body_ep,
        Vec3::new(0.0, -1.0, lerp(0.35, 0.1, up)),
        lerp(0.56, 0.42, up),
        cream,
        24,
    );
    for l in &legs_draw {
        l.draw_fur(canvas, coat.fur, if l.over_head < 1.0 { l.over_body } else { 0.0 });
    }
    for l in &legs_draw {
        l.draw_paw(canvas, pink, if l.over_head < 1.0 { l.over_body } else { 0.0 });
    }
    draw_head_mask(canvas, na);

    // Pink inner ears
    for side in [1.0_f64, -1.0_f64] {
        let ear_p = if side > 0.0 { pose.ear_l } else { pose.ear_r };
        let m = hamster_ear_meta(side, ear_p);
        let (ca, sa) = (m.a.cos(), m.a.sin());
        let (cb, sb) = (m.b.cos(), m.b.sin());
        let rot = |px: f64, py: f64, pz: f64| -> Vec3 {
            let uq = py * ca - pz * sa;
            let yv = py * sa + pz * ca;
            let j = px * cb - uq * sb;
            let xa = px * sb + uq * cb;
            Vec3::new(
                t.x.x * j + t.y.x * xa + t.z.x * yv,
                t.x.y * j + t.y.y * xa + t.z.y * yv,
                t.x.z * j + t.y.z * xa + t.z.z * yv,
            )
        };
        let ear_ep = EllipsoidProj::new(
            rig.hp(m.x, m.y, m.z),
            [rot(m.r, 0.0, 0.0), rot(0.0, m.r, 0.0), rot(0.0, 0.0, m.r)],
        );
        let tip = project(if side > 0.0 { rig.ear_l.tip } else { rig.ear_r.tip });
        let fa = smoothstep(
            2.0,
            7.0,
            tip.depth + m.r
                - ws.depth_at(
                    tip.x,
                    tip.y,
                    (1 << PART_EAR_L) | (1 << PART_EAR_R) | (1 << PART_SKULL),
                ),
        ) * smoothstep(-16.0, -9.0, ear_ep.depth - q_head);
        if fa > 0.0 {
            fill_ellipsoid_cap(
                canvas,
                &ear_ep,
                Vec3::new(side * 0.6, 0.05, 1.0),
                lerp(1.0, 0.72, fa),
                pink,
                16,
            );
        }
    }

    for l in &legs_draw {
        l.draw_fur(canvas, coat.fur, l.over_head.powi(4));
    }
    for l in &legs_draw {
        l.draw_paw(canvas, pink, l.over_head);
    }
}

fn draw_hamster_face(
    canvas: &mut Canvas2D,
    ws: &RigWorkspace,
    rig: &SolvedRig,
    pose: &CatPose,
    coat: &CoatSpec,
) {
    let open = clamp(pose.mouth.open, 0.0, 1.15);
    let nose_t = pose.extra.ham_nose;
    let decal = SkullDecal::new(rig, ws, 0.0, -0.2, 0.4);
    let q = smoothstep(0.05, 0.22, decal.eval(0.0, 0.0).f) as f32;
    if q <= 0.0 {
        return;
    }
    let fill_decal = |canvas: &mut Canvas2D, pts: &[(f64, f64)], col: Rgb| {
        let ok: Vec<(f64, f64)> = pts
            .iter()
            .map(|&(x, y)| decal.eval(x, y))
            .filter(|p| p.ok)
            .map(|p| (p.u, p.v))
            .collect();
        if ok.len() < 3 {
            return;
        }
        let mut pb = PathBuilder::new();
        add_poly(&mut pb, &ok);
        if let Some(p) = pb.finish() {
            canvas.fill_rgb(&p, col, q);
        }
    };
    if open > 0.03 {
        let r = lerp(2.0, 6.0, open.min(1.0).sqrt());
        let g = 10.5 * open;
        let c = -3.2;
        let mouth_pts: Vec<(f64, f64)> = (0..24)
            .map(|i| {
                let ea = i as f64 / 24.0 * TAU;
                let z = ea.sin();
                (
                    ea.cos() * r * if z > 0.0 { 1.0 } else { 1.0 - 0.12 * z * z },
                    c + z * if z > 0.0 { 1.6 } else { g },
                )
            })
            .collect();
        fill_decal(canvas, &mouth_pts, coat.mouth);
        let w = 3.4 * (open * 1.5).min(1.0);
        fill_decal(
            canvas,
            &[(-2.3, c + 1.4), (2.3, c + 1.4), (2.0, c - w), (-2.0, c - w)],
            COLOR_WHITE,
        );
    }
    let nose_pts: Vec<(f64, f64)> = (0..16)
        .map(|i| {
            let c = i as f64 / 16.0 * TAU;
            let w = c.sin();
            (
                c.cos() * (2.7 + 0.25 * nose_t) * if w < 0.0 { 1.0 + 0.45 * w } else { 1.0 },
                0.7 * nose_t + w * if w > 0.0 { 1.5 } else { 2.1 },
            )
        })
        .collect();
    fill_decal(canvas, &nose_pts, coat.nose.unwrap_or(coat.mouth));
}

// ============================================================================
// Rabbit custom painter & face (06_rabbit.js _A & SA)
// ============================================================================

fn rabbit_mask_loop() -> &'static [Vec3] {
    static LOOP: OnceLock<Vec<Vec3>> = OnceLock::new();
    LOOP.get_or_init(|| {
        let norm3 = |a: [f64; 3]| {
            let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
            [a[0] / l, a[1] / l, a[2] / l]
        };
        let dot3 = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let cones = [
            (norm3([0.3, -0.52, 0.85]), 0.86),
            (norm3([-0.3, -0.52, 0.85]), 0.86),
        ];
        let q = norm3([0.0, -0.55, 0.9]);
        let v = [1.0, 0.0, 0.0];
        let r = [0.0, q[2], -q[1]];
        let dir = |c: f64, w: f64| -> [f64; 3] {
            let (cc, sc, cw, sw) = (c.cos(), c.sin(), w.cos(), w.sin());
            [
                q[0] * cw + (v[0] * cc + r[0] * sc) * sw,
                q[1] * cw + (v[1] * cc + r[1] * sc) * sw,
                q[2] * cw + (v[2] * cc + r[2] * sc) * sw,
            ]
        };
        let mut t = vec![0.0; 64];
        for c in 0..64 {
            let mut w = 1.6_f64;
            while w > 0.1 && !cones.iter().any(|&(l, p)| dot3(dir(c as f64 / 64.0 * TAU, w), l) > p) {
                w -= 0.005;
            }
            t[c] = w;
        }
        for _ in 0..6 {
            let prev = t.clone();
            for l in 0..64 {
                t[l] = (prev[(l + 63) % 64] + 2.0 * prev[l] + prev[(l + 1) % 64]) * 0.25;
            }
        }
        t.into_iter()
            .enumerate()
            .map(|(w, c)| {
                let l = dir(w as f64 / 64.0 * TAU, c);
                Vec3::new(l[0], l[1], l[2])
            })
            .collect()
    })
}

fn paint_rabbit(
    canvas: &mut Canvas2D,
    ws: &RigWorkspace,
    rig: &SolvedRig,
    pose: &CatPose,
    coat: &CoatSpec,
) {
    let light = coat.light.unwrap_or(COLOR_WHITE);
    let pink = coat.pink.unwrap_or(coat.mouth);
    let c = rig.head_axes;
    let sk = rig.spec.dim.skull;
    let l_head = project(rig.head).depth;
    let up = rig.up;
    let spine_dir = rig.chest.sub(rig.pelvis).normalize(Vec3::new(0.0, 1.0, 0.0));
    let back = rig.back;
    let side_v = back.cross(spine_dir);
    let half_len = rig.chest.sub(rig.pelvis).len() * 0.5;
    let rq = 17.5;
    let scale_v = |v: Vec3, s: f64| Vec3::new(v.x * s, v.y * s, v.z * s);
    let body_ep = EllipsoidProj::new(
        rig.pelvis.lerp(rig.chest, 0.55),
        [scale_v(side_v, rq), scale_v(back, rq), scale_v(spine_dir, half_len + rq)],
    );

    let va = 1.0 - smoothstep(0.75, 1.15, pose.extra.rab_tip);
    let wa = va
        * smoothstep(0.5, 0.9, up).max(smoothstep(
            0.3,
            0.6,
            body_ep.q.dot(Vec3::new(0.0, -1.0, 0.35)),
        ));
    if wa > 0.0 {
        fill_ellipsoid_cap(
            canvas,
            &body_ep,
            Vec3::new(0.0, -1.0, 0.35),
            lerp(1.0, 0.5, wa),
            light,
            24,
        );
    }

    struct RabLegDraw {
        front: bool,
        xa: Proj2,
        sq: Proj2,
        fa: Proj2,
        over: f64,
        top: f64,
    }
    impl RabLegDraw {
        fn draw(&self, canvas: &mut Canvas2D, fur: Rgb, qv: f64) {
            if qv <= 0.0 {
                return;
            }
            let mut pb = PathBuilder::new();
            if self.front {
                add_capsule_2d(&mut pb, self.xa, 5.2 * qv, self.sq, 4.8 * qv);
            } else {
                add_capsule_2d(&mut pb, self.xa, 9.5 * qv, self.sq, 5.0 * qv);
            }
            if let Some(p) = pb.finish() {
                canvas.fill_rgb(&p, fur, 1.0);
            }
            let mut pb2 = PathBuilder::new();
            add_capsule_2d(&mut pb2, self.sq, 4.8 * qv, self.fa, 5.0 * qv);
            if let Some(p) = pb2.finish() {
                canvas.fill_rgb(&p, fur, 1.0);
            }
        }
    }

    let legs_draw: Vec<RabLegDraw> = rig
        .legs
        .iter()
        .map(|leg| {
            let xa = project(if leg.front {
                leg.hip.lerp(rig.chest, 0.22)
            } else {
                leg.knee
            });
            let sq = project(leg.paw);
            let fa = project(leg.foot);
            let pa = if leg.front {
                smoothstep(12.0, 24.0, leg.paw.y - pose.root.y)
                    .max(1.0 - smoothstep(0.35, 0.55, up))
            } else {
                1.0
            };
            let mq = va * pa * smoothstep(-16.0, -8.0, fa.depth - body_ep.depth);
            let top = mq.min(smoothstep(6.0, 12.0, fa.depth - l_head));
            RabLegDraw {
                front: leg.front,
                xa,
                sq,
                fa,
                over: mq,
                top,
            }
        })
        .collect();

    for l in &legs_draw {
        l.draw(canvas, coat.fur, l.over);
    }

    let ya = smoothstep(-8.0, 0.0, l_head - body_ep.depth);
    if ya > 0.0 {
        let head_ep = EllipsoidProj::new(
            rig.head,
            [
                scale_v(c.x, sk[0] * 1.08),
                scale_v(c.y, sk[1] * 1.06),
                scale_v(c.z, sk[2] * 1.05),
            ],
        );
        let mut pb = PathBuilder::new();
        add_head_lump(&mut pb, rig, 0.0, 0.0, 0.0, sk[0] * ya, sk[1] * ya, sk[2] * ya);
        add_paired_cheek_hull(&mut pb, rig, RAB_CHEEK, ya, true);
        if let Some(head_path) = pb.finish() {
            canvas.save();
            canvas.fill_rgb(&head_path, coat.fur, 1.0);
            canvas.set_clip_path(&head_path);
            fill_mask_loop(canvas, &head_ep, rabbit_mask_loop(), light);
            canvas.restore();
        }
    }

    // Long rabbit ears with pink inner lining
    struct RabEarDraw {
        depth: f64,
        pink_pairs: Vec<(Proj2, Proj2)>,
        fur_chain: Vec<(Proj2, f64)>,
        face: f64,
    }
    let mut ears_draw: Vec<RabEarDraw> = [1.0_f64, -1.0_f64]
        .iter()
        .map(|&side| {
            let oq = if side > 0.0 { pose.ear_l } else { pose.ear_r };
            let chain = rabbit_ear_chain(side, oq, pose.extra.rab_tip, 12);
            let mut pink_pairs = Vec::new();
            let mut fur_chain = Vec::with_capacity(chain.len());
            let mut face = 0.0_f64;
            for (qv, mq) in chain.iter().enumerate() {
                let (uq, yv) = (mq.a.cos(), mq.a.sin());
                let (j, xa) = (mq.b.cos(), mq.b.sin());
                let ea = rig.hp(mq.x, mq.y, mq.z);
                let ya_v = |nq: f64, zq: f64, aq: f64| -> Vec3 {
                    Vec3::new(
                        c.x.x * nq + c.y.x * zq + c.z.x * aq,
                        c.x.y * nq + c.y.y * zq + c.z.y * aq,
                        c.x.z * nq + c.y.z * zq + c.z.z * aq,
                    )
                };
                let tq = ya_v(j, xa, 0.0);
                let ma = ya_v(xa * yv, -j * yv, uq);
                let ba = 0.5 * side;
                let xq = scale_v(ma, ba.cos())
                    .add_scaled(tq, ba.sin())
                    .normalize(Vec3::new(0.0, 0.0, 1.0));
                let zq = xq.y * sin_e() + xq.z * cos_e();
                fur_chain.push((project(ea), mq.hw * RAB_HEAD));
                if qv > 1 && qv < 12 {
                    let nq = (PI * clamp((qv as f64 - 1.0) / 11.4, 0.0, 1.0))
                        .sin()
                        .max(0.0)
                        .powf(0.7)
                        * 0.56
                        * smoothstep(0.02, 0.4, zq);
                    face = face.max(nq);
                    let z_pt = ea
                        .add_scaled(ma, mq.th * ba.cos())
                        .add_scaled(tq, mq.hw * ba.sin() * 0.7);
                    let lq = scale_v(tq, ba.cos()).add_scaled(ma, -ba.sin());
                    pink_pairs.push((
                        project(z_pt.add_scaled(lq, mq.hw * nq)),
                        project(z_pt.add_scaled(lq, -mq.hw * nq)),
                    ));
                }
            }
            let depth = fur_chain.get(8).map(|p| p.0.depth).unwrap_or(0.0);
            RabEarDraw {
                depth,
                pink_pairs,
                fur_chain,
                face,
            }
        })
        .collect();
    ears_draw.sort_by(|a, b| a.depth.total_cmp(&b.depth));

    for (oi, ear) in ears_draw.iter().enumerate() {
        if oi > 0 && ears_draw[0].face >= 0.05 {
            let fa = |i: usize| {
                ear.fur_chain[i].1 * smoothstep(-12.0, -4.0, ear.fur_chain[i].0.depth - l_head)
            };
            for pa in 3..12 {
                let r0 = fa(pa);
                let r1 = fa(pa + 1);
                if r0 > 0.0 && r1 > 0.0 {
                    let mut pb = PathBuilder::new();
                    add_capsule_2d(&mut pb, ear.fur_chain[pa].0, r0, ear.fur_chain[pa + 1].0, r1);
                    if let Some(p) = pb.finish() {
                        canvas.fill_rgb(&p, coat.fur, 1.0);
                    }
                }
            }
        }
        if ear.face < 0.05 || ear.pink_pairs.is_empty() {
            continue;
        }
        let mut ring: Vec<Proj2> = ear.pink_pairs.iter().map(|p| p.0).collect();
        ring.extend(ear.pink_pairs.iter().rev().map(|p| p.1));
        let sq = ring.len();
        let mut pb = PathBuilder::new();
        pb.move_to(
            ((ring[sq - 1].x + ring[0].x) * 0.5) as f32,
            ((ring[sq - 1].y + ring[0].y) * 0.5) as f32,
        );
        for (pa, &pt) in ring.iter().enumerate() {
            let nxt = ring[(pa + 1) % sq];
            pb.quad_to(
                pt.x as f32,
                pt.y as f32,
                ((pt.x + nxt.x) * 0.5) as f32,
                ((pt.y + nxt.y) * 0.5) as f32,
            );
        }
        pb.close();
        if let Some(p) = pb.finish() {
            canvas.fill_rgb(&p, pink, 1.0);
        }
    }

    for l in &legs_draw {
        l.draw(canvas, coat.fur, l.top);
    }

    // Cotton-ball tail puff
    if let Some(&tail_end) = rig.tail.last() {
        let oq = project(tail_end);
        let xa = smoothstep(0.0, 5.0, oq.depth + 11.0 - ws.depth_at(oq.x, oq.y, 1 << PART_TAIL))
            * smoothstep(-17.5, -14.0, oq.depth - project(rig.pelvis).depth);
        if xa > 0.0 {
            if let Some(cp) = circle_path(oq.x, oq.y, 5.0 * xa) {
                canvas.fill_rgb(&cp, light, 1.0);
            }
        }
    }
}

fn draw_rabbit_face(
    canvas: &mut Canvas2D,
    ws: &RigWorkspace,
    rig: &SolvedRig,
    pose: &CatPose,
    coat: &CoatSpec,
) {
    let q = pose.extra.rab_nose;
    let decal = SkullDecal::new(rig, ws, 0.0, -0.17, 0.4);
    let r = smoothstep(0.05, 0.22, decal.eval(0.0, 0.0).f) as f32;
    if r <= 0.0 {
        return;
    }
    let pts: Vec<(f64, f64)> = (0..16)
        .map(|w| {
            let l = w as f64 / 16.0 * TAU;
            let p = l.sin();
            decal.eval(
                l.cos() * (2.8 + 0.3 * q) * if p < 0.0 { 1.0 + 0.6 * p } else { 1.0 },
                0.6 * q + p * if p > 0.0 { 1.4 } else { 2.3 },
            )
        })
        .filter(|pt| pt.ok)
        .map(|pt| (pt.u, pt.v))
        .collect();
    if pts.len() > 2 {
        let mut pb = PathBuilder::new();
        add_poly(&mut pb, &pts);
        if let Some(p) = pb.finish() {
            canvas.fill_rgb(&p, coat.nose.unwrap_or(coat.mouth), r);
        }
    }
}

// ============================================================================
// Public dispatch hooks called from `cat_painter.rs`
// ============================================================================

pub fn paint_animal_markings(
    canvas: &mut Canvas2D,
    ws: &RigWorkspace,
    rig: &SolvedRig,
    pose: &CatPose,
    coat: &CoatSpec,
    hi: bool,
) {
    match rig.spec.id {
        AnimalId::Cat => {}
        AnimalId::Dog | AnimalId::Pug | AnimalId::Dachshund => {
            if let Some(cfg) = dog_cfg(rig.spec.id) {
                paint_dog_family(canvas, ws, rig, pose, coat, cfg, hi);
            }
        }
        AnimalId::Hamster => paint_hamster(canvas, ws, rig, pose, coat),
        AnimalId::Rabbit => paint_rabbit(canvas, ws, rig, pose, coat),
    }
}

pub fn draw_animal_face(
    canvas: &mut Canvas2D,
    ws: &RigWorkspace,
    rig: &SolvedRig,
    pose: &CatPose,
    coat: &CoatSpec,
) {
    match rig.spec.id {
        AnimalId::Hamster => draw_hamster_face(canvas, ws, rig, pose, coat),
        AnimalId::Rabbit => draw_rabbit_face(canvas, ws, rig, pose, coat),
        _ => {}
    }
}
