//! Per-animal geometry, pose adaptation, and clip overrides ported verbatim from
//! `Resources/cat.js` (`dog.js`, `hamster.js`, `rabbit.js`).

use std::f64::consts::PI;
use std::sync::OnceLock;

use super::clips::{
    ClipId, PoseSeq, WALK_STRIDE, apply_scream, eval_clip, meow_at, pose_idle, pose_roll,
    pose_sit, pose_sleep, stretch_at,
};
use super::coats::{AnimalId, AnimalSpec};
use super::math::{DEG, TAU, Vec3, bump, clamp, cos_tau, frac, lerp, sin_tau, smoothstep, win};
use super::pose::{ALL_LEGS, CatPose, EarPose, LegId, PoseGroup};
use super::rig::SolvedRig;

#[derive(Debug, Clone, Copy)]
pub struct HeadBlob {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub r: [f64; 3],
}

impl HeadBlob {
    pub const fn new(x: f64, y: f64, z: f64, rx: f64, ry: f64, rz: f64) -> Self {
        Self {
            x,
            y,
            z,
            r: [rx, ry, rz],
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct BodyLump {
    pub p: Vec3,
    pub r: f64,
    pub free: bool,
}

#[derive(Debug, Clone, Copy)]
pub struct AnimalEarSlice {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub hw: f64,
    pub hh: f64,
    pub th: f64,
    pub a: f64,
    pub b: f64,
}

// ============================================================================
// Dog / Pug / Dachshund static configuration (matching 04_dog.js)
// ============================================================================

#[derive(Debug, Clone, Copy)]
pub struct DogEarCfg {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub len: f64,
    pub flare: f64,
    pub thick: [f64; 5],
    pub wide: [f64; 5],
}

#[derive(Debug, Clone, Copy)]
pub struct DogJawCfg {
    pub hy: f64,
    pub hz: f64,
    pub y: f64,
    pub z: f64,
    pub r: f64,
    pub lip: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct DogCfg {
    pub head: f64,
    pub sk: [f64; 3],
    pub ear: DogEarCfg,
    pub upper: [HeadBlob; 3],
    pub nose: HeadBlob,
    pub corner: HeadBlob,
    pub lip: HeadBlob,
    pub jaw: DogJawCfg,
    pub marks: &'static [(f64, f64, f64)],
    pub sickle: f64,
    pub tip: bool,
    pub low: f64,
    pub long: f64,
    pub swirl: Option<usize>,
    pub socks: Option<f64>,
    pub mask: bool,
}

pub const DOG_CFG: DogCfg = DogCfg {
    head: 0.88,
    sk: [25.2, 21.3, 21.0],
    ear: DogEarCfg {
        x: 18.6,
        y: 12.6,
        z: -3.0,
        len: 27.5,
        flare: 0.16,
        thick: [2.6, 3.5, 4.1, 3.9, 3.0],
        wide: [6.6, 8.4, 9.0, 8.5, 5.4],
    },
    upper: [
        HeadBlob::new(0.0, -6.8, 11.0, 13.0, 8.4, 9.0),
        HeadBlob::new(0.0, -7.2, 20.5, 10.6, 7.6, 8.0),
        HeadBlob::new(0.0, -7.4, 27.8, 8.8, 6.4, 6.4),
    ],
    nose: HeadBlob::new(0.0, -3.6, 32.2, 4.4, 3.4, 3.1),
    corner: HeadBlob::new(0.0, -9.2, 18.0, 5.4, 1.6, 2.6),
    lip: HeadBlob::new(0.0, -9.6, 27.0, 6.9, 2.8, 5.0),
    jaw: DogJawCfg {
        hy: -8.5,
        hz: 11.0,
        y: -2.0,
        z: 14.0,
        r: 7.4,
        lip: 5.6,
    },
    marks: &[],
    sickle: 0.45,
    tip: true,
    low: 0.0,
    long: 0.0,
    swirl: None,
    socks: None,
    mask: false,
};

pub const PUG_CFG: DogCfg = DogCfg {
    head: 0.95,
    sk: [27.0, 20.8, 19.6],
    ear: DogEarCfg {
        x: 20.0,
        y: 14.6,
        z: -1.0,
        len: 14.0,
        flare: 0.45,
        thick: [2.4, 3.0, 3.2, 3.0, 2.4],
        wide: [6.0, 7.0, 6.6, 5.4, 3.2],
    },
    upper: [
        HeadBlob::new(0.0, -5.8, 9.0, 13.6, 9.0, 8.5),
        HeadBlob::new(0.0, -6.8, 11.8, 15.4, 9.4, 8.6),
        HeadBlob::new(0.0, -7.0, 19.6, 11.4, 8.0, 6.2),
    ],
    nose: HeadBlob::new(0.0, -1.6, 24.8, 4.4, 3.0, 2.4),
    corner: HeadBlob::new(0.0, -9.6, 13.0, 6.0, 1.6, 2.6),
    lip: HeadBlob::new(0.0, -9.8, 18.8, 8.4, 2.6, 5.0),
    jaw: DogJawCfg {
        hy: -9.0,
        hz: 6.0,
        y: -2.0,
        z: 12.4,
        r: 8.8,
        lip: 6.8,
    },
    marks: &[],
    sickle: 0.0,
    tip: false,
    low: 3.0,
    long: 0.0,
    swirl: Some(2),
    socks: None,
    mask: true,
};

pub const DACHSHUND_CFG: DogCfg = DogCfg {
    head: 0.8,
    sk: [22.2, 19.4, 21.6],
    ear: DogEarCfg {
        x: 17.0,
        y: 11.4,
        z: -4.0,
        len: 31.0,
        flare: 0.12,
        thick: [2.6, 3.4, 4.0, 3.8, 3.0],
        wide: [6.0, 7.6, 9.0, 9.0, 6.0],
    },
    upper: [
        HeadBlob::new(0.0, -5.8, 11.0, 11.0, 8.0, 9.0),
        HeadBlob::new(0.0, -6.8, 25.0, 8.4, 6.6, 9.0),
        HeadBlob::new(0.0, -7.4, 38.0, 6.6, 5.2, 6.0),
    ],
    nose: HeadBlob::new(0.0, -4.4, 42.4, 3.9, 3.1, 2.8),
    corner: HeadBlob::new(0.0, -8.6, 21.0, 4.4, 1.6, 2.6),
    lip: HeadBlob::new(0.0, -9.0, 36.0, 5.4, 2.4, 5.0),
    jaw: DogJawCfg {
        hy: -8.0,
        hz: 12.0,
        y: -2.0,
        z: 22.0,
        r: 5.8,
        lip: 4.3,
    },
    marks: &[(0.34, 0.64, 0.18)],
    sickle: 0.0,
    tip: false,
    low: 10.0,
    long: 8.0,
    swirl: None,
    socks: Some(0.2),
    mask: false,
};

pub fn dog_cfg(animal: AnimalId) -> Option<&'static DogCfg> {
    match animal {
        AnimalId::Dog => Some(&DOG_CFG),
        AnimalId::Pug => Some(&PUG_CFG),
        AnimalId::Dachshund => Some(&DACHSHUND_CFG),
        _ => None,
    }
}

pub fn dog_mouth_open(pose: &CatPose) -> f64 {
    pose.mouth.open.clamp(0.0, 1.1)
}

pub fn dog_tongue_weight(pose: &CatPose, open: f64) -> f64 {
    let l = ((open - 0.12) / 0.3).clamp(0.0, 1.0);
    let q = 1.0 - (pose.fx.meow * 10.0).clamp(0.0, 1.0);
    l * l * (3.0 - 2.0 * l) * q
}

pub fn dog_jaw_blobs(cfg: &DogCfg, open: f64) -> [HeadBlob; 2] {
    let a = 0.95 * open;
    let ca = a.cos();
    let sa = a.sin();
    let p = cfg.jaw;
    [
        cfg.upper[1],
        HeadBlob::new(
            0.0,
            p.hy + p.y * ca - p.z * sa,
            p.hz + p.y * sa + p.z * ca,
            p.r,
            3.5,
            5.0,
        ),
    ]
}

pub fn dog_tongue_blobs(cfg: &DogCfg, open: f64, tw: f64) -> [HeadBlob; 3] {
    let j = dog_jaw_blobs(cfg, open)[1];
    [
        HeadBlob::new(0.0, j.y + 2.2, j.z - 3.0, 4.4, 2.0, 4.0),
        HeadBlob::new(0.0, j.y + 1.4 - 0.6 * tw, j.z + 3.4, 4.5, 1.9, 2.6),
        HeadBlob::new(
            0.0,
            j.y - 1.0 - 5.6 * tw,
            j.z + 3.6 + 1.5 * tw,
            4.1,
            2.6,
            1.7,
        ),
    ]
}

pub fn dog_mouth_cavity_blobs(cfg: &DogCfg, open: f64) -> [HeadBlob; 4] {
    let j = dog_jaw_blobs(cfg, open)[1];
    [
        cfg.corner,
        cfg.lip,
        HeadBlob::new(0.0, j.y + 2.7, j.z + 0.2, cfg.jaw.lip, 1.8, 3.8),
        cfg.corner,
    ]
}

pub fn dog_ear_slices(
    cfg: &DogCfg,
    side: f64,
    ear: EarPose,
    g_vec: [f64; 3],
    floor: f64,
    hi: bool,
) -> Vec<AnimalEarSlice> {
    let tq = if hi { 17 } else { 8 };
    let ma = 20usize;
    let r = cfg.ear;
    let q = cfg.sk;
    let xq = floor - 2.6;
    let zq_sp = 1.5 * ear.splay;
    let nq_pt = 1.1 * ear.pitch;

    let mut dx = g_vec[0] + side * (zq_sp + r.flare);
    let mut dy = g_vec[1] - 0.25;
    let mut dz = clamp(g_vec[2], -0.8, 0.4) - nq_pt;
    let dlen = (dx * dx + dy * dy + dz * dz).sqrt().max(1e-9);
    dx /= dlen;
    dy /= dlen;
    dz /= dlen;

    let mut pts: Vec<[f64; 3]> = Vec::with_capacity(ma + 1);
    let mut nx = side * r.x;
    let mut ny = r.y;
    let mut nz = r.z;
    pts.push([nx, ny, nz]);

    for i in 1..=ma {
        let ov = smoothstep(0.0, 0.45, i as f64 / ma as f64);
        let mut pv = side * 0.5 * (1.0 - ov) + dx * ov;
        let mut rq = -0.8 * (1.0 - ov) + dy * ov;
        let mut bv = dz * ov;
        let mut kv = nx * g_vec[0] + ny * g_vec[1] + nz * g_vec[2] - xq;
        if kv > -3.0 {
            let yv = smoothstep(-3.0, 0.0, kv);
            let nq = (pv * g_vec[0] + rq * g_vec[1] + bv * g_vec[2]).max(0.0) * yv;
            pv += side * 0.35 * yv - nq * g_vec[0];
            rq -= nq * g_vec[1];
            bv -= nq * g_vec[2];
        }
        let plen = (pv * pv + rq * rq + bv * bv).sqrt().max(1e-9);
        let step = r.len / ma as f64 / plen;
        nx += pv * step;
        ny += rq * step;
        nz += bv * step;
        kv = nx * g_vec[0] + ny * g_vec[1] + nz * g_vec[2] - xq;
        if kv > 0.0 {
            nx -= kv * g_vec[0];
            ny -= kv * g_vec[1];
            nz -= kv * g_vec[2];
        }
        let xv = ((nx / (q[0] + 1.6)).powi(2)
            + (ny / (q[1] + 1.6)).powi(2)
            + (nz / (q[2] + 1.6)).powi(2))
        .sqrt();
        if xv < 1.0 && xv > 1e-9 {
            nx /= xv;
            ny /= xv;
            nz /= xv;
        }
        pts.push([nx, ny, nz]);
    }

    for _ in 0..14 {
        let mut prev = pts[0];
        for i in 1..ma {
            let cur = pts[i];
            let nxt = pts[i + 1];
            pts[i] = [
                (prev[0] + 2.0 * cur[0] + nxt[0]) * 0.25,
                (prev[1] + 2.0 * cur[1] + nxt[1]) * 0.25,
                (prev[2] + 2.0 * cur[2] + nxt[2]) * 0.25,
            ];
            prev = cur;
        }
    }

    let mut out = Vec::with_capacity(tq);
    for i in 0..tq {
        let ov = 1.0 - i as f64 / (tq - 1) as f64;
        let pv = ((ov * ma as f64).floor() as usize).min(ma - 1);
        let frac_t = ov * ma as f64 - pv as f64;
        let b0 = pts[pv];
        let b1 = pts[pv + 1];
        let vv = pts[pv.saturating_sub(1)];
        let xv = pts[(pv + 2).min(ma)];
        let mut yv = xv[0] - vv[0];
        let mut nq = xv[1] - vv[1];
        let mut kq = xv[2] - vv[2];
        let hq = (yv * yv + nq * nq + kq * kq).sqrt().max(1e-9);
        yv /= hq;
        nq /= hq;
        kq /= hq;
        let o = ov * 4.0;
        let qi = (o.floor() as usize).min(3);
        let t_s = smoothstep(0.0, 1.0, o - qi as f64);
        let thick = lerp(r.thick[qi], r.thick[qi + 1], t_s);
        let wide = lerp(r.wide[qi], r.wide[qi + 1], t_s);
        out.push(AnimalEarSlice {
            x: b0[0] + (b1[0] - b0[0]) * frac_t,
            y: b0[1] + (b1[1] - b0[1]) * frac_t,
            z: b0[2] + (b1[2] - b0[2]) * frac_t,
            hw: thick,
            hh: 3.6,
            th: wide,
            a: clamp(-kq, -0.96, 0.96).asin(),
            b: yv.atan2(-nq),
        });
    }
    out
}

// ============================================================================
// Hamster constants & geometry (matching 05_hamster.js)
// ============================================================================

pub const HAM_CHEEK_BASE: [f64; 3] = [12.0, 10.0, 11.0];
pub const HAM_CX: f64 = 15.0;
pub const HAM_CY: f64 = -8.5;
pub const HAM_CZ: f64 = 6.0;
pub const HAM_BODY_R: f64 = 18.0;
pub const HAM_EAR_X: f64 = 19.0;
pub const HAM_EAR_Y: f64 = 16.0;
pub const HAM_EAR_R: f64 = 7.2;

pub fn hamster_cheek_blob(pose: &CatPose) -> HeadBlob {
    let ch = pose.extra.ham_cheek;
    HeadBlob::new(
        HAM_CX + 2.5 * ch,
        HAM_CY,
        HAM_CZ,
        HAM_CHEEK_BASE[0] + 3.4 * ch,
        HAM_CHEEK_BASE[1] + 2.6 * ch,
        HAM_CHEEK_BASE[2] + 2.0 * ch,
    )
}

#[derive(Debug, Clone, Copy)]
pub struct HamsterEarMeta {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub a: f64,
    pub b: f64,
    pub r: f64,
}

pub fn hamster_ear_meta(side: f64, ear: EarPose) -> HamsterEarMeta {
    let ha = -clamp(ear.pitch, -0.5, 1.7) * 0.8;
    let d = -0.52 - 0.5 * clamp(ear.splay, -0.6, 1.0);
    let r = HAM_EAR_R;
    let n = HAM_EAR_X - 4.0;
    let y = HAM_EAR_Y - 5.0;
    let s = -2.0;
    let t = r * 0.95 * ha.cos();
    let l = r * 0.95 * ha.sin();
    HamsterEarMeta {
        x: side * (n - t * d.sin()),
        y: y + t * d.cos(),
        z: s + l,
        a: ha,
        b: side * d,
        r,
    }
}

pub fn hamster_ear_slices(side: f64, ear: EarPose) -> Vec<AnimalEarSlice> {
    let m = hamster_ear_meta(side, ear);
    let mut out = Vec::with_capacity(3);
    for i in 0..3 {
        let n = 1.0 - i as f64 * 0.18;
        out.push(AnimalEarSlice {
            x: m.x * n + side * (HAM_EAR_X - 6.0) * (1.0 - n),
            y: m.y * n + (HAM_EAR_Y - 7.0) * (1.0 - n),
            z: m.z * n - 2.0 * (1.0 - n),
            hw: m.r,
            hh: m.r,
            th: m.r,
            a: m.a,
            b: m.b,
        });
    }
    out
}

// ============================================================================
// Rabbit constants & geometry (matching 06_rabbit.js)
// ============================================================================

pub const RAB_HEAD: f64 = 0.84;
pub const RAB_CHEEK: HeadBlob = HeadBlob::new(12.0, -8.0, 8.0, 9.0, 8.5, 9.5);
const RAB_EAR_LEN: f64 = 35.0;
const RAB_EAR_W: f64 = 6.6;
const RAB_EAR_T: f64 = 4.0;
const RAB_EAR_X: f64 = 8.5;
const RAB_EAR_Y: f64 = 12.0;
const RAB_EAR_Z: f64 = -3.0;
const RAB_SPLAY: f64 = 0.2;

pub fn rabbit_ear_chain(side: f64, ear: EarPose, tip: f64, segs: usize) -> Vec<AnimalEarSlice> {
    let mut out = Vec::with_capacity(segs + 1);
    let mut qx = side * RAB_EAR_X;
    let mut qy = RAB_EAR_Y;
    let mut qz = RAB_EAR_Z;
    let step = RAB_EAR_LEN / segs as f64;
    for g in 0..=segs {
        let c = g as f64 / segs as f64;
        let w = -(clamp(ear.pitch, -0.6, 2.4) * lerp(0.8, 1.06, c) + (0.12 + tip) * c * c);
        let l = -(RAB_SPLAY + clamp(ear.splay, -0.7, 2.2) - 0.16 * c) * side;
        let p = 0.62 + 0.38 * ((c / 0.62).min(1.0) * PI * 0.5).sin()
            - 0.5 * clamp((c - 0.62) / 0.38, 0.0, 1.0).powi(2);
        out.push(AnimalEarSlice {
            x: qx,
            y: qy,
            z: qz,
            hw: RAB_EAR_W * p,
            hh: 2.6 + 0.6 * p,
            th: RAB_EAR_T * p,
            a: w,
            b: l,
        });
        qx += -l.sin() * w.cos() * step;
        qy += l.cos() * w.cos() * step;
        qz += w.sin() * step;
    }
    out
}

// ============================================================================
// Unified Rig Hooks (pose adapter, skull chains, body lumps, ear slices)
// ============================================================================

fn dog_gravity_in_head(pose: &CatPose) -> [f64; 3] {
    let mut t = 0.0;
    let mut l = -1.0;
    let mut q = 0.0;
    let apply = |yaw: f64, pitch: f64, roll: f64, t: &mut f64, l: &mut f64, q: &mut f64| {
        let (cy, sy) = (yaw.cos(), yaw.sin());
        let v = *t * cy - *q * sy;
        *q = *t * sy + *q * cy;
        *t = v;
        let (cp, sp) = (pitch.cos(), pitch.sin());
        let v = *l * cp + *q * sp;
        *q = -*l * sp + *q * cp;
        *l = v;
        let (cr, sr) = (roll.cos(), roll.sin());
        let v = *t * cr + *l * sr;
        *l = -*t * sr + *l * cr;
        *t = v;
    };
    apply(
        pose.root.yaw,
        pose.root.pitch,
        pose.root.roll,
        &mut t,
        &mut l,
        &mut q,
    );
    apply(
        pose.head.yaw,
        pose.head.pitch,
        pose.head.roll,
        &mut t,
        &mut l,
        &mut q,
    );
    [t, l, q]
}

/// Adapts a raw controller `CatPose` into the rig-ready pose for `animal` (matching `Eq.pose`).
pub fn adapt_pose_for_rig(animal: AnimalId, pose: &CatPose) -> CatPose {
    match animal {
        AnimalId::Cat => *pose,
        AnimalId::Dog | AnimalId::Pug | AnimalId::Dachshund => {
            let cfg = dog_cfg(animal).unwrap();
            let spec = AnimalSpec::for_animal(animal);
            let mut p = *pose;
            if cfg.low > 0.0 {
                let xa = ((p.pelvis.y - 12.0) / 10.0).clamp(0.0, 1.0);
                let ea = xa * xa * (3.0 - 2.0 * xa);
                p.pelvis.y -= cfg.low * ea;
                p.pelvis.z -= cfg.long * ea;
                p.chest.y -= cfg.low * ea;
                p.chest.z += cfg.long * ea;
                p.head.y -= cfg.low * ea;
                p.head.z += cfg.long * ea;
            }
            let g_vec = dog_gravity_in_head(&p);
            let ma = ((p.tail.lift - 0.2) / 0.5).clamp(0.0, 1.0);
            let sq = if p.root.squash != 0.0 {
                p.root.squash
            } else {
                1.0
            };
            let pv = p.root.pivot_y;
            let nq = 1.0 / sq.sqrt();
            let zq = |mx: f64, av: f64, ov: f64| {
                (mx * nq * p.root.roll.sin() + (av * sq - pv) * p.root.roll.cos())
                    * p.root.pitch.cos()
                    - ov * nq * p.root.pitch.sin()
                    + pv
            };
            let hp_pull = spec.head_pull;
            let sv = (8.0
                - zq(p.pelvis.x, p.pelvis.y, p.pelvis.z)
                    .min(zq(p.chest.x, p.chest.y, p.chest.z)))
            .max(0.0);
            let head_h = zq(
                lerp(p.chest.x, p.head.x, hp_pull),
                lerp(p.chest.y, p.head.y, hp_pull),
                lerp(p.chest.z, p.head.z, hp_pull),
            ) + sv;
            let sk_r = ((g_vec[0] * cfg.sk[0]).powi(2)
                + (g_vec[1] * cfg.sk[1]).powi(2)
                + (g_vec[2] * cfg.sk[2]).powi(2))
            .sqrt()
                * cfg.head;
            let floor = head_h.max(sk_r) / cfg.head;
            p.tail.curl_up += cfg.sickle * ma;
            p.extra.dog_ear_g = g_vec;
            p.extra.dog_ear_floor = floor;
            p
        }
        AnimalId::Hamster => {
            let mut p = *pose;
            let nx = p.head.x - p.chest.x;
            let ny = p.head.y - p.chest.y;
            let nz = p.head.z - p.chest.z;
            let t = p.chest.y - p.pelvis.y;
            p.pelvis.y = 10.5 + 1.0 + 0.36 * p.pelvis.y;
            p.chest.y = p.pelvis.y - 1.0 + 0.62 * t;
            p.pelvis.z *= 0.55;
            p.chest.z *= 0.55;
            p.head.x = p.chest.x + 0.75 * nx;
            p.head.y = p.chest.y + 0.62 * ny;
            p.head.z = p.chest.z + 0.6 * nz + 4.0;
            let v = smoothstep(0.0, 34.0, p.leg_fl.y.min(p.leg_fr.y))
                * smoothstep(28.0, 38.0, p.leg_fl.z.min(p.leg_fr.z));
            p.chest.y += 11.0 * v;
            p.chest.z += 4.0 * v;
            p.head.y += 11.0 * v;
            p.head.z += 3.0 * v;
            if p.leg_bl.y > 0.0 {
                p.leg_bl.y *= 0.5;
            }
            if p.leg_br.y > 0.0 {
                p.leg_br.y *= 0.5;
            }
            let r = p.eyes.open;
            p.eyes.open = if r < 0.42 {
                0.1 * r
            } else {
                lerp(0.042, r.max(0.6), smoothstep(0.42, 0.5, r))
            };
            p.extra.ham_cheek = clamp(
                p.tail
                    .wave
                    .max(p.spinner.alpha * (0.72 + 0.28 * sin_tau(p.spinner.phase))),
                0.0,
                1.0,
            );
            p.extra.ham_nose = p.tail.phase.sin();
            p.tail.lift = lerp(
                180.0,
                lerp(-40.0, 35.0, smoothstep(4.0, 16.0, t)),
                clamp(p.tail.ground, 0.0, 1.0),
            ) * DEG;
            p.tail.curl_up = 0.6;
            p.tail.side = 0.4 * clamp(p.tail.side, -0.6, 0.6);
            p.tail.curl_side = 0.0;
            p.tail.wave = 0.0;
            p.tail.phase = 0.0;
            p
        }
        AnimalId::Rabbit => {
            let mut p = *pose;
            let qx = p.head.x - p.chest.x;
            let qy = p.head.y - p.chest.y;
            let qz = p.head.z - p.chest.z;
            let g = p.chest.y - p.pelvis.y;
            p.pelvis.y = 3.5 + 0.74 * p.pelvis.y;
            p.chest.y = p.pelvis.y - 2.0 + 0.86 * g;
            p.pelvis.z *= 0.72;
            p.chest.z *= 0.74;
            p.head.x = p.chest.x + 0.85 * qx;
            p.head.y = p.chest.y + 0.76 * qy;
            p.head.z = p.chest.z + 0.66 * qz + 2.5;
            let l = smoothstep(8.0, 34.0, p.leg_fl.y.min(p.leg_fr.y))
                * smoothstep(28.0, 38.0, p.leg_fl.z.min(p.leg_fr.z));
            p.chest.y += 7.0 * l;
            p.chest.z += 5.0 * l;
            p.head.y += 7.0 * l;
            p.head.z += 4.0 * l;
            let r = p.eyes.open;
            p.eyes.open = if r < 0.42 {
                0.1 * r
            } else {
                lerp(0.042, r.max(0.6), smoothstep(0.42, 0.5, r))
            };
            p.extra.rab_tip = clamp(p.tail.wave, -1.6, 2.2);
            p.extra.rab_nose = p.tail.phase.sin();
            let ea = clamp(
                (p.chest.y - p.pelvis.y)
                    .atan2((p.chest.x - p.pelvis.x).hypot(p.chest.z - p.pelvis.z).max(4.0)),
                -0.6,
                0.5,
            ) * (1.0 - smoothstep(8.0, 18.0, g));
            p.tail.lift = lerp(
                180.0,
                lerp(-42.0 - 22.0 * ea, 12.0, smoothstep(8.0, 18.0, g)),
                clamp(p.tail.ground, 0.0, 1.0),
            ) * DEG;
            p.tail.curl_up = 0.0;
            p.tail.side = 0.0;
            p.tail.curl_side = 0.0;
            p.tail.wave = 0.0;
            p.tail.phase = 0.0;
            p.tail.ground = 0.0;
            p
        }
    }
}

pub fn animal_skull_chains(animal: AnimalId, pose: &CatPose) -> Vec<Vec<HeadBlob>> {
    match animal {
        AnimalId::Cat => Vec::new(),
        AnimalId::Dog | AnimalId::Pug | AnimalId::Dachshund => {
            let cfg = dog_cfg(animal).unwrap();
            let open = dog_mouth_open(pose);
            let mut chains = vec![cfg.upper.to_vec(), vec![cfg.upper[2], cfg.nose]];
            if open > 0.02 {
                let jaw = dog_jaw_blobs(cfg, open);
                let tw = dog_tongue_weight(pose, open);
                chains.push(jaw.to_vec());
                chains.push(dog_mouth_cavity_blobs(cfg, open).to_vec());
                if tw > 0.02 {
                    let t = dog_tongue_blobs(cfg, open, tw);
                    chains.push(vec![t[1], t[2]]);
                }
            }
            chains
        }
        AnimalId::Hamster => {
            let c = hamster_cheek_blob(pose);
            let mut c2 = c;
            c2.x = -c.x;
            vec![vec![c, c2]]
        }
        AnimalId::Rabbit => {
            let c = RAB_CHEEK;
            let mut c2 = c;
            c2.x = -c.x;
            vec![vec![c, c2]]
        }
    }
}

pub fn animal_body_lumps(animal: AnimalId, rig: &SolvedRig) -> Vec<Vec<BodyLump>> {
    if animal != AnimalId::Rabbit {
        return Vec::new();
    }
    [2usize, 3usize]
        .iter()
        .map(|&idx| {
            let leg = rig.legs[idx];
            vec![
                BodyLump {
                    p: leg.foot.add_scaled(leg.dir, -1.0),
                    r: 4.4,
                    free: false,
                },
                BodyLump {
                    p: leg.foot.add_scaled(leg.dir, 7.0),
                    r: 3.9,
                    free: false,
                },
            ]
        })
        .collect()
}

pub fn animal_ear_slices(
    animal: AnimalId,
    side: f64,
    pose: &CatPose,
    hi: bool,
) -> Option<Vec<AnimalEarSlice>> {
    let ear = if side > 0.0 { pose.ear_l } else { pose.ear_r };
    match animal {
        AnimalId::Cat => None,
        AnimalId::Dog | AnimalId::Pug | AnimalId::Dachshund => {
            let cfg = dog_cfg(animal).unwrap();
            Some(dog_ear_slices(
                cfg,
                side,
                ear,
                pose.extra.dog_ear_g,
                pose.extra.dog_ear_floor,
                hi,
            ))
        }
        AnimalId::Hamster => Some(hamster_ear_slices(side, ear)),
        AnimalId::Rabbit => {
            let mut v = rabbit_ear_chain(side, ear, pose.extra.rab_tip, if hi { 12 } else { 7 });
            v.reverse();
            Some(v)
        }
    }
}

// ============================================================================
// Per-Animal Procedural Clip Overrides (04_dog.js, 05_hamster.js, 06_rabbit.js)
// ============================================================================

struct AnimalClipTables {
    dog_lie: PoseSeq,
    dog_wake: PoseSeq,
    ham_purr: PoseSeq,
    ham_sleep_delta: [f64; 70],
    ham_sit_delta: [f64; 70],
    rab_purr: PoseSeq,
    rab_sleep_delta: [f64; 70],
    rab_sit_delta: [f64; 70],
}

fn pose_delta(a: &CatPose, b: &CatPose) -> [f64; 70] {
    let pa = a.pack_all();
    let pb = b.pack_all();
    let mut out = [0.0; 70];
    for i in 0..70 {
        out[i] = pa[i] - pb[i];
    }
    out
}

fn add_delta(p: &mut CatPose, delta: &[f64; 70], w: f64) {
    if w == 0.0 {
        return;
    }
    let mut cur = p.pack_all();
    for i in 0..70 {
        cur[i] += delta[i] * w;
    }
    *p = CatPose::unpack_all(&cur);
}

fn dog_sleep_base() -> CatPose {
    let mut p = pose_idle(0.0);
    p.pelvis = super::pose::TorsoPose {
        x: 0.0,
        y: 11.5,
        z: -15.0,
        roll: 0.0,
    };
    p.chest = super::pose::TorsoPose {
        x: 0.0,
        y: 12.0,
        z: 6.0,
        roll: 0.0,
    };
    p.head = super::pose::HeadPose {
        x: 3.0,
        y: 21.8,
        z: 21.0,
        yaw: 20.0 * DEG,
        pitch: 9.0 * DEG,
        roll: 7.0 * DEG,
    };
    p.ear_l = EarPose {
        pitch: 0.0,
        splay: 0.0,
    };
    p.ear_r = EarPose {
        pitch: 0.0,
        splay: 0.0,
    };
    p.leg_fl = super::pose::LegPose {
        x: 13.0,
        y: 0.0,
        z: 45.0,
        curl: 0.0,
    };
    p.leg_fr = super::pose::LegPose {
        x: -9.0,
        y: 0.0,
        z: 43.0,
        curl: 0.0,
    };
    p.leg_bl = super::pose::LegPose {
        x: 21.0,
        y: 0.0,
        z: -9.0,
        curl: 0.0,
    };
    p.leg_br = super::pose::LegPose {
        x: -20.0,
        y: 0.0,
        z: -10.0,
        curl: 0.0,
    };
    p.tail.lift = -8.0 * DEG;
    p.tail.side = 66.0 * DEG;
    p.tail.curl_up = 0.0;
    p.tail.curl_side = 62.0 * DEG;
    p.eyes.open = 0.0;
    p.shadow.scale = 1.05;
    p
}

fn dog_sleep(s: f64) -> CatPose {
    let mut t = dog_sleep_base();
    let l = 0.5 - 0.5 * cos_tau(s);
    t.root.squash = 1.0 + 0.035 * l;
    t.chest.y += 1.4 * l;
    t.pelvis.y += l;
    t.head.y += 0.6 * (0.5 - 0.5 * cos_tau(s - 0.08));
    let q = bump(s, 0.7, 0.03) + 0.7 * bump(s, 0.77, 0.03);
    t.ear_l.splay += 0.25 * q;
    t.tail.curl_side += 16.0 * DEG * q;
    t.fx.zzz = 1.0;
    t.fx.phase = s;
    t
}

fn ham_sit_over(mut p: CatPose) -> CatPose {
    p.pelvis.y += 2.0;
    p.chest.y += 6.0;
    p.head.y += 5.0;
    p.head.roll -= 0.05;
    p.leg_fl = super::pose::LegPose {
        x: 5.4,
        y: 21.0,
        z: 20.5,
        curl: 0.4,
    };
    p.leg_fr = super::pose::LegPose {
        x: -5.4,
        y: 21.0,
        z: 20.5,
        curl: 0.4,
    };
    p
}

fn ham_sleep_over(mut p: CatPose) -> CatPose {
    p.pelvis.x = 2.0;
    p.pelvis.y = 22.0;
    p.pelvis.z = -7.0;
    p.chest.x = 0.0;
    p.chest.y = 19.0;
    p.chest.z = 3.0;
    p.head.x = 3.0;
    p.head.y = 8.0;
    p.head.z = 7.0;
    p.head.yaw = 38.0 * DEG;
    p.head.pitch = 20.0 * DEG;
    p.head.roll = 8.0 * DEG;
    p.leg_fl.x = 12.0;
    p.leg_fl.z = 6.0;
    p.leg_fl.curl = 0.0;
    p.leg_fr.x = -5.0;
    p.leg_fr.z = 9.0;
    p.leg_fr.curl = 0.0;
    p.tail.ground = 0.0;
    p.leg_bl.x = 11.0;
    p.leg_bl.z = 2.0;
    p.leg_br.x = -9.0;
    p.leg_br.z = -6.0;
    p
}

fn rab_sit_over(mut p: CatPose) -> CatPose {
    p.pelvis.y += 1.0;
    p.chest.y += 1.0;
    p.head.y += 1.0;
    p.head.roll -= 0.06;
    p
}

fn rab_sleep_over(mut p: CatPose) -> CatPose {
    p.pelvis.x = 1.0;
    p.pelvis.y = 20.0;
    p.pelvis.z = -11.0;
    p.chest.x = 0.0;
    p.chest.y = 14.5;
    p.chest.z = 7.0;
    p.head.x = 1.0;
    p.head.y = 26.0;
    p.head.z = 17.0;
    p.head.yaw = 14.0 * DEG;
    p.head.pitch = 7.0 * DEG;
    p.head.roll = 4.0 * DEG;
    p.leg_fl.x = 7.0;
    p.leg_fl.z = 14.0;
    p.leg_fl.curl = 0.4;
    p.leg_fr.x = -6.0;
    p.leg_fr.z = 15.0;
    p.leg_fr.curl = 0.4;
    p.leg_bl.x = 11.0;
    p.leg_bl.z = -1.0;
    p.leg_bl.curl = 0.0;
    p.leg_br.x = -11.0;
    p.leg_br.z = -1.0;
    p.leg_br.curl = 0.0;
    p.ear_l = EarPose {
        pitch: 1.42,
        splay: -0.1,
    };
    p.ear_r = EarPose {
        pitch: 1.42,
        splay: -0.1,
    };
    p.tail.wave = 0.45;
    p.tail.phase = 0.0;
    p
}

fn build_animal_tables() -> AnimalClipTables {
    let za = pose_idle(0.0);
    let oa = pose_sit(0.0);
    let sq = dog_sleep(0.0);

    // Dog lieDown
    let mut dl_s = oa;
    dl_s.head.pitch = 3.0 * DEG;
    let mut dl_t = za;
    dl_t.pelvis.y = 21.0;
    dl_t.pelvis.z = -14.0;
    dl_t.chest.y = 21.0;
    dl_t.chest.z = 11.0;
    dl_t.head.y = 38.0;
    dl_t.head.z = 21.0;
    dl_t.head.yaw = 16.0 * DEG;
    dl_t.head.pitch = 17.0 * DEG;
    dl_t.tail.lift = 34.0 * DEG;
    dl_t.tail.curl_up = 40.0 * DEG;
    let mut dl_l = sq;
    dl_l.pelvis.y = 13.0;
    dl_l.chest.y = 13.5;
    dl_l.chest.z = 6.0;
    dl_l.head.x = 1.0;
    dl_l.head.y = 33.0;
    dl_l.head.z = 23.0;
    dl_l.head.yaw = 12.0 * DEG;
    dl_l.head.pitch = 4.0 * DEG;
    dl_l.head.roll = 2.0 * DEG;
    dl_l.eyes.open = 0.6;
    dl_l.fx.zzz = 0.0;
    let mut dl_l2 = dl_l;
    dl_l2.head.y = 32.0;
    let mut dl_q = sq;
    dl_q.root.squash = 0.95;
    dl_q.head.y = 20.5;
    dl_q.fx.zzz = 0.0;

    let dog_lie = PoseSeq::new(
        &[
            (0.0, za, false),
            (0.15, dl_s, false),
            (0.19, dl_s, false),
            (0.29, dl_t, false),
            (0.6, dl_t, false),
            (0.75, dl_l, false),
            (0.81, dl_l2, false),
            (0.92, dl_q, false),
            (1.0, sq, false),
        ],
        &[
            (PoseGroup::Tail, 0.03),
            (PoseGroup::EarL, 0.02),
            (PoseGroup::EarR, 0.02),
            (PoseGroup::Head, 0.015),
        ],
    );

    // Dog wake
    let mut dw_s = sq;
    dw_s.head.y = 30.0;
    dw_s.head.z = 25.0;
    dw_s.head.yaw = 10.0 * DEG;
    dw_s.head.pitch = 2.0 * DEG;
    dw_s.head.roll = 8.0 * DEG;
    dw_s.eyes.open = 0.6;
    dw_s.fx.zzz = 0.0;
    let mut dw_s2 = dw_s;
    dw_s2.head.y = 31.0;
    dw_s2.head.roll = -4.0 * DEG;
    let mut dw_t = za;
    dw_t.pelvis.y = 22.0;
    dw_t.pelvis.z = -15.0;
    dw_t.chest.y = 17.0;
    dw_t.chest.z = 7.0;
    dw_t.head.y = 37.0;
    dw_t.head.z = 20.0;
    dw_t.head.pitch = 4.0 * DEG;
    dw_t.leg_fl.z = 24.0;
    dw_t.leg_fr.z = 24.0;
    dw_t.eyes.open = 0.7;
    let mut dw_l = za;
    dw_l.pelvis.y = 32.0;
    dw_l.pelvis.z = -18.0;
    dw_l.chest.y = 13.0;
    dw_l.chest.z = 7.0;
    dw_l.head.y = 30.0;
    dw_l.head.z = 20.0;
    dw_l.head.pitch = -8.0 * DEG;
    dw_l.leg_fl.x = 11.0;
    dw_l.leg_fl.z = 38.0;
    dw_l.leg_fr.x = -11.0;
    dw_l.leg_fr.z = 38.0;
    dw_l.leg_bl.x = 11.0;
    dw_l.leg_bl.z = -18.0;
    dw_l.leg_br.x = -11.0;
    dw_l.leg_br.z = -18.0;
    dw_l.tail.lift = 70.0 * DEG;
    dw_l.eyes.open = 0.0;
    let mut dw_q = dw_l;
    dw_q.pelvis.y = 33.5;
    dw_q.pelvis.z = -19.0;
    dw_q.chest.y = 11.5;
    dw_q.head.y = 28.5;
    dw_q.head.pitch = -15.0 * DEG;
    dw_q.leg_fl.z = 40.0;
    dw_q.leg_fr.z = 40.0;
    dw_q.mouth.open = 0.75;
    let mut dw_v = za;
    dw_v.chest.y = 30.5;
    dw_v.chest.z = 15.0;
    dw_v.head.y = 54.0;
    dw_v.head.z = 24.0;
    dw_v.eyes.open = 0.8;

    let dog_wake = PoseSeq::new(
        &[
            (0.0, sq, false),
            (0.13, dw_s, false),
            (0.2, dw_s2, false),
            (0.34, dw_t, false),
            (0.46, dw_l, false),
            (0.59, dw_q, false),
            (0.72, dw_v, false),
            (0.92, za, false),
            (1.0, za, false),
        ],
        &[
            (PoseGroup::Tail, 0.03),
            (PoseGroup::EarL, 0.02),
            (PoseGroup::EarR, 0.02),
        ],
    );

    // Hamster purr & deltas
    let mut hp_sit = oa;
    hp_sit.head.x = 0.0;
    hp_sit.head.z = 13.0;
    hp_sit.head.yaw = 0.0;
    hp_sit.head.roll = 0.0;
    hp_sit.head.pitch = 6.0 * DEG;
    hp_sit.leg_bl.x = 13.0;
    hp_sit.leg_bl.z = 8.0;
    hp_sit.leg_br.x = -13.0;
    hp_sit.leg_br.z = 8.0;
    hp_sit.tail = za.tail;
    let hp_sit = ham_sit_over(hp_sit);
    let mut hp_mid = za;
    hp_mid.pelvis.y = 20.0;
    hp_mid.chest.y = 24.0;
    hp_mid.head.y = 44.0;
    let ham_purr = PoseSeq::new(
        &[
            (0.0, za, false),
            (0.06, hp_mid, false),
            (0.2, hp_sit, false),
            (0.84, hp_sit, false),
            (1.0, za, false),
        ],
        &[],
    );
    let cat_sleep0 = pose_sleep(0.0);
    let ham_sleep_delta = pose_delta(&ham_sleep_over(cat_sleep0), &cat_sleep0);
    let ham_sit_delta = pose_delta(&ham_sit_over(oa), &oa);

    // Rabbit purr & deltas
    let mut rp_y = za;
    rp_y.pelvis.y = 19.0;
    rp_y.chest.y = 20.0;
    rp_y.head.y = 41.0;
    rp_y.head.pitch = 5.0 * DEG;
    let mut rp_s = za;
    rp_s.pelvis.y = 31.0;
    rp_s.pelvis.z = -19.0;
    rp_s.chest.y = 33.0;
    rp_s.chest.z = 17.0;
    rp_s.head.y = 58.0;
    rp_s.head.z = 26.0;
    rp_s.head.pitch = -10.0 * DEG;
    rp_s.leg_fl.y = 7.0;
    rp_s.leg_fl.z = 24.0;
    rp_s.leg_fl.curl = 0.5;
    rp_s.leg_fr.y = 7.0;
    rp_s.leg_fr.z = 24.0;
    rp_s.leg_fr.curl = 0.5;
    rp_s.leg_bl.y = 3.0;
    rp_s.leg_bl.z = -27.0;
    rp_s.leg_br.y = 3.0;
    rp_s.leg_br.z = -27.0;
    let mut rp_t = rab_sit_over(oa);
    rp_t.head.x = 0.0;
    rp_t.head.yaw = 0.1;
    rp_t.head.roll = 0.0;
    rp_t.leg_bl.x = 11.0;
    rp_t.leg_bl.z = -10.0;
    rp_t.leg_br.x = -11.0;
    rp_t.leg_br.z = -10.0;
    rp_t.leg_fl.x = 8.6;
    rp_t.leg_fl.z = 17.0;
    rp_t.leg_fr.x = -8.6;
    rp_t.leg_fr.z = 17.0;
    rp_t.pelvis.y = 17.0;
    rp_t.pelvis.z = -11.0;

    let rab_purr = PoseSeq::new(
        &[
            (0.0, za, false),
            (0.09, rp_y, false),
            (0.2, rp_s, false),
            (0.36, rp_y, false),
            (0.42, rp_y, false),
            (0.53, rp_s, false),
            (0.69, rp_y, false),
            (0.77, rp_t, false),
            (0.88, rp_t, false),
            (1.0, za, false),
        ],
        &[],
    );
    let rab_sleep0 = rab_sleep_over(cat_sleep0);
    let rab_sleep_delta = pose_delta(&rab_sleep0, &cat_sleep0);
    let rab_sit_delta = pose_delta(&rab_sit_over(oa), &oa);

    AnimalClipTables {
        dog_lie,
        dog_wake,
        ham_purr,
        ham_sleep_delta,
        ham_sit_delta,
        rab_purr,
        rab_sleep_delta,
        rab_sit_delta,
    }
}

fn animal_tables() -> &'static AnimalClipTables {
    static TABLES: OnceLock<AnimalClipTables> = OnceLock::new();
    TABLES.get_or_init(build_animal_tables)
}

fn dog_wag(p: &mut CatPose, s: f64, l: f64, q: f64) {
    p.tail.side += q * sin_tau(l * s);
    p.tail.curl_side += q * 1.1 * (sin_tau(l * s - 0.16) + sin_tau(0.16));
}

fn dog_pant(p: &mut CatPose, t: f64, l: f64, q: f64) {
    p.mouth.open = p.mouth.open.max(t * (0.5 + 0.1 * sin_tau(q * l)));
}

fn dog_ears(p: &mut CatPose, l: f64, r: f64, pitch: f64) {
    p.ear_l.splay += l;
    p.ear_r.splay += r;
    p.ear_l.pitch += pitch;
    p.ear_r.pitch += pitch;
}

fn dog_pivot_steps(p: &mut CatPose, t: f64, l: f64, q: f64, v: f64, r: f64) {
    for (leg, off) in [
        (LegId::FL, 0.0),
        (LegId::BR, 0.04),
        (LegId::FR, 0.5),
        (LegId::BL, 0.54),
    ] {
        let c = frac(t / l - off);
        let w = p.leg_mut(leg);
        let (mut ang, py, curl) = if c < q {
            (l * (q * 0.5 - c), 0.0, 0.0)
        } else {
            let za = (c - q) / (1.0 - q);
            let py = (PI * za).sin();
            (l * q * (smoothstep(0.0, 1.0, za) - 0.5), py, py * py)
        };
        ang *= r;
        let x0 = w.x;
        let z0 = w.z;
        w.x = x0 * ang.cos() + z0 * ang.sin();
        w.z = z0 * ang.cos() - x0 * ang.sin();
        w.y += v * r * py;
        w.curl = w.curl.max(0.9 * r * curl);
    }
}

fn dog_head_shake(p: &mut CatPose, t: f64, l: f64, q: f64, v: f64) {
    if t <= l || t >= q {
        return;
    }
    let r = (t - l) / (q - l);
    let g = (PI * r).sin().powf(1.2);
    let c = sin_tau(v * r);
    let w = sin_tau(v * r - 0.17);
    p.head.roll += 17.0 * DEG * g * c;
    p.head.yaw += 14.0 * DEG * g * c;
    p.chest.roll += 6.0 * DEG * g * sin_tau(v * r - 0.1);
    p.pelvis.roll += 5.0 * DEG * g * sin_tau(v * r - 0.22);
    dog_ears(p, g * (0.55 - 0.5 * w), g * (0.55 + 0.5 * w), 0.0);
    p.tail.side -= 0.3 * g * sin_tau(v * r - 0.3);
    p.eyes.open *= 1.0 - 0.95 * smoothstep(0.0, 0.2, r) * (1.0 - smoothstep(0.8, 1.0, r));
}

fn apply_dog_breed_trait(animal: AnimalId, p: &mut CatPose, clip: ClipId, t: f64) {
    match animal {
        AnimalId::Pug => {
            let wag_params: Option<(f64, f64, Option<(f64, f64)>)> = match clip {
                ClipId::Idle => Some((9.0, 0.34, None)),
                ClipId::Walk => Some((2.0, 0.3, None)),
                ClipId::Run => Some((2.0, 0.2, None)),
                ClipId::Sit => Some((10.0, 0.36, None)),
                ClipId::Loading => Some((5.0, 0.26, None)),
                ClipId::Stretch => Some((8.0, 0.5, None)),
                ClipId::Purr360 => Some((12.0, 0.6, Some((0.05, 0.97)))),
                ClipId::Wake => Some((20.0, 0.4, Some((0.46, 1.0)))),
                ClipId::LieDown => Some((14.0, 0.3, Some((0.02, 0.26)))),
                _ => None,
            };
            let (g, c) = if let Some((freq, amp, w_opt)) = wag_params {
                let r = match w_opt {
                    None => amp,
                    Some((a, b)) => amp * win(t, a, b, 0.06),
                };
                let g = sin_tau(freq * t) * r;
                let c = (sin_tau(freq * t - 0.12)
                    - if w_opt.is_none() { sin_tau(-0.12) } else { 0.0 })
                    * r;
                (g, c)
            } else {
                (0.0, 0.0)
            };
            p.tail.lift = 0.05;
            p.tail.curl_up = 5.5;
            p.tail.side = g;
            p.tail.curl_side = 0.12 + 0.5 * c;
            p.tail.wave = 0.0;
            p.tail.phase = 0.0;
            p.tail.ground = 0.0;
            if matches!(clip, ClipId::Sit | ClipId::Loading) {
                p.tail.lift = 0.0;
                p.tail.curl_up = 4.4;
            }
            if clip == ClipId::Roll {
                p.tail.lift = 1.4;
                p.tail.curl_up = 6.0;
            }
            if clip == ClipId::Sit {
                p.head.roll +=
                    17.0 * DEG * win(t, 0.2, 0.44, 0.05) - 15.0 * DEG * win(t, 0.58, 0.8, 0.05);
            }
            if matches!(clip, ClipId::Walk | ClipId::Run) {
                let q = sin_tau(t - 0.1) * if clip == ClipId::Walk { 1.0 } else { 0.5 };
                p.pelvis.roll += 6.0 * DEG * q;
                p.pelvis.x += 1.6 * q;
                p.chest.roll += 4.0 * DEG * q;
            }
        }
        AnimalId::Dachshund => {
            if clip == ClipId::Idle {
                let q = win(t, 0.28, 0.92, 0.25);
                p.head.roll -= 12.0 * DEG * q;
                p.head.y -= 7.0 * q;
                p.head.z += 2.0 * q;
                p.head.pitch += DEG * q * (17.0 + 4.0 * sin_tau(9.0 * t));
                p.head.yaw += 14.0 * DEG * q * sin_tau(4.0 * t);
            }
            if clip == ClipId::Roll {
                p.pelvis.y += 10.0;
                p.pelvis.z += 8.0;
                p.chest.y += 10.0;
                p.chest.z -= 8.0;
                p.head.y += 10.0;
                p.head.z -= 12.0;
                p.head.pitch += 0.25;
            }
        }
        _ => {}
    }
}

pub fn apply_scream_for(animal: AnimalId, p: &mut CatPose, v: f64, loud: f64, clock: f64) {
    match animal {
        AnimalId::Cat | AnimalId::Hamster => apply_scream(p, v, loud, clock),
        AnimalId::Dog | AnimalId::Pug | AnimalId::Dachshund => {
            let r = clock / 0.36;
            let g = (0.5 - 0.5 * cos_tau(r - 0.02)).powf(0.7);
            let c = clamp(v, 0.0, 1.0);
            let w0 = p.mouth.open;
            let l0 = p.eyes.happy;
            p.mouth.open = 0.0;
            apply_scream(p, v * (0.3 + 0.7 * g), loud, clock);
            p.mouth.open = lerp(
                w0,
                c * (0.3 + 0.75 * g) * (0.7 + 0.3 * loud),
                smoothstep(0.0, 0.3, c),
            );
            p.fx.meow = p.fx.meow.max(c);
            p.eyes.happy = l0.max(smoothstep(0.3, 0.7, c));
            let pv = c * (0.55 + 0.45 * loud);
            p.head.pitch -= 5.0 * DEG * pv * g;
            p.head.z += 2.5 * pv * g;
            p.chest.y += 1.5 * pv * g;
            p.pelvis.y -= pv * g;
            let ep = (p.ear_l.pitch + p.ear_r.pitch) * 0.5;
            let es = (p.ear_l.splay + p.ear_r.splay) * 0.5;
            p.ear_l.pitch = lerp(ep, 0.15, c);
            p.ear_r.pitch = p.ear_l.pitch;
            let sp = 0.1 + 0.6 * (0.5 - 0.5 * cos_tau(r - 0.2)).powf(0.7);
            p.ear_l.splay = lerp(es, sp, c);
            p.ear_r.splay = p.ear_l.splay;
        }
        AnimalId::Rabbit => {
            let l = clamp(v, 0.0, 1.0);
            let q = smoothstep(0.0, 0.1, v) * (0.6 + 0.4 * loud);
            let (mut tv, mut tr) = (0.0, 0.0);
            let t_idx = ((clock - 0.12) / 0.36).round() as i32;
            for li in (t_idx - 1).max(0)..=(t_idx + 1) {
                if li % 3 == 2 {
                    continue;
                }
                let qv = clock - 0.12 - 0.36 * li as f64;
                if qv > -0.12 && qv < 0.0 {
                    tv += if qv < -0.05 {
                        smoothstep(-0.12, -0.05, qv)
                    } else {
                        1.0 - ((qv + 0.05) / 0.05).powi(2)
                    };
                }
                if (0.0..0.24).contains(&qv) {
                    tr += smoothstep(0.0, 0.03, qv) * (1.0 - qv / 0.24).powi(2) * (qv * 26.0).cos();
                }
            }
            p.pelvis.y += (-2.5 * l + 7.0 * tv - 3.5 * tr) * q;
            p.pelvis.roll += 0.14 * tv * q;
            p.chest.y += (2.5 * l - 1.6 * tr) * q;
            p.head.y += (3.5 * l - 2.4 * tr) * q;
            p.head.pitch -= 5.0 * DEG * l * q;
            p.leg_bl.y += 22.0 * tv * q;
            p.leg_bl.z -= 5.0 * tv * q;
            p.leg_bl.x += 3.0 * tv * q;
            p.ear_l.pitch = lerp(p.ear_l.pitch, 0.02 + 0.16 * tr * loud, l);
            p.ear_l.splay = lerp(p.ear_l.splay, -0.06 + 0.05 * tr, l);
            p.ear_r.pitch = lerp(p.ear_r.pitch, 0.02 + 0.16 * tr * loud, l);
            p.ear_r.splay = lerp(p.ear_r.splay, -0.06 + 0.05 * tr, l);
            p.tail.wave = lerp(p.tail.wave, 0.35 * tr * loud, l);
            p.eyes.open = p.eyes.open.max(lerp(p.eyes.open, 1.12, l));
            p.fx.meow = p.fx.meow.max(l);
            p.fx.loud = loud;
            p.fx.boil = ((clock * 7.0).floor() as i64).rem_euclid(3) as f64;
        }
    }
}

pub fn stretch_at_for(animal: AnimalId, s: f64, height: f64) -> CatPose {
    let mut p = stretch_at(s, height);
    match animal {
        AnimalId::Dog | AnimalId::Pug | AnimalId::Dachshund => {
            let v = clamp(height / 34.0, 0.0, 1.0);
            p.head.y += 3.5 - 2.0 * v;
            p.head.pitch -= 9.0 * DEG;
            p.head.roll += 5.0 * DEG * sin_tau(s);
            p.pelvis.y += 1.2 * (0.5 - 0.5 * cos_tau(4.0 * s));
            p.ear_l.pitch = 0.04;
            p.ear_r.pitch = 0.04;
            p.ear_l.splay = 0.08 + 0.06 * cos_tau(4.0 * s - 0.2);
            p.ear_r.splay = p.ear_l.splay;
            p.tail.side = 0.0;
            p.tail.curl_side = 0.0;
            dog_wag(&mut p, s, 8.0, 34.0 * DEG);
            p.pelvis.x += 1.5 * sin_tau(8.0 * s - 0.1);
            dog_pant(&mut p, 1.0, s, 8.0);
            apply_dog_breed_trait(animal, &mut p, ClipId::Stretch, s);
            p
        }
        AnimalId::Rabbit => {
            p.pelvis.y -= 3.0 - 2.4 * clamp(height / 32.0, 0.0, 1.0);
            let ep = 1.05 - 0.4 * clamp(height / 34.0, 0.0, 1.0) + 0.05 * sin_tau(s);
            p.ear_l.pitch += ep;
            p.ear_r.pitch += ep;
            p.tail.wave = 0.15;
            p.tail.phase = TAU * 10.0 * s;
            p
        }
        _ => p,
    }
}

fn rab_hop_leg(n: f64, duty: f64, lift: f64) -> (f64, f64, f64) {
    let n = frac(n);
    let t = WALK_STRIDE * duty * 0.5;
    if n < duty {
        return (t - WALK_STRIDE * n, 0.0, 0.0);
    }
    let l = 1.0 - duty;
    let q = (n - duty) / l;
    let v = -WALK_STRIDE * l;
    let r = q * q;
    let g = r * q;
    let z = (2.0 * g - 3.0 * r + 1.0) * -t
        + (g - 2.0 * r + q) * v
        + (3.0 * r - 2.0 * g) * t
        + (g - r) * v;
    let y = lift * (PI * q.powf(0.85)).sin().powf(1.25);
    let curl = (PI * q.powf(0.7)).sin().powi(2);
    (z, y, curl)
}

pub fn eval_clip_for(animal: AnimalId, id: ClipId, t: f64, yaw: f64) -> CatPose {
    if animal == AnimalId::Cat {
        return eval_clip(id, t, yaw);
    }
    let tb = animal_tables();
    match animal {
        AnimalId::Cat => eval_clip(id, t, yaw),
        AnimalId::Dog | AnimalId::Pug | AnimalId::Dachshund => {
            if id == ClipId::Stretch {
                return stretch_at_for(animal, t, 0.0);
            }
            if id == ClipId::Meow {
                let mut base = if animal == AnimalId::Dog {
                    pose_idle(0.0)
                } else {
                    let mut b = pose_idle(0.0);
                    apply_dog_breed_trait(animal, &mut b, ClipId::Idle, 0.0);
                    b
                };
                apply_scream_for(animal, &mut base, meow_at(t), 1.0, t * 1.1);
                return base;
            }
            let mut q = match id {
                ClipId::Idle => {
                    let mut p = eval_clip(ClipId::Idle, t, yaw);
                    dog_wag(&mut p, t, 9.0, 24.0 * DEG);
                    let w = win(t, 0.4, 0.8, 0.09);
                    p.head.roll += 12.0 * DEG * w;
                    p.head.y -= w;
                    p.pelvis.x += 0.8 * sin_tau(9.0 * t);
                    p
                }
                ClipId::Walk => {
                    let mut p = eval_clip(ClipId::Walk, t, yaw);
                    dog_wag(&mut p, t, 2.0, 26.0 * DEG);
                    let v = 0.5 + 0.5 * cos_tau(2.0 * t - 0.55);
                    p.ear_l.pitch = 0.05;
                    p.ear_r.pitch = 0.05;
                    dog_ears(&mut p, 0.05 + 0.2 * v, 0.05 + 0.2 * v, 0.0);
                    p.pelvis.roll += 2.0 * DEG * sin_tau(2.0 * t);
                    p
                }
                ClipId::Run => {
                    let mut p = eval_clip(ClipId::Run, t, yaw);
                    let v = 0.5 + 0.5 * cos_tau(t - 0.72);
                    p.ear_l.pitch = 0.75 - 0.35 * v;
                    p.ear_r.pitch = p.ear_l.pitch;
                    p.ear_l.splay = 0.15 + 0.75 * v;
                    p.ear_r.splay = p.ear_l.splay;
                    p.tail.lift += 12.0 * DEG;
                    p.tail.curl_up += 10.0 * DEG;
                    dog_pant(&mut p, 1.0, t, 1.0);
                    p
                }
                ClipId::Sit => {
                    let mut p = eval_clip(ClipId::Sit, t, yaw);
                    let v = win(t, 0.05, 0.93, 0.05);
                    p.ear_r.splay = 0.0;
                    p.ear_r.pitch = 0.0;
                    p.tail.curl_side = -100.0 * DEG;
                    p.tail.side = 128.0 * DEG;
                    p.tail.curl_up = 0.0;
                    dog_wag(&mut p, t, 10.0, 17.0 * DEG);
                    p.chest.y += 0.5 * v * (0.5 - 0.5 * cos_tau(16.0 * t));
                    dog_pant(&mut p, v, t, 16.0);
                    p.head.pitch -= 4.0 * DEG * v;
                    p
                }
                ClipId::Loading => {
                    let mut p = eval_clip(ClipId::Loading, t, yaw);
                    let v = win(t, 0.1, 0.48, 0.08);
                    let r = win(t, 0.56, 0.94, 0.08);
                    p.head.roll += 3.0 * DEG * v - 17.0 * DEG * r;
                    p.head.pitch += 7.0 * DEG;
                    p.head.x += 1.5 * v - 2.0 * r;
                    p.head.yaw -= 8.0 * DEG * r;
                    p.ear_l.splay = 0.0;
                    p.ear_r.splay = 0.0;
                    let eb = 0.14 * (bump(t, 0.19, 0.07) + bump(t, 0.65, 0.07));
                    dog_ears(&mut p, eb, eb, 0.0);
                    p.tail.curl_side = -100.0 * DEG;
                    p.tail.side = 128.0 * DEG;
                    dog_wag(&mut p, t, 5.0, 13.0 * DEG);
                    p
                }
                ClipId::LieDown => {
                    let mut p = tb.dog_lie.eval(t);
                    let l = smoothstep(0.22, 0.68, t) * 0.45
                        + clamp((t - 0.22) / 0.46, 0.0, 1.0) * 0.55;
                    let qv = TAU * l;
                    let v = win(t, 0.21, 0.69, 0.08);
                    p.root.yaw = qv;
                    dog_pivot_steps(&mut p, qv, TAU / 4.0, 0.56, 8.0, v);
                    let r = qv / TAU * 4.0;
                    p.chest.y += 1.2 * v * cos_tau(2.0 * r);
                    p.pelvis.y += 1.1 * v * cos_tau(2.0 * r - 0.2);
                    p.head.y += 1.5 * v * cos_tau(2.0 * r - 0.15);
                    p.pelvis.roll += 4.0 * DEG * v * sin_tau(r);
                    let es = 0.12 * v * (1.0 + cos_tau(2.0 * r - 0.3));
                    dog_ears(&mut p, es, es, 0.0);
                    let b91 = 0.35 * bump(t, 0.91, 0.06);
                    dog_ears(&mut p, b91, b91, 0.0);
                    p.tail.side += 0.3 * win(t, 0.02, 0.26, 0.06) * sin_tau(t * 14.0);
                    p.fx.zzz = smoothstep(0.93, 1.0, t);
                    p.fx.phase = 0.0;
                    p
                }
                ClipId::Sleep => dog_sleep(t),
                ClipId::Wake => {
                    let mut p = tb.dog_wake.eval(t);
                    p.fx.zzz = 1.0 - smoothstep(0.0, 0.09, t);
                    p.fx.phase = 0.0;
                    p.leg_fl.y += 4.0 * bump(t, 0.27, 0.05)
                        + 3.0 * bump(t, 0.4, 0.05)
                        + 5.0 * bump(t, 0.66, 0.05);
                    p.leg_fr.y += 4.0 * bump(t, 0.31, 0.05)
                        + 3.0 * bump(t, 0.43, 0.05)
                        + 5.0 * bump(t, 0.7, 0.05);
                    p.eyes.open *= 1.0 - bump(t, 0.17, 0.03);
                    dog_head_shake(&mut p, t, 0.71, 0.9, 4.0);
                    p.tail.side += 0.45 * win(t, 0.46, 0.7, 0.06) * sin_tau(t * 20.0)
                        + 0.4 * win(t, 0.88, 1.0, 0.05) * sin_tau(t * 20.0);
                    p
                }
                ClipId::Purr360 => {
                    let mut p = eval_clip(ClipId::Purr360, t, yaw);
                    let v = win(t, 0.05, 0.97, 0.09);
                    let r = 0.5 + 0.5 * cos_tau(12.0 * t - 0.2);
                    let za_cs = pose_idle(0.0).tail.curl_side;
                    p.fx.purr = 0.0;
                    p.tail.wave = 0.0;
                    p.tail.curl_side = 0.0;
                    p.tail.lift = lerp(p.tail.lift, 62.0 * DEG, v);
                    p.tail.curl_up = lerp(p.tail.curl_up, 45.0 * DEG, v);
                    p.tail.side = 0.0;
                    let g = v * sin_tau(12.0 * t);
                    p.tail.side += 42.0 * DEG * g;
                    p.tail.curl_side += 50.0 * DEG * v * sin_tau(12.0 * t - 0.15) + za_cs * (1.0 - v);
                    p.pelvis.x += 2.6 * g;
                    p.pelvis.roll -= 6.0 * DEG * g;
                    p.chest.x -= 1.2 * g;
                    let es = 0.1 * v + 0.4 * v * r;
                    dog_ears(&mut p, es, es, 0.0);
                    dog_pant(&mut p, win(t, 0.1, 0.92, 0.07), t, 9.0);
                    p
                }
                ClipId::SpinFall => {
                    let mut p = eval_clip(ClipId::SpinFall, t, yaw);
                    let v = win(t, 0.07, 0.46, 0.06);
                    dog_ears(&mut p, 0.75 * v, 0.75 * v, 0.0);
                    p.ear_l.pitch *= 1.0 - v;
                    p.ear_r.pitch *= 1.0 - v;
                    dog_pant(&mut p, win(t, 0.6, 0.87, 0.04), t, 14.0);
                    p
                }
                ClipId::Roll => {
                    let mut p = eval_clip(ClipId::Roll, t, yaw);
                    let v = (0.5 + 0.5 * (TAU * t - 130.0 * DEG).cos()).powf(1.5);
                    p.root.y = 2.0 * v;
                    p.shadow.scale = 1.0 - 0.06 * v;
                    p.ear_l.pitch = 2.0;
                    p.ear_r.pitch = 2.0;
                    p.ear_l.splay = -0.1;
                    p.ear_r.splay = -0.1;
                    p
                }
                other => eval_clip(other, t, yaw),
            };
            apply_dog_breed_trait(animal, &mut q, id, t);
            q
        }
        AnimalId::Hamster => {
            let sniff = |p: &mut CatPose, m: f64, a: f64, b: f64, freq: f64| {
                p.tail.phase = 1.5 * win(m, a, b, (b - a) * 0.25) * sin_tau(freq * (m - a) / (b - a));
            };
            match id {
                ClipId::Idle => {
                    let mut p = eval_clip(ClipId::Idle, t, yaw);
                    sniff(&mut p, t, 0.08, 0.26, 5.0);
                    if t > 0.6 {
                        sniff(&mut p, t, 0.76, 0.96, 6.0);
                    }
                    p.tail.wave = 0.75 * win(t, 0.36, 0.72, 0.08) * (0.85 + 0.15 * cos_tau(8.0 * t));
                    p
                }
                ClipId::Walk => {
                    let mut p = eval_clip(ClipId::Walk, t, yaw);
                    p.pelvis.x += 1.2 * cos_tau(t - 0.31);
                    p.pelvis.y += 1.6 * cos_tau(4.0 * t);
                    p.chest.y += 1.6 * cos_tau(4.0 * t - 0.3);
                    p.head.y -= 1.5;
                    p
                }
                ClipId::Run => {
                    let mut p = eval_clip(ClipId::Run, t, yaw);
                    let da = 0.35;
                    p.pelvis.y = lerp(27.0, p.pelvis.y, da);
                    p.pelvis.z = lerp(-16.5, p.pelvis.z, da);
                    p.chest.y = lerp(26.0, p.chest.y, da);
                    p.chest.z = lerp(15.0, p.chest.z, da);
                    p.head.y = lerp(46.0, p.head.y, da);
                    p.head.z = lerp(29.0, p.head.z, da);
                    let n = 1.6 * cos_tau(4.0 * t);
                    p.pelvis.y += n;
                    p.chest.y += n;
                    p.head.y += 0.6 * n;
                    p.ear_l.pitch += 0.2;
                    p.ear_r.pitch += 0.2;
                    p
                }
                ClipId::Sit => {
                    let mut p = ham_sit_over(eval_clip(ClipId::Sit, t, yaw));
                    sniff(&mut p, t, 0.06, 0.34, 9.0);
                    if t > 0.5 {
                        sniff(&mut p, t, 0.62, 0.94, 10.0);
                    }
                    let da = win(t, 0.62, 0.94, 0.08) * sin_tau(5.0 * t);
                    let n = win(t, 0.08, 0.36, 0.08);
                    p.leg_fl.y += 1.5 * da;
                    p.leg_fr.y -= 1.5 * da;
                    p.head.y += 1.5 * n;
                    p.head.pitch -= 7.0 * DEG * n;
                    p
                }
                ClipId::Loading => {
                    let mut p = ham_sit_over(eval_clip(ClipId::Loading, t, yaw));
                    let da = sin_tau(4.0 * t);
                    p.leg_fl.y += 0.8 * da;
                    p.leg_fr.y += 0.8 * da;
                    p.head.y += 0.5 * da;
                    sniff(&mut p, t, 0.0, 1.0, 16.0);
                    p
                }
                ClipId::LieDown => {
                    let mut p = eval_clip(ClipId::LieDown, t, yaw);
                    add_delta(
                        &mut p,
                        &tb.ham_sit_delta,
                        smoothstep(0.05, 0.24, t) * (1.0 - smoothstep(0.36, 0.56, t)),
                    );
                    add_delta(&mut p, &tb.ham_sleep_delta, smoothstep(0.56, 0.9, t));
                    p
                }
                ClipId::Sleep => {
                    let p = eval_clip(ClipId::Sleep, t, yaw);
                    let da = 0.5 - 0.5 * cos_tau(t);
                    let mut p = ham_sleep_over(p);
                    p.pelvis.y += 3.0 * da;
                    p.chest.y += 3.0 * da;
                    p.head.y += 1.2 * da;
                    p
                }
                ClipId::Wake => {
                    let mut p = eval_clip(ClipId::Wake, t, yaw);
                    add_delta(&mut p, &tb.ham_sleep_delta, 1.0 - smoothstep(0.06, 0.32, t));
                    p
                }
                ClipId::Purr360 => {
                    let mut p = tb.ham_purr.eval(t);
                    let da = eval_clip(ClipId::Purr360, t, yaw);
                    let n = -0.9 * yaw.sin().atan2(yaw.cos());
                    let y = win(t, 0.2, 0.86, 0.08);
                    let s = 6.0 * (t - 0.2) / 0.66;
                    p.root.yaw = n * smoothstep(0.06, 0.2, t) * (1.0 - smoothstep(0.86, 0.98, t));
                    let hop = (bump(t, 0.13, 0.07) + bump(t, 0.92, 0.06)) * (0.35 + n.abs()).min(1.0);
                    p.root.y = 9.0 * hop;
                    p.shadow.scale = 1.0 - 0.1 * hop;
                    for (leg, l_sign) in [(LegId::FL, 1.0), (LegId::FR, -1.0)] {
                        let q = p.leg_mut(leg);
                        let v = sin_tau(s + if l_sign > 0.0 { 0.0 } else { 0.08 });
                        q.x += l_sign * (7.5 - 1.5 * v) * y;
                        q.y += (10.0 + 6.0 * v) * y;
                        q.z += (8.0 + 2.0 * v) * y;
                        q.curl = lerp(q.curl, 0.3, y);
                    }
                    p.head.pitch += (7.0 + 6.0 * sin_tau(s - 0.1)) * DEG * y;
                    p.head.roll = 5.0 * DEG * y * sin_tau(s * 0.5);
                    p.head.y -= 1.5 * y * sin_tau(s);
                    p.eyes.happy = da.eyes.happy;
                    p.fx = da.fx;
                    p
                }
                ClipId::Roll => {
                    let mut p = pose_roll(0.0);
                    p.root.pivot_y = 20.5;
                    p.root.pitch = TAU * t;
                    p.root.y = 0.0;
                    p.pelvis.y = 26.0;
                    p.pelvis.z = -2.0;
                    p.chest.y = 26.0;
                    p.chest.z = 2.0;
                    p.head.y = 20.0;
                    p.head.z = 3.0;
                    p.head.pitch = 20.0 * DEG;
                    p.ear_l = EarPose {
                        pitch: 1.5,
                        splay: 0.0,
                    };
                    p.ear_r = EarPose {
                        pitch: 1.5,
                        splay: 0.0,
                    };
                    p.shadow.scale = 1.0;
                    p.leg_fl.x = 7.5;
                    p.leg_fl.y = 10.0;
                    p.leg_fl.z = 11.0;
                    p.leg_fr.x = -7.5;
                    p.leg_fr.y = 10.0;
                    p.leg_fr.z = 11.0;
                    p.leg_bl.x = 10.0;
                    p.leg_bl.y = 8.0;
                    p.leg_bl.z = -3.0;
                    p.leg_br.x = -10.0;
                    p.leg_br.y = 8.0;
                    p.leg_br.z = -3.0;
                    p
                }
                ClipId::SpinFall => {
                    let mut p = eval_clip(ClipId::SpinFall, t, yaw);
                    let da = smoothstep(0.5, 0.57, t) * (1.0 - smoothstep(0.86, 0.91, t));
                    p.root.pivot_y = 20.5 * smoothstep(0.0, 0.05, t) * (1.0 - smoothstep(0.95, 1.0, t));
                    p.root.y *= 1.0 - da;
                    p.tail.ground = 1.0 - da;
                    for leg in ALL_LEGS {
                        let y = p.leg_mut(leg);
                        if y.y < 0.0 {
                            y.y *= 0.45;
                        }
                        y.x *= 1.0 - 0.35 * da;
                        y.z *= 1.0 - 0.2 * da;
                    }
                    p
                }
                other => eval_clip(other, t, yaw),
            }
        }
        AnimalId::Rabbit => {
            let add_ear = |p: &mut CatPose, pitch: f64, splay: f64| {
                p.ear_l.pitch += pitch;
                p.ear_r.pitch += pitch;
                p.ear_l.splay += splay;
                p.ear_r.splay += splay;
            };
            match id {
                ClipId::Idle => {
                    let mut p = eval_clip(ClipId::Idle, t, yaw);
                    p.tail.wave = 0.0;
                    p.tail.phase = TAU * 14.0 * t;
                    let l = win(t, 0.66, 0.92, 0.06);
                    p.ear_r.splay += 0.3 * l;
                    p.ear_r.pitch += 0.2 * l;
                    add_ear(&mut p, 0.04 * (1.0 - cos_tau(t)), 0.0);
                    p
                }
                ClipId::Walk => {
                    let mut p = eval_clip(ClipId::Walk, t, yaw);
                    p.tail.wave = 0.0;
                    p.tail.phase = TAU * 2.0 * t;
                    for (leg, off, duty, lift) in [
                        (LegId::BL, 0.0, 0.44, 10.0),
                        (LegId::BR, 0.02, 0.44, 10.0),
                        (LegId::FL, 0.52, 0.4, 9.0),
                        (LegId::FR, 0.6, 0.4, 9.0),
                    ] {
                        let (rz, ry, rc) = rab_hop_leg(t - off, duty, lift);
                        let g = p.leg_mut(leg);
                        g.x = leg.side_sign() * 8.6;
                        g.z = (if leg.is_front() { 17.0 } else { -17.0 }) + rz;
                        g.y = ry;
                        g.curl = 0.6 * rc;
                    }
                    let q = cos_tau(t - 0.46);
                    p.pelvis = super::pose::TorsoPose {
                        x: 0.0,
                        y: 27.5 + 5.5 * cos_tau(t - 0.72),
                        z: -15.5 - 3.0 * q,
                        roll: 0.0,
                    };
                    p.chest = super::pose::TorsoPose {
                        x: 0.0,
                        y: 28.5 + 5.0 * cos_tau(t - 0.28),
                        z: 13.5 + 3.0 * q,
                        roll: 0.0,
                    };
                    p.head = super::pose::HeadPose {
                        x: 0.0,
                        y: 53.0 + 5.5 * cos_tau(t - 0.33),
                        z: 24.0 + 3.0 * q,
                        yaw: 0.0,
                        roll: 0.0,
                        pitch: 3.0 * DEG - 7.0 * DEG * cos_tau(t - 0.24),
                    };
                    let ep = 0.3 + 0.26 * cos_tau(t - 0.4);
                    p.ear_l.pitch = ep;
                    p.ear_r.pitch = ep;
                    p.ear_l.splay = -0.16;
                    p.ear_r.splay = -0.16;
                    p.tail.wave = 0.15 + 0.4 * cos_tau(t - 0.52);
                    p.shadow.scale = 1.0 - 0.05 * (0.5 + 0.5 * q);
                    p
                }
                ClipId::Run => {
                    let mut p = eval_clip(ClipId::Run, t, yaw);
                    p.tail.wave = 0.0;
                    p.tail.phase = TAU * 2.0 * t;
                    let l = cos_tau(t - 0.36);
                    let q = 0.5 + 0.5 * cos_tau(2.0 * t - 0.74);
                    p.pelvis.y = 25.0 + 5.0 * q + 6.0 * cos_tau(t - 0.74);
                    p.chest.y = 26.0 + 5.0 * q + 6.0 * cos_tau(t - 0.22);
                    p.pelvis.z = -16.0 - 5.0 * l;
                    p.chest.z = 14.0 + 6.0 * l;
                    p.head.y = 47.0 + 5.0 * q + 6.0 * cos_tau(t - 0.27);
                    p.head.z = 27.0 + 5.0 * l;
                    p.head.pitch = 5.0 * DEG - 9.0 * DEG * cos_tau(t - 0.2);
                    p.ear_l.pitch = 0.95 + 0.25 * cos_tau(t - 0.36);
                    p.ear_r.pitch = p.ear_l.pitch;
                    p.ear_l.splay = 0.02;
                    p.ear_r.splay = 0.02;
                    p.tail.wave = 0.25 + 0.35 * cos_tau(t - 0.5);
                    p
                }
                ClipId::Sit => {
                    let mut p = rab_sit_over(eval_clip(ClipId::Sit, t, yaw));
                    p.tail.wave = 0.0;
                    p.tail.phase = TAU * 14.0 * t;
                    let l = win(t, 0.14, 0.36, 0.05);
                    let q = win(t, 0.58, 0.86, 0.05);
                    p.ear_l.splay += 0.45 * l;
                    p.ear_l.pitch += 0.25 * l;
                    p.ear_r.splay += 0.45 * q;
                    p.ear_r.pitch += 0.3 * q;
                    p.head.yaw += 5.0 * DEG * (l - q);
                    p
                }
                ClipId::Loading => {
                    let mut p = rab_sit_over(eval_clip(ClipId::Loading, t, yaw));
                    p.tail.phase = TAU * 12.0 * t;
                    let vl = 2.0 * t;
                    let vr = 2.0 * t + 0.5;
                    p.ear_l.pitch += 0.38 - 0.38 * cos_tau(vl);
                    p.ear_l.splay += 0.1 - 0.1 * cos_tau(vl - 0.08);
                    p.ear_r.pitch += 0.38 - 0.38 * cos_tau(vr);
                    p.ear_r.splay += 0.1 - 0.1 * cos_tau(vr - 0.08);
                    p.tail.wave = 0.0;
                    p
                }
                ClipId::Sleep => {
                    let mut p = rab_sleep_over(eval_clip(ClipId::Sleep, t, yaw));
                    let l = 0.5 - 0.5 * cos_tau(t);
                    let q = bump(t, 0.72, 0.03) + 0.6 * bump(t, 0.79, 0.03);
                    p.pelvis.y += 2.0 * l;
                    p.chest.y += 2.0 * l;
                    p.head.y += 1.6 * (0.5 - 0.5 * cos_tau(t - 0.08));
                    p.ear_l.pitch -= 0.25 * q;
                    p
                }
                ClipId::LieDown => {
                    let mut p = eval_clip(ClipId::LieDown, t, yaw);
                    add_delta(
                        &mut p,
                        &tb.rab_sit_delta,
                        smoothstep(0.05, 0.24, t) * (1.0 - smoothstep(0.36, 0.56, t)),
                    );
                    add_delta(&mut p, &tb.rab_sleep_delta, smoothstep(0.5, 0.88, t));
                    p.tail.phase = TAU * 6.0 * (t / 0.8).min(1.0);
                    p.tail.wave = 0.45 * smoothstep(0.5, 0.88, t);
                    p
                }
                ClipId::Wake => {
                    let mut p = eval_clip(ClipId::Wake, t, yaw);
                    add_delta(&mut p, &tb.rab_sleep_delta, 1.0 - smoothstep(0.04, 0.3, t));
                    p.tail.phase = TAU * 9.0 * t;
                    p.tail.wave = 0.45 * (1.0 - smoothstep(0.04, 0.3, t))
                        + 0.3 * win(t, 0.4, 0.68, 0.1);
                    add_ear(&mut p, 0.6 * win(t, 0.4, 0.68, 0.1), 0.0);
                    p
                }
                ClipId::PawLeft | ClipId::PawRight | ClipId::PawBoth => {
                    let mut p = eval_clip(id, t, yaw);
                    p.tail.wave = 0.0;
                    p.tail.phase = TAU * 2.0 * t;
                    let l = 0.35 * bump(t, 0.3, 0.14) - 0.3 * bump(t, 0.47, 0.1);
                    add_ear(&mut p, l, 0.0);
                    p.tail.wave = 0.9 * l;
                    p
                }
                ClipId::Purr360 => {
                    let mut p = tb.rab_purr.eval(t);
                    let base = eval_clip(ClipId::Purr360, t, yaw);
                    let (mut v, mut r, mut g) = (0.0, 0.0, 0.0);
                    for w in [0.12_f64, 0.45_f64] {
                        let l = clamp((t - w) / 0.23, 0.0, 1.0);
                        v += 4.0 * l * (1.0 - l);
                        r += PI * smoothstep(0.0, 1.0, l);
                        if l > 0.0 && l < 1.0 {
                            g += (if w < 0.3 { 1.0 } else { -1.0 })
                                * (TAU * l).sin()
                                * (PI * l).sin();
                        }
                    }
                    p.root.yaw = r;
                    p.root.y = 27.0 * v;
                    p.shadow.scale = 1.0 - 0.3 * v;
                    p.shadow.alpha = 1.0 - 0.45 * v;
                    p.pelvis.roll = 0.5 * g;
                    p.chest.roll = -0.3 * g;
                    p.root.roll = 0.26 * g;
                    p.head.roll += 0.35 * g;
                    p.leg_bl.x += 7.0 * g;
                    p.leg_br.x += 7.0 * g;
                    let ear_c = |w: f64| -> f64 {
                        let mut acc = 0.0;
                        for b in [0.12_f64, 0.45_f64] {
                            acc += 0.55 * bump(w, b + 0.05, 0.07)
                                - 0.35 * bump(w, b + 0.18, 0.07)
                                + 0.45 * bump(w, b + 0.27, 0.05);
                        }
                        acc
                    };
                    add_ear(&mut p, ear_c(t) + 0.12 * win(t, 0.74, 0.95, 0.06), 0.25 * v);
                    p.tail.wave = 1.2 * ear_c(t - 0.02) * win(t, 0.02, 0.98, 0.04);
                    p.tail.phase = TAU * 8.0 * t;
                    p.eyes.happy = base.eyes.happy;
                    p.fx = base.fx;
                    p
                }
                ClipId::SpinFall => {
                    let mut p = eval_clip(ClipId::SpinFall, t, yaw);
                    let l = smoothstep(0.5, 0.57, t) * (1.0 - smoothstep(0.86, 0.91, t));
                    let q = win(t, 0.07, 0.46, 0.08);
                    let v = 0.3 * sin_tau((t - 0.64) / 0.115) * win(t, 0.62, 0.86, 0.05);
                    p.root.pivot_y = 20.0 * smoothstep(0.0, 0.05, t) * (1.0 - smoothstep(0.95, 1.0, t));
                    p.root.y *= 1.0 - l;
                    for leg in ALL_LEGS {
                        let g = p.leg_mut(leg);
                        if g.y < 0.0 {
                            g.y *= 0.6;
                        }
                        g.x *= 1.0 - 0.3 * l;
                        g.z *= 1.0 - 0.15 * l;
                    }
                    add_ear(&mut p, 0.35 * q + 0.5 * l + v, q + 0.25 * l);
                    p.tail.wave = 0.2 * q + v;
                    p.tail.phase = 0.0;
                    p.tail.ground = 1.0;
                    p
                }
                ClipId::Roll => {
                    let mut p = pose_roll(0.0);
                    p.root.pivot_y = 21.0;
                    p.root.pitch = TAU * t;
                    p.root.y = 0.0;
                    p.pelvis.y = 23.5;
                    p.pelvis.z = -4.0;
                    p.chest.y = 25.5;
                    p.chest.z = 3.0;
                    p.head.y = 24.0;
                    p.head.z = 5.0;
                    p.head.pitch = 22.0 * DEG;
                    p.ear_l = EarPose {
                        pitch: 1.95,
                        splay: -0.05,
                    };
                    p.ear_r = EarPose {
                        pitch: 1.95,
                        splay: -0.05,
                    };
                    p.shadow.scale = 1.0;
                    p.tail.wave = 1.3;
                    p.tail.phase = 0.0;
                    p.tail.ground = 0.0;
                    p.leg_fl.x = 7.0;
                    p.leg_fl.y = 9.0;
                    p.leg_fl.z = 10.0;
                    p.leg_fr.x = -7.0;
                    p.leg_fr.y = 9.0;
                    p.leg_fr.z = 10.0;
                    p.leg_bl.x = 9.0;
                    p.leg_bl.y = 8.0;
                    p.leg_bl.z = 0.0;
                    p.leg_br.x = -9.0;
                    p.leg_br.y = 8.0;
                    p.leg_br.z = 0.0;
                    p
                }
                ClipId::Meow => {
                    let mut p = pose_idle(0.0);
                    apply_scream_for(AnimalId::Rabbit, &mut p, meow_at(t), 1.0, t * 1.1);
                    p.tail.phase = TAU * 3.0 * t;
                    p
                }
                ClipId::Stretch => stretch_at_for(AnimalId::Rabbit, t, 0.0),
            }
        }
    }
}
