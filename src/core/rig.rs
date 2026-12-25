use std::f64::consts::SQRT_2;

use super::animals::{
    adapt_pose_for_rig, animal_body_lumps, animal_ear_slices, animal_skull_chains,
};
use super::coats::{AnimalId, AnimalSpec};
use super::math::{Proj2, TAU, Vec3, clamp, cos_e, lerp, project, sin_e, smoothstep};
use super::pose::{ALL_LEGS, CatPose, EarPose, LegPose, RootPose};

pub const PART_BODY: u8 = 0;
pub const PART_LEG_FL: u8 = 1;
pub const PART_LEG_FR: u8 = 2;
pub const PART_LEG_BL: u8 = 3;
pub const PART_LEG_BR: u8 = 4;
pub const PART_TAIL: u8 = 5;
pub const PART_SKULL: u8 = 6;
pub const PART_EAR_L: u8 = 7;
pub const PART_EAR_R: u8 = 8;

const MAX_PRIMS: usize = 260;
pub const DIR_N: usize = 48;
const SDF_PAD: f64 = 7.0;
const SDF_INF: f32 = 30.0;
const SHADOW_LX: f64 = 0.34;
const SHADOW_LZ: f64 = 0.13;
const SHADOW_H: f64 = 34.0;
const EAR_TIP_X: f64 = 15.5;
const EAR_TIP_Y: f64 = 41.0;
const EAR_TIP_Z: f64 = -2.5;
const EAR_H: f64 = 25.0;

#[derive(Debug, Clone, Copy)]
pub struct RootFrame {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub pivot_y: f64,
    pub lift: f64,
    pub kx: f64,
    pub sq: f64,
    cy: f64,
    sy: f64,
    cp: f64,
    sp: f64,
    cr: f64,
    sr: f64,
}

impl RootFrame {
    pub fn from_root(r: &RootPose) -> Self {
        let sq = clamp(r.squash, 0.4, 2.0);
        let kx = 1.0 / sq.sqrt();
        Self {
            x: r.x,
            y: r.y,
            z: r.z,
            pivot_y: r.pivot_y,
            lift: 0.0,
            kx,
            sq,
            cy: r.yaw.cos(),
            sy: r.yaw.sin(),
            cp: r.pitch.cos(),
            sp: r.pitch.sin(),
            cr: r.roll.cos(),
            sr: r.roll.sin(),
        }
    }

    #[inline]
    fn rot(&self, p: f64, t: f64, r: f64) -> Vec3 {
        let ia = p * self.cr - t * self.sr;
        let w = p * self.sr + t * self.cr;
        let b = w * self.cp - r * self.sp;
        let qa = w * self.sp + r * self.cp;
        Vec3::new(ia * self.cy + qa * self.sy, b, -ia * self.sy + qa * self.cy)
    }

    #[inline]
    pub fn dir(&self, v: Vec3) -> Vec3 {
        self.rot(v.x, v.y, v.z)
    }

    #[inline]
    pub fn vec(&self, v: Vec3) -> Vec3 {
        self.rot(v.x * self.kx, v.y * self.sq, v.z * self.kx)
    }

    #[inline]
    pub fn pt(&self, v: Vec3) -> Vec3 {
        let t = self.rot(v.x * self.kx, v.y * self.sq - self.pivot_y, v.z * self.kx);
        Vec3::new(t.x + self.x, t.y + self.pivot_y + self.y + self.lift, t.z + self.z)
    }
}

#[derive(Debug, Clone, Copy)]
pub struct SolvedLeg {
    pub hip: Vec3,
    pub knee: Vec3,
    pub paw: Vec3,
    pub foot: Vec3,
    pub toe: Vec3,
    pub dir: Vec3,
    pub side: f64,
    pub front: bool,
}

#[derive(Debug, Clone, Copy)]
pub struct SolvedEar {
    pub base: Vec3,
    pub tip: Vec3,
}

#[derive(Debug, Clone, Copy)]
pub struct HeadAxes {
    pub x: Vec3,
    pub y: Vec3,
    pub z: Vec3,
}

#[derive(Debug, Clone)]
pub struct SolvedRig {
    pub root: Vec3,
    pub pelvis: Vec3,
    pub spine: Vec3,
    pub chest: Vec3,
    pub neck: Vec3,
    pub head: Vec3,
    pub ear_l: SolvedEar,
    pub ear_r: SolvedEar,
    pub legs: [SolvedLeg; 4],
    pub tail: Vec<Vec3>,
    pub head_axes: HeadAxes,
    pub frame: RootFrame,
    pub mid: Vec3,
    pub neck_ctl: Vec3,
    pub back: Vec3,
    pub up: f64,
    pub spine_len: f64,
    pub chest_at: usize,
    pub spec: AnimalSpec,
}

impl SolvedRig {
    #[inline]
    pub fn hp(&self, x: f64, y: f64, z: f64) -> Vec3 {
        let a = &self.head_axes;
        Vec3::new(
            self.head.x + a.x.x * x + a.y.x * y + a.z.x * z,
            self.head.y + a.x.y * x + a.y.y * y + a.z.y * z,
            self.head.z + a.x.z * x + a.y.z * y + a.z.z * z,
        )
    }

    #[inline]
    pub fn tail_r(&self, idx: f64) -> f64 {
        let d = &self.spec.dim;
        lerp(d.tail_r0, d.tail_r1, (idx / d.tail_n as f64).powf(0.9))
    }
}

fn solve_2bone(hip: Vec3, target: Vec3, mut l1: f64, mut l2: f64, pole: Vec3) -> (Vec3, Vec3) {
    let mut g = target.sub(hip);
    let mut dist = g.len();
    let max_reach = (l1 + l2) * 0.985;
    let mut paw = target;
    if dist > max_reach {
        let r = (dist / max_reach).min(1.7);
        l1 *= r;
        l2 *= r;
        if dist > max_reach * 1.7 {
            paw = hip.add_scaled(g, max_reach * 1.7 / dist);
            g = paw.sub(hip);
            dist = max_reach * 1.7;
        }
    }
    let dir = g.normalize(Vec3::new(0.0, -1.0, 0.0));
    let c = dist.max((l1 - l2).abs() + 0.5);
    let mut h = pole.add_scaled(dir, -pole.dot(dir));
    if h.len() < 0.05 {
        h = Vec3::new(0.0, 1.0, 0.0).add_scaled(dir, -dir.y);
    }
    h = h.normalize(Vec3::new(0.0, 1.0, 0.0));
    let p = clamp((l1 * l1 - l2 * l2 + c * c) / (2.0 * c), -l1, l1);
    let t = (l1 * l1 - p * p).max(0.0).sqrt();
    let knee = hip.add_scaled(dir, p).add_scaled(h, t);
    (knee, paw)
}

#[derive(Debug, Clone, Copy)]
struct EarSlice {
    x: f64,
    y: f64,
    z: f64,
    hw: f64,
    th: f64,
    a: f64,
    b: f64,
}

fn ear_slice(side: f64, ear: EarPose, y: f64) -> EarSlice {
    let curve = |v: f64, q: f64, p: f64| q * (1.0 - (1.0 - (v / 34.0).min(1.0)).powf(p)).powf(0.86);
    let fo = 1.0 + curve(y, 10.4, 1.9);
    let fi = 1.0 + curve(y, 12.5, 1.6);
    let th = 1.0 + curve(y, 9.5, 1.5);
    let j = smoothstep(-34.0, -10.0, -y);
    let gx = EAR_TIP_X + (fo - fi) * 0.5;
    let gy = EAR_TIP_Y - y;
    let gz = EAR_TIP_Z + 0.06 * y;
    let (ex, ey, ez) = (15.0, 13.0, -2.0);
    let h = -ear.pitch * j;
    let p = -ear.splay * j;
    let mut tx = gx - ex;
    let mut ty = gy - ey;
    let mut tz = gz - ez;
    let w = ty * h.cos() - tz * h.sin();
    tz = ty * h.sin() + tz * h.cos();
    ty = w;
    let w2 = tx * p.cos() - ty * p.sin();
    ty = tx * p.sin() + ty * p.cos();
    tx = w2;
    EarSlice {
        x: side * (ex + tx),
        y: ey + ty,
        z: ez + tz,
        hw: (fo + fi) * 0.5,
        th,
        a: h,
        b: side * p,
    }
}

pub fn solve_rig(pose: &CatPose) -> SolvedRig {
    solve_rig_for(AnimalId::Cat, pose).0
}

pub fn solve_rig_for(animal: AnimalId, raw_pose: &CatPose) -> (SolvedRig, CatPose) {
    let pose_owned = adapt_pose_for_rig(animal, raw_pose);
    let pose = &pose_owned;
    let spec = AnimalSpec::for_animal(animal);
    let dim = &spec.dim;
    let mut frame = RootFrame::from_root(&pose.root);
    let pelvis = Vec3::new(pose.pelvis.x, pose.pelvis.y, pose.pelvis.z);
    let chest = Vec3::new(pose.chest.x, pose.chest.y, pose.chest.z);
    let g = chest.sub(pelvis);
    let x_dir = g.normalize(Vec3::new(0.0, 0.0, 1.0));
    let spine_len = g.len();
    let up = smoothstep(0.05, 0.85, x_dir.y);
    let a = Vec3::new(g.x, 0.0, g.z.max(-6.0) + 9.0 + 6.0 * up).normalize(Vec3::new(0.0, 0.0, 1.0));
    let c = Vec3::new(a.z, 0.0, -a.x);
    let hip_offset = |base: Vec3, side: f64, sx: f64, sy: f64, sz: f64, roll: f64| -> Vec3 {
        let cr = roll.cos();
        let sr = roll.sin();
        let cv = side * sx;
        let uv = -sy;
        let dv = cv * cr - uv * sr;
        let gv = cv * sr + uv * cr;
        Vec3::new(base.x, base.y + gv, base.z)
            .add_scaled(c, dv)
            .add_scaled(a, sz)
    };
    let mut p_up = Vec3::new(-a.x * up, 1.0 - up, -a.z * up);
    p_up = p_up.add_scaled(x_dir, -p_up.dot(x_dir)).normalize(Vec3::new(0.0, 1.0, 0.0));
    let arch = clamp(1.5 + (28.0 - spine_len) * 0.35, -2.0, 7.0);
    let mid_local = pelvis.lerp(chest, 0.5).add_scaled(p_up, arch);
    let lift_need = 8.0 - (frame.pt(pelvis).y - pose.root.y).min(frame.pt(chest).y - pose.root.y);
    frame.lift = lift_need.max(0.0);

    // Head axes & floor clamping
    let hw = pose.head;
    let (hy_c, hy_s) = (hw.yaw.cos(), hw.yaw.sin());
    let (hp_c, hp_s) = (hw.pitch.cos(), hw.pitch.sin());
    let (hr_c, hr_s) = (hw.roll.cos(), hw.roll.sin());
    let rot_head = |vx: f64, vy: f64, vz: f64| -> Vec3 {
        let vq = vx * hr_c - vy * hr_s;
        let mq = vx * hr_s + vy * hr_c;
        let jq = mq * hp_c - vz * hp_s;
        let sv = mq * hp_s + vz * hp_c;
        Vec3::new(vq * hy_c + sv * hy_s, jq, -vq * hy_s + sv * hy_c)
    };
    let hs = spec.head_scale;
    let hx = frame.vec(rot_head(hs, 0.0, 0.0));
    let hy = frame.vec(rot_head(0.0, hs, 0.0));
    let hz = frame.vec(rot_head(0.0, 0.0, hs));
    let mut head_w = frame.pt(chest.lerp(Vec3::new(hw.x, hw.y, hw.z), spec.head_pull));
    let sk = dim.skull;
    let head_min_y = ((hx.y * sk[0]).powi(2) + (hy.y * sk[1]).powi(2) + (hz.y * sk[2]).powi(2)).sqrt();
    head_w.y += (head_min_y - (head_w.y - pose.root.y)).max(0.0);
    let hp = |x: f64, y: f64, z: f64| -> Vec3 {
        Vec3::new(
            head_w.x + hx.x * x + hy.x * y + hz.x * z,
            head_w.y + hx.y * x + hy.y * y + hz.y * z,
            head_w.z + hx.z * x + hy.z * y + hz.z * z,
        )
    };

    // Legs 2-bone IK
    let solve_leg = |side: f64, front: bool, lp: LegPose| -> SolvedLeg {
        let mq = if front {
            hip_offset(chest, side, 8.6, 5.0 + up, 1.0 + 9.5 * up, pose.chest.roll)
        } else {
            hip_offset(pelvis, side, 9.2 + 2.0 * up, 5.0 - 4.0 * up, 2.5 * up, pose.pelvis.roll)
        };
        let jq = smoothstep(4.0, 16.0, lp.y);
        let curl = clamp(lp.curl, 0.0, 1.0);
        let cv = Vec3::new(0.1 * side, 0.0, 1.0)
            .add_scaled(a, 0.6)
            .normalize(Vec3::new(0.0, 0.0, 1.0));
        let tgt = Vec3::new(lp.x, lp.y + 4.6, lp.z);
        let uv = tgt.sub(mq).normalize(Vec3::new(0.0, -1.0, 0.0));
        let dv = uv.cross(c);
        let gv = if front { -1.0 } else { 1.0 };
        let pole = Vec3::new(dv.x * gv, dv.y * gv, dv.z * gv)
            .add_scaled(if front { Vec3::new(0.0, 1.0, 0.0) } else { a }, 0.7 * gv * uv.dot(c).powi(2))
            .add_scaled(c, 0.28 * side);
        let (knee, paw) = if front {
            solve_2bone(mq, tgt, dim.upper, dim.fore, pole)
        } else {
            solve_2bone(mq, tgt, dim.thigh, dim.shin, pole)
        };
        let lv = paw
            .sub(knee)
            .normalize(Vec3::new(0.0, -1.0, 0.0))
            .add_scaled(a, if front { 0.9 } else { 0.0 })
            .normalize(Vec3::new(0.0, 0.0, 1.0));
        let mut fv = cv.lerp(lv, jq * 0.85).normalize(cv);
        fv = fv.lerp(Vec3::new(0.0, -1.0, -0.25), curl * 0.8).normalize(cv);
        let mut tv = paw.add_scaled(fv, 1.8);
        tv.y -= 0.2;
        SolvedLeg {
            hip: frame.pt(mq),
            knee: frame.pt(knee),
            paw: frame.pt(paw),
            foot: frame.pt(tv),
            toe: frame.pt(tv.add_scaled(fv, 6.5)),
            dir: fv,
            side,
            front,
        }
    };
    let legs = [
        solve_leg(1.0, true, pose.leg_fl),
        solve_leg(-1.0, true, pose.leg_fr),
        solve_leg(1.0, false, pose.leg_bl),
        solve_leg(-1.0, false, pose.leg_br),
    ];

    // Tail chain
    let tail_o = pose.tail;
    let tail_n = dim.tail_n;
    let seg_len = dim.tail_len / tail_n as f64;
    let mut ma = Vec3::new(-a.x * tail_o.lift.cos(), tail_o.lift.sin(), -a.z * tail_o.lift.cos());
    let mut tu = Vec3::new(a.x * tail_o.lift.sin(), tail_o.lift.cos(), a.z * tail_o.lift.sin());
    ma = ma.rot_axis(Vec3::new(0.0, 1.0, 0.0), -tail_o.side);
    tu = tu.rot_axis(Vec3::new(0.0, 1.0, 0.0), -tail_o.side);
    let tail_root_l = pelvis
        .add_scaled(x_dir, -9.0 - up)
        .add_scaled(a, -3.0 - 7.0 * up)
        .add_scaled(p_up, 3.0 * (1.0 - up));
    ma = frame.dir(ma);
    tu = frame.dir(tu);
    let tail_r = |i: f64| lerp(dim.tail_r0, dim.tail_r1, (i / tail_n as f64).powf(0.9));
    let mut tail = Vec::with_capacity(tail_n + 1);
    let mut t0 = frame.pt(tail_root_l);
    let na_y = pose.root.y;
    let ground = clamp(tail_o.ground, 0.0, 1.0);
    if ground > 0.0 {
        t0.y = t0.y.max(lerp(t0.y, na_y + tail_r(0.0), ground));
    }
    tail.push(t0);

    let init_dir = frame.dir(Vec3::new(-a.x, 0.0, -a.z).rot_axis(Vec3::new(0.0, 1.0, 0.0), -tail_o.side));
    let il = init_dir.x.hypot(init_dir.z);
    let (mut da_x, mut da_z) = if il > 0.05 {
        (init_dir.x / il, init_dir.z / il)
    } else {
        (0.0, 1.0)
    };
    let mut prev_wave = 0.0;
    for yi in 1..=tail_n {
        let ca = tu.cross(ma);
        let sq = yi as f64 / tail_n as f64;
        let vq = tail_o.wave * (tail_o.phase - 3.6 * sq).sin() * (0.15 + 0.85 * sq);
        let mq = tail_o.curl_side / tail_n as f64 + (vq - prev_wave);
        let jq = tail_o.curl_up / tail_n as f64;
        prev_wave = vq;
        let sv = ma
            .add_scaled(ca, -clamp(mq, -1.2, 1.2).tan())
            .normalize(Vec3::new(0.0, 0.0, 1.0));
        let cv = Vec3::new(sv.x * jq.cos(), sv.y * jq.cos(), sv.z * jq.cos()).add_scaled(tu, jq.sin());
        tu = tu
            .add_scaled(sv, -jq.sin() / jq.cos().max(0.2))
            .normalize(Vec3::new(0.0, 1.0, 0.0));
        ma = cv.normalize(Vec3::new(0.0, 0.0, 1.0));
        tu = tu.add_scaled(ma, -tu.dot(ma)).normalize(Vec3::new(0.0, 1.0, 0.0));
        let prev = tail[yi - 1];
        let mut uv = prev.add_scaled(ma, seg_len);
        let floor_y = na_y + tail_r(yi as f64);
        if ground > 0.0 && uv.y < floor_y {
            let gv = uv;
            let fv = tu;
            let kv = ((floor_y - uv.y) / seg_len).min(1.0);
            let lv = lerp(uv.y, floor_y, ground);
            let dy = clamp(lv - prev.y, -seg_len, seg_len);
            let tv = (seg_len * seg_len - dy * dy).max(0.05).sqrt();
            let zv = (0.45 - (ma.x * da_x + ma.z * da_z)).max(0.0);
            let mut zx = ma.x + da_x * zv;
            let mut zz = ma.z + da_z * zv;
            let jl = zx.hypot(zz);
            if jl > 1e-9 {
                zx /= jl;
                zz /= jl;
            }
            uv = Vec3::new(prev.x + zx * tv, lv, prev.z + zz * tv);
            ma = uv.sub(prev).normalize(Vec3::new(0.0, 0.0, 1.0));
            tu = tu.add_scaled(Vec3::new(0.0, 1.0, 0.0), 3.0 * kv * ground);
            tu = tu.add_scaled(ma, -tu.dot(ma)).normalize(Vec3::new(0.0, 1.0, 0.0));
            if ground < 1.0 {
                uv = gv.lerp(uv, ground);
                ma = uv.sub(prev).normalize(Vec3::new(0.0, 0.0, 1.0));
                tu = fv.lerp(tu, ground);
                tu = tu.add_scaled(ma, -tu.dot(ma)).normalize(fv);
            }
        }
        let hl = ma.x.hypot(ma.z);
        let fx = da_x * (1.0 - hl) + ma.x;
        let fz = da_z * (1.0 - hl) + ma.z;
        let fl = fx.hypot(fz);
        if fl > 1e-9 {
            da_x = fx / fl;
            da_z = fz / fl;
        }
        tail.push(uv);
    }

    let neck_ctl_l = chest.add_scaled(x_dir, 6.0);
    let neck_ctl = frame.pt(neck_ctl_l);
    let neck = neck_ctl.lerp(head_w, 0.45);
    let make_ear = |side: f64, e: EarPose| -> SolvedEar {
        if let Some(slices) = animal_ear_slices(animal, side, pose, false) {
            if let (Some(first), Some(last)) = (slices.first(), slices.last()) {
                return SolvedEar {
                    base: hp(last.x, last.y, last.z),
                    tip: hp(first.x, first.y, first.z),
                };
            }
        }
        let tip = ear_slice(side, e, 0.0);
        let base = ear_slice(side, e, EAR_H);
        SolvedEar {
            base: hp(base.x, base.y, base.z),
            tip: hp(tip.x, tip.y, tip.z),
        }
    };

    let rig = SolvedRig {
        root: Vec3::new(pose.root.x, pose.root.y, pose.root.z),
        pelvis: frame.pt(pelvis),
        spine: frame.pt(pelvis.lerp(chest, 0.5).lerp(mid_local, 0.5)),
        chest: frame.pt(chest),
        neck,
        head: head_w,
        ear_l: make_ear(1.0, pose.ear_l),
        ear_r: make_ear(-1.0, pose.ear_r),
        legs,
        tail,
        head_axes: HeadAxes {
            x: hx,
            y: hy,
            z: hz,
        },
        frame,
        mid: frame.pt(mid_local),
        neck_ctl,
        back: frame.dir(p_up),
        up,
        spine_len,
        chest_at: 0,
        spec,
    };
    (rig, pose_owned)
}

#[derive(Debug, Clone, Copy)]
pub struct GroupRange {
    pub part: u8,
    pub a: usize,
    pub b: usize,
    pub rim: u8,
}

/// Reusable workspace for SDF rasterization, depth queries, shadows, and Marching Squares contours.
pub struct RigWorkspace {
    pub dir_cos: [f64; DIR_N],
    pub dir_sin: [f64; DIR_N],

    // Ellipsoid primitive arrays
    pub count: usize,
    pub groups: Vec<GroupRange>,
    pub part: [u8; MAX_PRIMS],
    pub py: [f64; MAX_PRIMS],
    pub cx: [f64; MAX_PRIMS],
    pub cy: [f64; MAX_PRIMS],
    pub cz: [f64; MAX_PRIMS],
    pub c00: [f64; MAX_PRIMS],
    pub c01: [f64; MAX_PRIMS],
    pub c11: [f64; MAX_PRIMS],
    pub r0: [f64; MAX_PRIMS],
    pub r1: [f64; MAX_PRIMS],
    pub i00: [f64; MAX_PRIMS],
    pub i01: [f64; MAX_PRIMS],
    pub i11: [f64; MAX_PRIMS],
    pub d_kx: [f64; MAX_PRIMS],
    pub d_ky: [f64; MAX_PRIMS],
    pub d_rem: [f64; MAX_PRIMS],
    pub r2_bound: [f64; MAX_PRIMS],
    pub r_mean: [f64; MAX_PRIMS],
    // Shadow ellipse params
    pub sh_x: [f64; MAX_PRIMS],
    pub sh_z: [f64; MAX_PRIMS],
    pub sh_00: [f64; MAX_PRIMS],
    pub sh_01: [f64; MAX_PRIMS],
    pub sh_11: [f64; MAX_PRIMS],
    pub sh_min: [f64; MAX_PRIMS],

    // Directional support tables
    pub sup_x: Vec<f64>,
    pub sup_y: Vec<f64>,
    pub sup_d: Vec<f64>,
    pub sup_w: Vec<f64>,

    // 2D SDF grid
    pub gw: usize,
    pub gh: usize,
    pub ox: f64,
    pub oy: f64,
    pub step: f64,
    pub part_sdf: [Vec<f32>; 9],
    pub sdf: Vec<f32>,
    pub sdf_sharp: Vec<f32>,
    pub sdf_tmp: Vec<f32>,
    pub ms_next: Vec<i32>,
}

impl Default for RigWorkspace {
    fn default() -> Self {
        Self::new()
    }
}

impl RigWorkspace {
    pub fn new() -> Self {
        let mut dir_cos = [0.0; DIR_N];
        let mut dir_sin = [0.0; DIR_N];
        for i in 0..DIR_N {
            let a = i as f64 / DIR_N as f64 * TAU;
            dir_cos[i] = a.cos();
            dir_sin[i] = a.sin();
        }
        Self {
            dir_cos,
            dir_sin,
            count: 0,
            groups: Vec::with_capacity(16),
            part: [0; MAX_PRIMS],
            py: [0.0; MAX_PRIMS],
            cx: [0.0; MAX_PRIMS],
            cy: [0.0; MAX_PRIMS],
            cz: [0.0; MAX_PRIMS],
            c00: [0.0; MAX_PRIMS],
            c01: [0.0; MAX_PRIMS],
            c11: [0.0; MAX_PRIMS],
            r0: [0.0; MAX_PRIMS],
            r1: [0.0; MAX_PRIMS],
            i00: [0.0; MAX_PRIMS],
            i01: [0.0; MAX_PRIMS],
            i11: [0.0; MAX_PRIMS],
            d_kx: [0.0; MAX_PRIMS],
            d_ky: [0.0; MAX_PRIMS],
            d_rem: [0.0; MAX_PRIMS],
            r2_bound: [0.0; MAX_PRIMS],
            r_mean: [0.0; MAX_PRIMS],
            sh_x: [0.0; MAX_PRIMS],
            sh_z: [0.0; MAX_PRIMS],
            sh_00: [0.0; MAX_PRIMS],
            sh_01: [0.0; MAX_PRIMS],
            sh_11: [0.0; MAX_PRIMS],
            sh_min: [0.0; MAX_PRIMS],
            sup_x: vec![0.0; MAX_PRIMS * DIR_N],
            sup_y: vec![0.0; MAX_PRIMS * DIR_N],
            sup_d: vec![0.0; MAX_PRIMS * DIR_N],
            sup_w: vec![0.0; MAX_PRIMS * DIR_N],
            gw: 0,
            gh: 0,
            ox: 0.0,
            oy: 0.0,
            step: 1.0,
            part_sdf: std::array::from_fn(|_| Vec::new()),
            sdf: Vec::new(),
            sdf_sharp: Vec::new(),
            sdf_tmp: Vec::new(),
            ms_next: Vec::new(),
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn push_prim(
        &mut self,
        part: u8,
        pos: Vec3,
        mut sxx: f64,
        mut sxy: f64,
        mut sxz: f64,
        mut syy: f64,
        mut syz: f64,
        mut szz: f64,
        floor_y: Option<f64>,
    ) -> usize {
        let a = self.count;
        if a >= MAX_PRIMS {
            return MAX_PRIMS - 1;
        }
        self.count += 1;
        if let Some(fy) = floor_y {
            let e = syy.sqrt();
            let s = pos.y - fy;
            if s < e {
                let u = (s / e).max(0.3);
                let m = u.powf(-0.22);
                sxy *= u * m;
                syz *= u * m;
                syy *= u * u;
                sxx *= m * m;
                sxz *= m * m;
                szz *= m * m;
            }
        }
        let b = sin_e();
        let va = cos_e();
        self.part[a] = part;
        self.py[a] = pos.y;
        self.cx[a] = pos.x;
        self.cy[a] = pos.z * b - pos.y * va;
        self.cz[a] = pos.z * va + pos.y * b;

        let c = sxx;
        let h = sxz * b - sxy * va;
        let p = szz * b * b - 2.0 * syz * b * va + syy * va * va;
        let t = sxz * va + sxy * b;
        let r = szz * b * va + syz * (b * b - va * va) - syy * b * va;
        let ia = szz * va * va + 2.0 * syz * b * va + syy * b * b;

        self.c00[a] = c;
        self.c01[a] = h;
        self.c11[a] = p;
        self.r0[a] = t;
        self.r1[a] = r;
        let det = (c * p - h * h).max(1e-6);
        self.i00[a] = p / det;
        self.i01[a] = -h / det;
        self.i11[a] = c / det;
        self.d_kx[a] = self.i00[a] * t + self.i01[a] * r;
        self.d_ky[a] = self.i01[a] * t + self.i11[a] * r;
        self.d_rem[a] = (ia - (self.d_kx[a] * t + self.d_ky[a] * r)).max(0.0);
        self.r2_bound[a] = c + p;
        self.r_mean[a] = ((c + p) * 0.5).sqrt();

        let exp_h = (-pos.y.max(0.0) / SHADOW_H).exp();
        let qa = SHADOW_LX * exp_h;
        let qi = SHADOW_LZ * exp_h;
        let ii = SHADOW_H * (1.0 - exp_h);
        self.sh_x[a] = pos.x + SHADOW_LX * ii;
        self.sh_z[a] = pos.z + SHADOW_LZ * ii;
        let d00 = sxx + 2.0 * qa * sxy + qa * qa * syy;
        let d01 = sxz + qa * syz + qi * sxy + qa * qi * syy;
        let d11 = szz + 2.0 * qi * syz + qi * qi * syy;
        self.sh_00[a] = d00;
        self.sh_01[a] = d01;
        self.sh_11[a] = d11;
        let avg = (d00 + d11) * 0.5;
        let diff = ((d00 - d11) * 0.5).hypot(d01);
        self.sh_min[a] = (if part >= PART_EAR_L { avg + diff } else { avg - diff }).max(0.0).sqrt();
        a
    }

    pub fn build_primitives(&mut self, rig: &mut SolvedRig, pose: &CatPose, hi: bool) {
        self.count = 0;
        self.groups.clear();
        let f = &rig.frame;
        let up = rig.up;
        let root_y = pose.root.y;
        let ax = f.vec(Vec3::new(1.0, 0.0, 0.0));
        let ay = f.vec(Vec3::new(0.0, 1.0, 0.0));
        let az = f.vec(Vec3::new(0.0, 0.0, 1.0));
        let p = [
            ax.x * ax.x + ay.x * ay.x + az.x * az.x,
            ax.x * ax.y + ay.x * ay.y + az.x * az.y,
            ax.x * ax.z + ay.x * ay.z + az.x * az.z,
            ax.y * ax.y + ay.y * ay.y + az.y * az.y,
            ax.y * ax.z + ay.y * ay.z + az.y * az.z,
            ax.z * ax.z + ay.z * ay.z + az.z * az.z,
        ];
        let push_sphere = |ws: &mut Self, part: u8, pos: Vec3, r: f64, fy: Option<f64>| {
            let r2 = r * r;
            ws.push_prim(
                part,
                pos,
                p[0] * r2,
                p[1] * r2,
                p[2] * r2,
                p[3] * r2,
                p[4] * r2,
                p[5] * r2,
                fy,
            )
        };

        // Torso + neck
        let b0 = self.count;
        let qa = clamp((28.0 / rig.spine_len.max(8.0)).powf(0.25), 0.93, 1.13);
        let body = &rig.spec.body;
        let r_pel = lerp(body.pelvis[0], body.pelvis[1], up) * qa;
        let r_mid = lerp(body.mid[0], body.mid[1], up) * qa;
        let r_ch = lerp(body.chest[0], body.chest[1], up) * qa;
        let r_nk = lerp(body.neck[0], body.neck[1], up);
        let m_steps = if hi { 10 } else { 5 };
        let d_steps = if hi { 8 } else { 3 };
        for n in 0..=m_steps {
            let t = n as f64 / m_steps as f64;
            let r = (1.0 - t) * (1.0 - t) * r_pel + 2.0 * t * (1.0 - t) * r_mid + t * t * r_ch;
            push_sphere(self, PART_BODY, Vec3::bez3(rig.pelvis, rig.mid, rig.chest, t), r, Some(root_y));
        }
        for n in 1..=d_steps {
            let t = n as f64 / d_steps as f64;
            push_sphere(
                self,
                PART_BODY,
                Vec3::bez3(rig.chest, rig.neck_ctl, rig.head, t),
                lerp(r_ch, r_nk, t.sqrt()),
                Some(root_y),
            );
        }
        self.groups.push(GroupRange {
            part: PART_BODY,
            a: b0,
            b: self.count - 1,
            rim: 0,
        });
        rig.chest_at = b0 + m_steps;

        // 4 Legs
        for (oi, _leg_id) in ALL_LEGS.iter().enumerate() {
            let h = rig.legs[oi];
            let anchor = if h.front { rig.chest } else { rig.pelvis };
            let aa = h.hip.lerp(anchor, 0.22);
            let lb = self.count;
            let ma = Vec3::new(
                h.knee.x * 1.7 - (h.hip.x + h.paw.x) * 0.35,
                h.knee.y * 1.7 - (h.hip.y + h.paw.y) * 0.35,
                h.knee.z * 1.7 - (h.hip.z + h.paw.z) * 0.35,
            );
            let rx = if h.front {
                body.front[0]
            } else {
                lerp(body.back[0][0], body.back[0][1], up)
            };
            let rg = if h.front {
                body.front[1]
            } else {
                lerp(body.back[1][0], body.back[1][1], up)
            };
            let rp = body.paw;
            let na = if hi { 8 } else { 4 };
            let part = 1 + oi as u8;
            for di in 0..=na {
                let bq = di as f64 / na as f64;
                let r = (1.0 - bq) * (1.0 - bq) * rx + 2.0 * bq * (1.0 - bq) * rg + bq * bq * rp;
                push_sphere(self, part, Vec3::bez3(aa, ma, h.paw, bq), r, Some(root_y));
            }
            let cq = f.vec(h.dir);
            let k = body.foot[0].powi(2);
            let sa = body.foot[1].powi(2) - k;
            let da = Vec3::new(0.0, 1.0, 0.0)
                .cross(h.dir)
                .normalize(Vec3::new(1.0, 0.0, 0.0));
            let dl = f.vec(da);
            let ka = body.foot[2].powi(2) - k;
            self.push_prim(
                part,
                h.foot,
                p[0] * k + cq.x * cq.x * sa + dl.x * dl.x * ka,
                p[1] * k + cq.x * cq.y * sa + dl.x * dl.y * ka,
                p[2] * k + cq.x * cq.z * sa + dl.x * dl.z * ka,
                p[3] * k + cq.y * cq.y * sa + dl.y * dl.y * ka,
                p[4] * k + cq.y * cq.z * sa + dl.y * dl.z * ka,
                p[5] * k + cq.z * cq.z * sa + dl.z * dl.z * ka,
                Some(root_y),
            );
            self.groups.push(GroupRange {
                part,
                a: lb,
                b: self.count - 1,
                rim: 1,
            });
        }

        // Tail
        let tb = self.count;
        let u = rig.spec.dim.tail_n;
        for n in 0..=u {
            push_sphere(self, PART_TAIL, rig.tail[n], rig.tail_r(n as f64), None);
            if hi && n < u {
                let p0 = rig.tail[n.saturating_sub(1)];
                let p1 = rig.tail[n];
                let p2 = rig.tail[n + 1];
                let p3 = rig.tail[(n + 2).min(u)];
                let mid = Vec3::new(
                    (9.0 * (p1.x + p2.x) - p0.x - p3.x) / 16.0,
                    (9.0 * (p1.y + p2.y) - p0.y - p3.y) / 16.0,
                    (9.0 * (p1.z + p2.z) - p0.z - p3.z) / 16.0,
                );
                push_sphere(self, PART_TAIL, mid, rig.tail_r(n as f64 + 0.5), None);
            }
        }
        self.groups.push(GroupRange {
            part: PART_TAIL,
            a: tb,
            b: self.count - 1,
            rim: 1,
        });

        // Skull
        let k = rig.head_axes;
        let sk = rig.spec.dim.skull;
        let push_ellipsoid =
            |ws: &mut Self, part: u8, pos: Vec3, ex: Vec3, ey: Vec3, ez: Vec3, rx: f64, ry: f64, rz: f64| {
                let nx = rx * rx;
                let ny = ry * ry;
                let nz = rz * rz;
                ws.push_prim(
                    part,
                    pos,
                    ex.x * ex.x * nx + ey.x * ey.x * ny + ez.x * ez.x * nz,
                    ex.x * ex.y * nx + ey.x * ey.y * ny + ez.x * ez.y * nz,
                    ex.x * ex.z * nx + ey.x * ey.z * ny + ez.x * ez.z * nz,
                    ex.y * ex.y * nx + ey.y * ey.y * ny + ez.y * ez.y * nz,
                    ex.y * ex.z * nx + ey.y * ey.z * ny + ez.y * ez.z * nz,
                    ex.z * ex.z * nx + ey.z * ey.z * ny + ez.z * ez.z * nz,
                    None,
                )
            };
        let sb = self.count;
        push_ellipsoid(self, PART_SKULL, rig.head, k.x, k.y, k.z, sk[0], sk[1], sk[2]);
        self.groups.push(GroupRange {
            part: PART_SKULL,
            a: sb,
            b: self.count - 1,
            rim: 2,
        });
        for chain in animal_skull_chains(rig.spec.id, pose) {
            if chain.is_empty() {
                continue;
            }
            let cb = self.count;
            for blob in chain {
                push_ellipsoid(
                    self,
                    PART_SKULL,
                    rig.hp(blob.x, blob.y, blob.z),
                    k.x,
                    k.y,
                    k.z,
                    blob.r[0],
                    blob.r[1],
                    blob.r[2],
                );
            }
            self.groups.push(GroupRange {
                part: PART_SKULL,
                a: cb,
                b: self.count - 1,
                rim: 2,
            });
        }
        for lump_chain in animal_body_lumps(rig.spec.id, rig) {
            if lump_chain.is_empty() {
                continue;
            }
            let lb = self.count;
            for lump in lump_chain {
                push_sphere(
                    self,
                    PART_BODY,
                    lump.p,
                    lump.r,
                    if lump.free { None } else { Some(root_y) },
                );
            }
            self.groups.push(GroupRange {
                part: PART_BODY,
                a: lb,
                b: self.count - 1,
                rim: 0,
            });
        }

        // Ears
        for (part, side, ear) in [
            (PART_EAR_L, 1.0, pose.ear_l),
            (PART_EAR_R, -1.0, pose.ear_r),
        ] {
            let eb = self.count;
            let custom = animal_ear_slices(rig.spec.id, side, pose, hi);
            let is_custom = custom.is_some();
            if let Some(slices) = custom {
                for na in slices {
                    let (ca, sa) = (na.a.cos(), na.a.sin());
                    let (cb, sb2) = (na.b.cos(), na.b.sin());
                    let axis = |ax: f64, ay: f64, az: f64| -> Vec3 {
                        let qv = ay * ca - az * sa;
                        let hv = ay * sa + az * ca;
                        let yq = ax * cb - qv * sb2;
                        let ca2 = ax * sb2 + qv * cb;
                        Vec3::new(
                            k.x.x * yq + k.y.x * ca2 + k.z.x * hv,
                            k.x.y * yq + k.y.y * ca2 + k.z.y * hv,
                            k.x.z * yq + k.y.z * ca2 + k.z.z * hv,
                        )
                    };
                    push_ellipsoid(
                        self,
                        part,
                        rig.hp(na.x, na.y, na.z),
                        axis(1.0, 0.0, 0.0),
                        axis(0.0, 1.0, 0.0),
                        axis(0.0, 0.0, 1.0),
                        na.hw,
                        na.hh,
                        na.th,
                    );
                }
            } else {
                let ma = if hi { 12 } else { 6 };
                for xi in 0..ma {
                    let ga = xi as f64 / (ma - 1) as f64;
                    let ta = EAR_H * (0.4 * ga + 0.6 * ga * ga);
                    let na = ear_slice(side, ear, ta);
                    let (ca, sa) = (na.a.cos(), na.a.sin());
                    let (cb, sb2) = (na.b.cos(), na.b.sin());
                    let axis = |ax: f64, ay: f64, az: f64| -> Vec3 {
                        let qv = ay * ca - az * sa;
                        let hv = ay * sa + az * ca;
                        let yq = ax * cb - qv * sb2;
                        let ca2 = ax * sb2 + qv * cb;
                        Vec3::new(
                            k.x.x * yq + k.y.x * ca2 + k.z.x * hv,
                            k.x.y * yq + k.y.y * ca2 + k.z.y * hv,
                            k.x.z * yq + k.y.z * ca2 + k.z.z * hv,
                        )
                    };
                    push_ellipsoid(
                        self,
                        part,
                        rig.hp(na.x, na.y, na.z),
                        axis(1.0, 0.0, 0.0),
                        axis(0.0, 1.0, 0.0),
                        axis(0.0, 0.0, 1.0),
                        na.hw,
                        1.0 + 0.03 * ta,
                        na.th,
                    );
                }
            }
            self.groups.push(GroupRange {
                part,
                a: eb,
                b: self.count - 1,
                rim: 3,
            });
            if !(is_custom && rig.spec.ear_loose) {
                let eb2 = self.count - 1;
                push_ellipsoid(
                    self,
                    PART_SKULL,
                    rig.head,
                    k.x,
                    k.y,
                    k.z,
                    sk[0] * 0.995,
                    sk[1] * 0.995,
                    sk[2] * 0.995,
                );
                self.groups.push(GroupRange {
                    part,
                    a: eb2,
                    b: self.count - 1,
                    rim: 0,
                });
            }
        }
    }

    pub fn precompute_supports(&mut self, dir_step: usize) {
        for q in 0..self.count {
            let y = self.c00[q];
            let f = self.c01[q];
            let j = self.c11[q];
            let gx = self.cx[q];
            let gy = self.cy[q];
            let base = q * DIR_N;
            let mut e = 0;
            while e < DIR_N {
                let a = self.dir_cos[e];
                let c = self.dir_sin[e];
                let h = y * a + f * c;
                let p = f * a + j * c;
                let t = (h * a + p * c).sqrt();
                self.sup_x[base + e] = gx + h / t;
                self.sup_y[base + e] = gy + p / t;
                self.sup_d[base + e] = gx * a + gy * c + t;
                e += dir_step;
            }
        }
    }

    pub fn depth_at(&self, x: f64, y: f64, skip_mask: u32) -> f64 {
        let mut best = -1e9_f64;
        for j in 0..self.count {
            if (skip_mask >> self.part[j]) & 1 != 0 {
                continue;
            }
            let gx = x - self.cx[j];
            let gy = y - self.cy[j];
            if gx * gx + gy * gy > self.r2_bound[j] {
                continue;
            }
            let a = 1.0 - (gx * gx * self.i00[j] + 2.0 * gx * gy * self.i01[j] + gy * gy * self.i11[j]);
            if a <= 0.0 {
                continue;
            }
            let e = self.cz[j] + self.d_kx[j] * gx + self.d_ky[j] * gy + (a * self.d_rem[j]).sqrt();
            if e > best {
                best = e;
            }
        }
        best
    }

    fn alloc_grid(&mut self, eff_scale: f64) {
        let mut x0 = 1e9_f64;
        let mut y0 = 1e9_f64;
        let mut x1 = -1e9_f64;
        let mut y1 = -1e9_f64;
        for i in 0..self.count {
            let rx = self.c00[i].sqrt();
            let ry = self.c11[i].sqrt();
            x0 = x0.min(self.cx[i] - rx);
            x1 = x1.max(self.cx[i] + rx);
            y0 = y0.min(self.cy[i] - ry);
            y1 = y1.max(self.cy[i] + ry);
        }
        self.step = if eff_scale > 3.0 {
            0.55
        } else {
            clamp(3.2 / eff_scale, 1.0, 1.25)
        };
        self.ox = ((x0 - SDF_PAD) / self.step).floor() * self.step;
        self.oy = ((y0 - SDF_PAD) / self.step).floor() * self.step;
        self.gw = ((x1 + SDF_PAD - self.ox) / self.step).ceil() as usize + 1;
        self.gh = ((y1 + SDF_PAD - self.oy) / self.step).ceil() as usize + 1;
        let total = self.gw * self.gh;
        if total > self.sdf.len() {
            let cap = (total as f64 * 1.3).ceil() as usize;
            for p in &mut self.part_sdf {
                p.resize(cap, SDF_INF);
            }
            self.sdf.resize(cap, SDF_INF);
            self.sdf_sharp.resize(cap, SDF_INF);
            self.sdf_tmp.resize(cap, 0.0);
            self.ms_next.resize(cap * 2, -1);
        }
    }

    fn raster_capsule_sdf(
        &mut self,
        part_idx: usize,
        p0: usize,
        p1: usize,
        dir_step: usize,
        smooth_k: f64,
        shrink: f64,
    ) {
        let b0 = p0 * DIR_N;
        let b1 = p1 * DIR_N;
        let mut e_arr = [0.0_f64; DIR_N];
        let mut d = 0;
        while d < DIR_N {
            e_arr[d] = self.sup_d[b0 + d].max(self.sup_d[b1 + d]) - shrink;
            d += dir_step;
        }
        let step = self.step;
        let ox = self.ox;
        let oy = self.oy;
        let gw = self.gw;
        let gh = self.gh;
        let a = DIR_N / 8;

        let c_lo = (((-e_arr[DIR_N / 2] - SDF_PAD - ox) / step).floor() as isize).max(0) as usize;
        let c_hi = ((((e_arr[0] + SDF_PAD - ox) / step).ceil() as isize).min(gw as isize - 1)).max(0) as usize;
        let r_lo = (((-e_arr[DIR_N * 3 / 4] - SDF_PAD - oy) / step).floor() as isize).max(0) as usize;
        let r_hi = ((((e_arr[DIR_N / 4] + SDF_PAD - oy) / step).ceil() as isize).min(gh as isize - 1)).max(0) as usize;

        let (r0, r1, r2, r3, r4, r5, r6, r7) = (
            e_arr[0],
            e_arr[a],
            e_arr[2 * a],
            e_arr[3 * a],
            e_arr[4 * a],
            e_arr[5 * a],
            e_arr[6 * a],
            e_arr[7 * a],
        );
        let sx = (self.cx[p0] + self.cx[p1]) * 0.5;
        let sy = (self.cy[p0] + self.cy[p1]) * 0.5;
        let max_r0 = (self.c00[p0].max(self.c11[p0]) + self.c01[p0].abs()).sqrt();
        let max_r1 = (self.c00[p1].max(self.c11[p1]) + self.c01[p1].abs()).sqrt();
        let m_rad = max_r0.max(max_r1) + (self.cx[p0] - self.cx[p1]).hypot(self.cy[p0] - self.cy[p1]) * 0.5 - shrink;
        let inv_sqrt2 = 1.0 / SQRT_2;

        let buf = &mut self.part_sdf[part_idx];
        for row in r_lo..=r_hi {
            let u = oy + row as f64 * step;
            let dy2 = (u - sy) * (u - sy);
            let row_off = row * gw;
            for col in c_lo..=c_hi {
                let v = ox + col as f64 * step;
                let idx = row_off + col;
                let cur = buf[idx] as f64;
                if cur < -7.0 {
                    continue;
                }
                let aa = m_rad + (cur + smooth_k).min(SDF_PAD);
                if aa < 0.0 || (v - sx) * (v - sx) + dy2 > aa * aa {
                    continue;
                }
                let n_diag = (v + u) * inv_sqrt2;
                let o_diag = (u - v) * inv_sqrt2;
                let mut best = v - r0;
                let mut bi = 0usize;
                let mut cand = n_diag - r1;
                if cand > best { best = cand; bi = a; }
                cand = u - r2;
                if cand > best { best = cand; bi = 2 * a; }
                cand = o_diag - r3;
                if cand > best { best = cand; bi = 3 * a; }
                cand = -v - r4;
                if cand > best { best = cand; bi = 4 * a; }
                cand = -n_diag - r5;
                if cand > best { best = cand; bi = 5 * a; }
                cand = -u - r6;
                if cand > best { best = cand; bi = 6 * a; }
                cand = -o_diag - r7;
                if cand > best { best = cand; bi = 7 * a; }
                if best > cur + smooth_k || best > SDF_PAD {
                    continue;
                }
                let next_i = if bi + dir_step == DIR_N { 0 } else { bi + dir_step };
                let prev_i = if bi == 0 { DIR_N - dir_step } else { bi - dir_step };
                let mut ga = v * self.dir_cos[next_i] + u * self.dir_sin[next_i] - e_arr[next_i];
                let mut ta = v * self.dir_cos[prev_i] + u * self.dir_sin[prev_i] - e_arr[prev_i];
                if ga > best {
                    loop {
                        ta = best;
                        best = ga;
                        bi = if bi + dir_step == DIR_N { 0 } else { bi + dir_step };
                        let ni = if bi + dir_step == DIR_N { 0 } else { bi + dir_step };
                        ga = v * self.dir_cos[ni] + u * self.dir_sin[ni] - e_arr[ni];
                        if ga <= best {
                            break;
                        }
                    }
                } else {
                    while ta > best {
                        ga = best;
                        best = ta;
                        bi = if bi == 0 { DIR_N - dir_step } else { bi - dir_step };
                        let pi = if bi == 0 { DIR_N - dir_step } else { bi - dir_step };
                        ta = v * self.dir_cos[pi] + u * self.dir_sin[pi] - e_arr[pi];
                    }
                }
                let denom = 2.0 * best - ta - ga;
                if denom > 1e-6 {
                    best += (ga - ta) * (ga - ta) / (8.0 * denom);
                }
                if smooth_k > 0.0 {
                    let h = (smooth_k - (best - cur).abs()).max(0.0) / smooth_k;
                    buf[idx] = (best.min(cur) - h * h * smooth_k * 0.25) as f32;
                } else if best < cur {
                    buf[idx] = best as f32;
                }
            }
        }
    }

    pub fn part_bbox(&self, part: u8) -> [usize; 4] {
        let mut x0 = 1e9_f64;
        let mut y0 = 1e9_f64;
        let mut x1 = -1e9_f64;
        let mut y1 = -1e9_f64;
        for g in 0..self.count {
            if self.part[g] == part || (part >= PART_EAR_L && self.part[g] == PART_SKULL) {
                let rad = self.r_mean[g] * 1.5 + 4.0;
                x0 = x0.min(self.cx[g] - rad);
                x1 = x1.max(self.cx[g] + rad);
                y0 = y0.min(self.cy[g] - rad);
                y1 = y1.max(self.cy[g] + rad);
            }
        }
        [
            (((x0 - self.ox) / self.step).floor() as isize).max(0) as usize,
            (((y0 - self.oy) / self.step).floor() as isize).max(0) as usize,
            ((((x1 - self.ox) / self.step).ceil() as isize).min(self.gw as isize - 1)).max(0) as usize,
            ((((y1 - self.oy) / self.step).ceil() as isize).min(self.gh as isize - 1)).max(0) as usize,
        ]
    }

    fn blur_field(field: &mut [f32], tmp: &mut [f32], gw: usize, passes: usize, bbox: [usize; 4]) {
        let [x0, y0, x1, y1] = bbox;
        if x1 <= x0 || y1 <= y0 {
            return;
        }
        for _ in 0..passes {
            for y in y0..=y1 {
                let e = y * gw + x0;
                let a = y * gw + x1;
                tmp[e] = field[e];
                tmp[a] = field[a];
                for c in (e + 1)..a {
                    tmp[c] = (field[c - 1] + 2.0 * field[c] + field[c + 1]) * 0.25;
                }
            }
            for y in (y0 + 1)..y1 {
                let e = y * gw + x0;
                let a = y * gw + x1;
                for c in e..=a {
                    field[c] = (tmp[c - gw] + 2.0 * tmp[c] + tmp[c + gw]) * 0.25;
                }
            }
        }
    }

    pub fn build_sdf(&mut self, eff_scale: f64, dir_step: usize, rig: &SolvedRig, pose: &CatPose) {
        self.alloc_grid(eff_scale);
        let total = self.gw * self.gh;
        let mut seen = [false; 9];
        let groups = self.groups.clone();
        for grp in &groups {
            let pid = grp.part as usize;
            if !seen[pid] {
                seen[pid] = true;
                self.part_sdf[pid][..total].fill(SDF_INF);
            }
            let end = grp.b.max(grp.a + 1);
            let is_leg = grp.rim == 1 && grp.part != PART_TAIL;
            for u in grp.a..end {
                let k = if is_leg && u == end - 1 { 2.5 } else { 0.0 };
                self.raster_capsule_sdf(pid, u, (u + 1).min(grp.b), dir_step, k, 0.0);
            }
        }

        // Belly crouch blend
        let root_y = pose.root.y;
        let up = rig.up;
        let crouch =
            (1.0 - smoothstep(17.0, 24.0, rig.pelvis.y - root_y)) * (1.0 - smoothstep(0.2, 0.6, pose.root.roll.abs()));
        if crouch > 0.02 {
            let feet: Vec<(usize, f64)> = groups
                .iter()
                .filter(|g| g.rim == 1 && g.part != PART_TAIL)
                .map(|g| (g.b, (self.py[g.b] - root_y - 5.0).max(0.0)))
                .collect();
            if feet.len() >= 4 {
                for i in 0..4 {
                    for j in (i + 1)..4 {
                        self.raster_capsule_sdf(
                            PART_BODY as usize,
                            feet[i].0,
                            feet[j].0,
                            dir_step,
                            0.0,
                            14.0 * (1.0 - crouch) + 1.2 * feet[i].1.max(feet[j].1),
                        );
                    }
                    if i < 2 && up > 0.05 {
                        self.raster_capsule_sdf(
                            PART_BODY as usize,
                            rig.chest_at,
                            feet[i].0,
                            dir_step,
                            0.0,
                            14.0 * (1.0 - crouch * up) + 1.2 * feet[i].1,
                        );
                    }
                }
            }
        }

        let leg_k = (0.5 + 4.5 * (1.0 - crouch)) as f32;
        let passes = |r: f64| (2.0 * r * r / (self.step * self.step)).round() as usize;
        let leg_passes = passes(1.1);
        for pid in 1..=4 {
            if seen[pid] {
                let bb = self.part_bbox(pid as u8);
                Self::blur_field(&mut self.part_sdf[pid], &mut self.sdf_tmp, self.gw, leg_passes, bb);
            }
        }
        let smin = |a: f32, b: f32, k: f32| -> f32 {
            let s = k - (a - b).abs();
            a.min(b) - if s > 0.0 { s * s / k * 0.25 } else { 0.0 }
        };
        let ear_melt = rig.spec.ear_melt as f32;
        for i in 0..total {
            let body = self.part_sdf[PART_BODY as usize][i];
            let skull = self.part_sdf[PART_SKULL as usize][i];
            let mut e = smin(body, skull, 4.0);
            for pid in 1..=4 {
                let u = smin(body, self.part_sdf[pid][i], leg_k);
                if u < e {
                    e = u;
                }
            }
            let ears = self.part_sdf[PART_EAR_L as usize][i].min(self.part_sdf[PART_EAR_R as usize][i]);
            self.sdf[i] = e.min(smin(skull, ears, ear_melt));
        }
        self.sdf_sharp[..total].copy_from_slice(&self.sdf[..total]);
        let full_bb = [0, 0, self.gw - 1, self.gh - 1];
        Self::blur_field(&mut self.sdf, &mut self.sdf_tmp, self.gw, passes(1.7), full_bb);

        let ear_l = project(rig.ear_l.tip);
        let ear_r = project(rig.ear_r.tip);
        let mut idx = 0usize;
        for row in 0..self.gh {
            let u = self.oy + row as f64 * self.step;
            for col in 0..self.gw {
                let s = self.ox + col as f64 * self.step;
                let d1 = (s - ear_l.x) * (s - ear_l.x) + (u - ear_l.y) * (u - ear_l.y);
                let d2 = (s - ear_r.x) * (s - ear_r.x) + (u - ear_r.y) * (u - ear_r.y);
                let d = d1.min(d2);
                if d < 144.0 {
                    let w = smoothstep(4.0, 12.0, d.sqrt()) as f32;
                    self.sdf[idx] = self.sdf_sharp[idx] + (self.sdf[idx] - self.sdf_sharp[idx]) * w;
                }
                self.sdf[idx] = smin(self.sdf[idx], self.part_sdf[PART_TAIL as usize][idx], 5.0);
                idx += 1;
            }
        }
        Self::blur_field(&mut self.sdf, &mut self.sdf_tmp, self.gw, 1, full_bb);
    }

    /// Marching Squares contour extraction (returns flat [x0,y0, x1,y1, ...] loops).
    pub fn extract_contours(
        &mut self,
        field_sel: Option<usize>,
        iso: f32,
        smooth_iters: usize,
        bbox: Option<[usize; 4]>,
    ) -> Vec<Vec<f64>> {
        let gw = self.gw;
        let gh = self.gh;
        let total = gw * gh;
        self.ms_next[..total * 2].fill(-1);
        let [x0, y0, x1, y1] = bbox.unwrap_or([0, 0, gw - 1, gh - 1]);
        let field: &[f32] = match field_sel {
            None => &self.sdf,
            Some(pid) => &self.part_sdf[pid],
        };

        for row in y0..y1 {
            let start = row * gw + x0;
            let end = row * gw + x1;
            for h in start..end {
                let mask = (if field[h] < iso { 1 } else { 0 })
                    | (if field[h + 1] < iso { 2 } else { 0 })
                    | (if field[h + gw + 1] < iso { 4 } else { 0 })
                    | (if field[h + gw] < iso { 8 } else { 0 });
                if mask == 0 || mask == 15 {
                    continue;
                }
                let r = (h * 2) as i32;
                let ia = ((h + 1) * 2 + 1) as i32;
                let w = ((h + gw) * 2) as i32;
                let b = (h * 2 + 1) as i32;
                match mask {
                    1 => self.ms_next[b as usize] = r,
                    2 => self.ms_next[r as usize] = ia,
                    3 => self.ms_next[b as usize] = ia,
                    4 => self.ms_next[ia as usize] = w,
                    6 => self.ms_next[r as usize] = w,
                    7 => self.ms_next[b as usize] = w,
                    8 => self.ms_next[w as usize] = b,
                    9 => self.ms_next[w as usize] = r,
                    11 => self.ms_next[w as usize] = ia,
                    12 => self.ms_next[ia as usize] = b,
                    13 => self.ms_next[ia as usize] = r,
                    14 => self.ms_next[r as usize] = b,
                    5 => {
                        self.ms_next[b as usize] = r;
                        self.ms_next[ia as usize] = w;
                    }
                    10 => {
                        self.ms_next[r as usize] = ia;
                        self.ms_next[w as usize] = b;
                    }
                    _ => {}
                }
            }
        }

        let mut loops = Vec::new();
        let c_start = y0 * gw * 2;
        let c_end = total.min((y1 + 1) * gw) * 2;
        for c in c_start..c_end {
            if self.ms_next[c] < 0 {
                continue;
            }
            let mut poly = Vec::new();
            let mut t = c as i32;
            while t >= 0 && self.ms_next[t as usize] >= 0 {
                let r = (t >> 1) as usize;
                let ia = (t & 1) != 0;
                let va = field[r] as f64;
                let vb = field[if ia { r + gw } else { r + 1 }] as f64;
                let frac_t = clamp((iso as f64 - va) / (vb - va), 0.0, 1.0);
                let gx = r % gw;
                let gy = r / gw;
                poly.push(self.ox + (gx as f64 + if ia { 0.0 } else { frac_t }) * self.step);
                poly.push(self.oy + (gy as f64 + if ia { frac_t } else { 0.0 }) * self.step);
                let nxt = self.ms_next[t as usize];
                self.ms_next[t as usize] = -1;
                t = nxt;
            }
            if poly.len() < 12 {
                continue;
            }
            for _ in 0..smooth_iters {
                let len = poly.len();
                let mut next = vec![0.0; len];
                for i in 0..len {
                    next[i] = (poly[(i + len - 2) % len] + 2.0 * poly[i] + poly[(i + 2) % len]) * 0.25;
                }
                poly = next;
            }
            loops.push(poly);
        }
        loops
    }
}

#[derive(Debug, Clone, Copy)]
pub struct DecalPt {
    pub u: f64,
    pub v: f64,
    pub f: f64,
    pub ok: bool,
}

pub struct SkullDecal<'a> {
    rig: &'a SolvedRig,
    ws: &'a RigWorkspace,
    h: Vec3,
    ia: Vec3,
    w: Vec3,
    depth_bias: f64,
}

impl<'a> SkullDecal<'a> {
    pub fn new(rig: &'a SolvedRig, ws: &'a RigWorkspace, az: f64, el: f64, depth_bias: f64) -> Self {
        let sk = rig.spec.dim.skull;
        let a = az.sin() * el.cos();
        let e = el.sin();
        let ca = az.cos() * el.cos();
        let inv = 1.0 / ((a / sk[0]).powi(2) + (e / sk[1]).powi(2) + (ca / sk[2]).powi(2)).sqrt();
        let h = Vec3::new(a * inv, e * inv, ca * inv);
        let r = Vec3::new(h.x / (sk[0] * sk[0]), h.y / (sk[1] * sk[1]), h.z / (sk[2] * sk[2]))
            .normalize(Vec3::new(0.0, 0.0, 1.0));
        let ia = Vec3::new(r.z, 0.0, -r.x).normalize(Vec3::new(1.0, 0.0, 0.0));
        let w = r.cross(ia);
        Self {
            rig,
            ws,
            h,
            ia,
            w,
            depth_bias,
        }
    }

    pub fn eval(&self, b: f64, qa: f64) -> DecalPt {
        let sk = self.rig.spec.dim.skull;
        let mut x = self.h.x + self.ia.x * b + self.w.x * qa;
        let mut y = self.h.y + self.ia.y * b + self.w.y * qa;
        let mut z = self.h.z + self.ia.z * b + self.w.z * qa;
        let s = 1.0 / ((x / sk[0]).powi(2) + (y / sk[1]).powi(2) + (z / sk[2]).powi(2)).sqrt();
        x *= s;
        y *= s;
        z *= s;
        let u = x / (sk[0] * sk[0]);
        let m = y / (sk[1] * sk[1]);
        let d = z / (sk[2] * sk[2]);
        let ul = (u * u + m * m + d * d).sqrt();
        let ax = &self.rig.head_axes;
        let ky = ax.x.y * u + ax.y.y * m + ax.z.y * d;
        let kz = ax.x.z * u + ax.y.z * m + ax.z.z * d;
        let v = self.rig.hp(x, y, z);
        let se = sin_e();
        let ce = cos_e();
        let f = (ky * se + kz * ce) / ul / self.rig.spec.head_scale;
        let pu = v.x;
        let pv = v.z * se - v.y * ce;
        let depth = v.z * ce + v.y * se;
        DecalPt {
            u: pu,
            v: pv,
            f,
            ok: f > 0.06 && self.ws.depth_at(pu, pv, 1 << PART_SKULL) < depth + self.depth_bias,
        }
    }
}

pub fn prepare_shadows(ws: &mut RigWorkspace, pose: &CatPose, scale: f64) {
    let rx = pose.root.x;
    let rz = pose.root.z;
    for a in 0..ws.count {
        let base = a * DIR_N;
        let h = rx + (ws.sh_x[a] - rx) * scale;
        let p = rz + (ws.sh_z[a] - rz) * scale;
        let t = ws.sh_00[a] * scale * scale;
        let r = ws.sh_01[a] * scale * scale;
        let ia = ws.sh_11[a] * scale * scale;
        let mut w = 0;
        while w < DIR_N {
            let b = ws.dir_cos[w];
            let qa = ws.dir_sin[w];
            let i = t * b + r * qa;
            let ii = r * b + ia * qa;
            let e = (i * b + ii * qa).sqrt();
            ws.sup_x[base + w] = h + i / e;
            ws.sup_y[base + w] = p + ii / e;
            ws.sup_d[base + w] = h * b + p * qa + e;
            ws.sup_w[base + w] = e * 0.95;
            w += 4;
        }
    }
}

pub fn eval_rim_segments(ws: &mut RigWorkspace, rig: &SolvedRig, eff_scale: f64) -> Vec<Vec<(f64, f64)>> {
    let f_w = (1.0 / eff_scale).max(0.85);
    let groups = ws.groups.clone();
    let mut polys = Vec::new();
    for grp in &groups {
        if grp.rim == 0 {
            continue;
        }
        let g = grp.rim;
        let x_bit = 1u32 << grp.part;
        let skip_mask = if g == 1 {
            x_bit
        } else if g == 2 {
            x_bit | (1 << PART_EAR_L) | (1 << PART_EAR_R)
        } else {
            x_bit | (1 << PART_SKULL)
        };
        let e_lo = if g == 3 { 5.0 } else if g == 2 { 0.8 } else { 0.6 };
        let e_hi = if g == 3 { 14.0 } else if g == 2 { 5.0 } else { 3.6 };
        let ear_tip: Option<Proj2> = if g == 3 {
            Some(project(if grp.part == PART_EAR_L {
                rig.ear_l.tip
            } else {
                rig.ear_r.tip
            }))
        } else {
            None
        };
        let bb = ws.part_bbox(grp.part);
        let loops = ws.extract_contours(Some(grp.part as usize), 0.0, 3, Some(bb));
        for h in loops {
            let p = h.len() / 2;
            let mut t_arr = vec![0.0_f64; p];
            let mut nx = vec![0.0_f64; p];
            let mut ny = vec![0.0_f64; p];
            let mut any_hit = false;
            for i in 0..p {
                let e0 = (i + p - 2) % p;
                let s0 = (i + 2) % p;
                let ux = h[s0 * 2] - h[e0 * 2];
                let uy = h[s0 * 2 + 1] - h[e0 * 2 + 1];
                let dl = ux.hypot(uy).max(1.0);
                nx[i] = uy / dl;
                ny[i] = -ux / dl;
                let px = h[i * 2];
                let py = h[i * 2 + 1];
                let mut f_sum = 0.0;
                let mut w_sum = 0.0;
                for aa in grp.a..=grp.b {
                    let dx = px - ws.cx[aa];
                    let dy = py - ws.cy[aa];
                    let dh = (dx * dx + dy * dy).sqrt() - ws.r_mean[aa];
                    if dh > 12.0 {
                        continue;
                    }
                    let wt = if dh > 0.0 { (-dh / 1.5).exp() } else { 1.0 };
                    f_sum += wt * (ws.cz[aa] + ws.d_kx[aa] * dx + ws.d_ky[aa] * dy);
                    w_sum += wt;
                }
                if w_sum < 1e-9 {
                    continue;
                }
                f_sum /= w_sum;
                let ba = ws.depth_at(px + nx[i] * 0.6, py + ny[i] * 0.6, skip_mask);
                let gx = clamp(((px - ws.ox) / ws.step).round(), 0.0, (ws.gw - 1) as f64) as usize;
                let gy = clamp(((py - ws.oy) / ws.step).round(), 0.0, (ws.gh - 1) as f64) as usize;
                let ua = -(ws.sdf[gy * ws.gw + gx] as f64);
                if ba > -1e8 && ba < f_sum + 0.4 {
                    let ear_fade = match ear_tip {
                        Some(et) => 1.0 - smoothstep(7.0, 15.0, (px - et.x).hypot(py - et.y)),
                        None => 1.0,
                    };
                    let val = smoothstep(e_lo, e_hi, f_sum - ba) * smoothstep(0.8, 2.6, ua) * ear_fade;
                    t_arr[i] = val;
                    if val > 0.0 {
                        any_hit = true;
                    }
                }
            }
            if !any_hit {
                continue;
            }
            let b_rad = ((2.6 / ws.step).round() as usize).max(1);
            let morph = |src: &[f64], is_max: bool| -> Vec<f64> {
                let mut dst = vec![0.0; p];
                for s in 0..p {
                    let mut u = src[s];
                    for m in -(b_rad as isize)..=(b_rad as isize) {
                        let k = ((s as isize + m).rem_euclid(p as isize)) as usize;
                        u = if is_max { u.max(src[k]) } else { u.min(src[k]) };
                    }
                    dst[s] = u;
                }
                dst
            };
            t_arr = morph(&t_arr, true);
            t_arr = morph(&t_arr, false);
            t_arr = morph(&t_arr, false);
            t_arr = morph(&t_arr, true);
            for _ in 0..2 {
                let mut dst = vec![0.0; p];
                let denom = (2 * b_rad + 1) as f64;
                for s in 0..p {
                    let mut acc = 0.0;
                    for m in -(b_rad as isize)..=(b_rad as isize) {
                        let k = ((s as isize + m).rem_euclid(p as isize)) as usize;
                        acc += t_arr[k];
                    }
                    dst[s] = acc / denom;
                }
                t_arr = dst;
            }
            let mut start = 0;
            while start < p && t_arr[start] > 0.04 {
                start += 1;
            }
            if start == p {
                start = 0;
            }
            let mut i = 0;
            while i < p {
                if t_arr[(start + i) % p] <= 0.04 {
                    i += 1;
                    continue;
                }
                let mut e = i;
                let mut seg_len = 0.0;
                let mut max_t = 0.0_f64;
                while e < p && t_arr[(start + e) % p] > 0.04 {
                    let m = (start + e) % p;
                    let d = (m + 1) % p;
                    seg_len += (h[d * 2] - h[m * 2]).hypot(h[d * 2 + 1] - h[m * 2 + 1]);
                    max_t = max_t.max(t_arr[m]);
                    e += 1;
                }
                if seg_len > 9.0 && max_t > 0.45 {
                    let mut poly = Vec::with_capacity((e - i) * 2);
                    for m in i..e {
                        let d = (start + m) % p;
                        poly.push((h[d * 2], h[d * 2 + 1]));
                    }
                    for m in (i..e).rev() {
                        let d = (start + m) % p;
                        let u = t_arr[d] * f_w;
                        poly.push((h[d * 2] - nx[d] * u, h[d * 2 + 1] - ny[d] * u));
                    }
                    polys.push(poly);
                }
                i = e;
            }
        }
    }
    polys
}
