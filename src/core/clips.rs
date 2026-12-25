use std::f64::consts::PI;
use std::sync::OnceLock;

use super::math::{DEG, TAU, bump, clamp, cos_tau, frac, lerp, sin_tau, smoothstep, win};
use super::pose::{ALL_CHANNELS, ALL_LEGS, CatPose, LegId, PoseGroup};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ClipId {
    Idle,
    Walk,
    Run,
    Sit,
    Loading,
    LieDown,
    Sleep,
    Wake,
    PawLeft,
    PawRight,
    PawBoth,
    SpinFall,
    Purr360,
    Stretch,
    Meow,
    Roll,
}

impl ClipId {
    pub const ALL: [ClipId; 16] = [
        Self::Idle,
        Self::Walk,
        Self::Run,
        Self::Sit,
        Self::Loading,
        Self::LieDown,
        Self::Sleep,
        Self::Wake,
        Self::PawLeft,
        Self::PawRight,
        Self::PawBoth,
        Self::SpinFall,
        Self::Purr360,
        Self::Stretch,
        Self::Meow,
        Self::Roll,
    ];

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Idle => "idle",
            Self::Walk => "walk",
            Self::Run => "run",
            Self::Sit => "sit",
            Self::Loading => "loading",
            Self::LieDown => "lieDown",
            Self::Sleep => "sleep",
            Self::Wake => "wake",
            Self::PawLeft => "pawLeft",
            Self::PawRight => "pawRight",
            Self::PawBoth => "pawBoth",
            Self::SpinFall => "spinFall",
            Self::Purr360 => "purr360",
            Self::Stretch => "stretch",
            Self::Meow => "meow",
            Self::Roll => "roll",
        }
    }

    pub const fn duration(self) -> f64 {
        match self {
            Self::Idle => 4.0,
            Self::Walk => 0.72,
            Self::Run => 0.44,
            Self::Sit => 4.0,
            Self::Loading => 3.2,
            Self::LieDown => 2.1,
            Self::Sleep => 3.6,
            Self::Wake => 2.8,
            Self::PawLeft => 0.42,
            Self::PawRight => 0.42,
            Self::PawBoth => 0.52,
            Self::SpinFall => 3.6,
            Self::Purr360 => 2.6,
            Self::Stretch => 2.8,
            Self::Meow => 1.1,
            Self::Roll => 0.64,
        }
    }

    pub const fn is_loop(self) -> bool {
        matches!(
            self,
            Self::Idle
                | Self::Walk
                | Self::Run
                | Self::Sit
                | Self::Loading
                | Self::Sleep
                | Self::Stretch
                | Self::Roll
        )
    }

    pub const fn stride_length(self) -> Option<f64> {
        match self {
            Self::Walk => Some(WALK_STRIDE),
            Self::Run => Some(RUN_STRIDE),
            _ => None,
        }
    }
}

pub const WALK_STRIDE: f64 = 40.0;
pub const WALK_DUTY: f64 = 0.62;
pub const RUN_STRIDE: f64 = 100.0;
pub const RUN_DUTY: f64 = 0.27;
pub const PAW_HIT: f64 = 0.4;
pub const PAW_REACH_X: f64 = 5.0;
pub const PAW_REACH_Z: f64 = 40.0;
pub const DEFAULT_HEADING: f64 = -45.0 * DEG;

pub const MEOW_UP: f64 = 0.17;
pub const MEOW_DOWN: f64 = 0.72;
pub const MEOW_END: f64 = 0.95;

struct HermiteTrack {
    v: Vec<f64>,
    mi: Vec<f64>,
    mo: Vec<f64>,
}

pub(crate) struct PoseSeq {
    times: Vec<f64>,
    tracks: Vec<HermiteTrack>,
    lags: [(PoseGroup, f64); 4],
    lag_count: usize,
}

impl PoseSeq {
    pub(crate) fn new(keyframes: &[(f64, CatPose, bool)], lags: &[(PoseGroup, f64)]) -> Self {
        let n = keyframes.len();
        let times: Vec<f64> = keyframes.iter().map(|k| k.0).collect();
        let packed: Vec<[f64; ALL_CHANNELS]> = keyframes.iter().map(|k| k.1.pack_all()).collect();
        let mut tracks = Vec::with_capacity(ALL_CHANNELS);
        for ch in 0..ALL_CHANNELS {
            let v: Vec<f64> = packed.iter().map(|p| p[ch]).collect();
            let mut slopes = Vec::with_capacity(n - 1);
            for i in 0..n - 1 {
                slopes.push((v[i + 1] - v[i]) / (times[i + 1] - times[i]));
            }
            let mut mi = vec![0.0; n];
            let mut mo = vec![0.0; n];
            for i in 1..n - 1 {
                if keyframes[i].2 {
                    mi[i] = 2.0 * slopes[i - 1];
                    mo[i] = 0.0;
                    continue;
                }
                if slopes[i - 1] * slopes[i] > 0.0 {
                    let dt0 = times[i] - times[i - 1];
                    let dt1 = times[i + 1] - times[i];
                    let w1 = 2.0 * dt1 + dt0;
                    let w2 = dt1 + 2.0 * dt0;
                    let m = (w1 + w2) / (w1 / slopes[i - 1] + w2 / slopes[i]);
                    mi[i] = m;
                    mo[i] = m;
                }
            }
            tracks.push(HermiteTrack { v, mi, mo });
        }
        let mut lag_arr = [(PoseGroup::Root, 0.0); 4];
        let lag_count = lags.len().min(4);
        lag_arr[..lag_count].copy_from_slice(&lags[..lag_count]);
        Self {
            times,
            tracks,
            lags: lag_arr,
            lag_count,
        }
    }

    fn eval_track(&self, ch: usize, t: f64) -> f64 {
        let r = self.times.len();
        let mut seg = 0;
        while seg < r - 2 && t >= self.times[seg + 1] {
            seg += 1;
        }
        let dt = self.times[seg + 1] - self.times[seg];
        let u = clamp((t - self.times[seg]) / dt, 0.0, 1.0);
        let u2 = u * u;
        let u3 = u2 * u;
        let tr = &self.tracks[ch];
        (2.0 * u3 - 3.0 * u2 + 1.0) * tr.v[seg]
            + (u3 - 2.0 * u2 + u) * dt * tr.mo[seg]
            + (3.0 * u2 - 2.0 * u3) * tr.v[seg + 1]
            + (u3 - u2) * dt * tr.mi[seg + 1]
    }

    fn lag_for(&self, g: PoseGroup) -> f64 {
        for i in 0..self.lag_count {
            if self.lags[i].0 == g {
                return self.lags[i].1;
            }
        }
        0.0
    }

    pub(crate) fn eval(&self, t: f64) -> CatPose {
        let mut out = [0.0; ALL_CHANNELS];
        for ch in 0..ALL_CHANNELS {
            let lag = self.lag_for(CatPose::channel_group(ch));
            let tc = if lag != 0.0 {
                clamp(
                    t - lag * smoothstep(0.0, 3.0 * lag, t) * (1.0 - smoothstep(1.0 - 3.0 * lag, 1.0, t)),
                    0.0,
                    1.0,
                )
            } else {
                t
            };
            out[ch] = self.eval_track(ch, tc);
        }
        CatPose::unpack_all(&out)
    }
}

struct ClipTables {
    lie_down: PoseSeq,
    wake: PoseSeq,
    paw_l_turn: PoseSeq,
    paw_l_flat: PoseSeq,
    paw_r_turn: PoseSeq,
    paw_r_flat: PoseSeq,
    paw_both: PoseSeq,
    purr_base: PoseSeq,
    spin_base: PoseSeq,
    spin_integral: Vec<f64>,
}

fn tables() -> &'static ClipTables {
    static TABLES: OnceLock<ClipTables> = OnceLock::new();
    TABLES.get_or_init(build_tables)
}

fn stand_base() -> CatPose {
    let mut p = CatPose::rest();
    p.pelvis.y = 28.0;
    p.pelvis.z = -16.5;
    p.chest.y = 29.5;
    p.chest.z = 14.0;
    p.head.y = 53.0;
    p.head.z = 23.0;
    p
}

fn idle_base() -> CatPose {
    let mut p = stand_base();
    p.tail.lift = 50.0 * DEG;
    p.tail.curl_up = 55.0 * DEG;
    p.tail.side = 0.0;
    p.tail.curl_side = 0.0;
    p
}

fn sit_base() -> CatPose {
    let mut p = CatPose::rest();
    p.pelvis.y = 14.0;
    p.pelvis.z = -6.0;
    p.chest.y = 33.0;
    p.chest.z = 3.5;
    p.head.y = 62.5;
    p.head.z = 12.0;
    p.head.yaw = 0.47;
    p.head.roll = 0.15;
    p.head.pitch = -0.04;
    p.leg_fl.x = 7.5;
    p.leg_fl.z = 18.0;
    p.leg_fr.x = -7.5;
    p.leg_fr.z = 18.0;
    p.leg_bl.x = 16.0;
    p.leg_bl.z = 8.0;
    p.leg_br.x = -16.0;
    p.leg_br.z = 8.0;
    p.tail.lift = 0.0;
    p.tail.side = 2.35;
    p.tail.curl_up = 0.0;
    p.tail.curl_side = -2.1;
    p
}

fn sleep_base() -> CatPose {
    let mut p = CatPose::rest();
    p.pelvis.x = 6.0;
    p.pelvis.y = 12.0;
    p.pelvis.z = -15.0;
    p.chest.x = -2.0;
    p.chest.y = 12.0;
    p.chest.z = 5.0;
    p.head.x = 4.0;
    p.head.y = 14.0;
    p.head.z = 22.0;
    p.head.yaw = 52.0 * DEG;
    p.head.pitch = 10.0 * DEG;
    p.head.roll = 14.0 * DEG;
    p.ear_l.pitch = 8.0 * DEG;
    p.ear_l.splay = 6.0 * DEG;
    p.ear_r.pitch = 8.0 * DEG;
    p.ear_r.splay = 4.0 * DEG;
    p.leg_fl.x = 13.0;
    p.leg_fl.z = 9.0;
    p.leg_fl.curl = 1.0;
    p.leg_fr.x = -4.0;
    p.leg_fr.z = 16.0;
    p.leg_fr.curl = 1.0;
    p.leg_bl.x = 17.0;
    p.leg_bl.z = 1.0;
    p.leg_bl.curl = 0.6;
    p.leg_br.x = -9.0;
    p.leg_br.z = -10.0;
    p.leg_br.curl = 0.6;
    p.tail.lift = -10.0 * DEG;
    p.tail.side = 84.0 * DEG;
    p.tail.curl_up = 0.0;
    p.tail.curl_side = 140.0 * DEG;
    p.eyes.open = 0.0;
    p.shadow.scale = 1.05;
    p
}

fn roll_base() -> CatPose {
    let mut p = CatPose::rest();
    p.root.pivot_y = 22.0;
    p.pelvis.y = 18.0;
    p.pelvis.z = -10.0;
    p.chest.y = 26.0;
    p.chest.z = 0.0;
    p.head.y = 21.0;
    p.head.z = 14.0;
    p.head.pitch = 32.0 * DEG;
    p.leg_fl = super::pose::LegPose {
        x: 7.0,
        y: 3.0,
        z: 6.0,
        curl: 1.0,
    };
    p.leg_fr = super::pose::LegPose {
        x: -7.0,
        y: 3.0,
        z: 6.0,
        curl: 1.0,
    };
    p.leg_bl = super::pose::LegPose {
        x: 9.0,
        y: 2.0,
        z: -2.0,
        curl: 1.0,
    };
    p.leg_br = super::pose::LegPose {
        x: -9.0,
        y: 2.0,
        z: -2.0,
        curl: 1.0,
    };
    p.tail.lift = -115.0 * DEG;
    p.tail.curl_up = -120.0 * DEG;
    p.tail.ground = 0.0;
    p
}

pub fn mirror_pose(p: &CatPose) -> CatPose {
    let mut v = *p;
    v.ear_l = p.ear_r;
    v.ear_r = p.ear_l;
    v.leg_fl = p.leg_fr;
    v.leg_fr = p.leg_fl;
    v.leg_bl = p.leg_br;
    v.leg_br = p.leg_bl;

    v.root.x = -v.root.x;
    v.root.yaw = -v.root.yaw;
    v.root.roll = -v.root.roll;
    v.pelvis.x = -v.pelvis.x;
    v.pelvis.roll = -v.pelvis.roll;
    v.chest.x = -v.chest.x;
    v.chest.roll = -v.chest.roll;
    v.head.x = -v.head.x;
    v.head.yaw = -v.head.yaw;
    v.head.roll = -v.head.roll;
    v.leg_fl.x = -v.leg_fl.x;
    v.leg_fr.x = -v.leg_fr.x;
    v.leg_bl.x = -v.leg_bl.x;
    v.leg_br.x = -v.leg_br.x;
    v.tail.side = -v.tail.side;
    v.tail.curl_side = -v.tail.curl_side;
    v.eyes.look_x = -v.eyes.look_x;
    let il = v.fx.impact_l;
    v.fx.impact_l = v.fx.impact_r;
    v.fx.impact_r = il;
    v
}

fn build_paw_seq(base: CatPose, turn: bool) -> PoseSeq {
    let mut wind = base;
    if turn {
        wind.root.yaw = 24.0 * DEG;
        wind.pelvis.x = 0.0;
        wind.pelvis.y = 21.0;
        wind.pelvis.z = -13.0;
        wind.chest.x = -4.0;
        wind.chest.y = 36.0;
        wind.chest.z = 7.0;
        wind.chest.roll = 10.0 * DEG;
        wind.head.x = -9.0;
        wind.head.y = 57.0;
        wind.head.z = 14.0;
        wind.head.yaw = 2.0 * DEG;
        wind.head.pitch = 2.0 * DEG;
        wind.head.roll = -16.0 * DEG;
        wind.leg_fl = super::pose::LegPose {
            x: 38.0,
            y: 55.0,
            z: 10.0,
            curl: 0.1,
        };
    } else {
        wind.root.yaw = 0.0;
        wind.pelvis.x = 0.0;
        wind.pelvis.y = 21.0;
        wind.pelvis.z = -15.0;
        wind.chest.x = -4.0;
        wind.chest.y = 36.0;
        wind.chest.z = 2.0;
        wind.chest.roll = 10.0 * DEG;
        wind.head.x = -9.0;
        wind.head.y = 57.0;
        wind.head.z = 6.0;
        wind.head.yaw = 4.0 * DEG;
        wind.head.pitch = 2.0 * DEG;
        wind.head.roll = -14.0 * DEG;
        wind.leg_fl = super::pose::LegPose {
            x: 27.0,
            y: 47.0,
            z: 26.0,
            curl: 0.15,
        };
    }
    wind.leg_fr.z = 16.0;
    wind.ear_l.pitch = 10.0 * DEG;
    wind.ear_r.pitch = 10.0 * DEG;
    wind.tail.side = -10.0 * DEG;
    wind.tail.curl_side = -24.0 * DEG;

    let mut hit = base;
    hit.pelvis.x = 0.0;
    hit.pelvis.y = 26.5;
    hit.pelvis.z = -12.0;
    hit.chest.x = 2.0;
    hit.chest.y = 20.5;
    hit.chest.z = 18.0;
    hit.chest.roll = 7.0 * DEG;
    hit.head.x = 0.0;
    hit.head.y = 39.0;
    hit.head.z = 25.0;
    hit.head.yaw = 6.0 * DEG;
    hit.head.pitch = 14.0 * DEG;
    hit.head.roll = 5.0 * DEG;
    hit.leg_fl = super::pose::LegPose {
        x: PAW_REACH_X,
        y: 0.0,
        z: PAW_REACH_Z,
        curl: 0.0,
    };
    hit.leg_fr.z = 16.0;
    hit.ear_l.pitch = 24.0 * DEG;
    hit.ear_l.splay = 6.0 * DEG;
    hit.ear_r.pitch = 24.0 * DEG;
    hit.ear_r.splay = 6.0 * DEG;
    hit.tail.lift = 60.0 * DEG;
    hit.tail.side = 4.0 * DEG;
    hit.tail.curl_side = 4.0 * DEG;

    let mut settle = hit;
    settle.chest.y = 19.8;
    settle.head.y = 38.0;
    settle.leg_fl.z = PAW_REACH_Z + 0.6;

    let mut rec = base;
    rec.chest.y = 28.0;
    rec.chest.z = 14.5;
    rec.head.y = 50.0;
    rec.head.z = 23.5;
    rec.head.pitch = 4.0 * DEG;
    rec.leg_fl = super::pose::LegPose {
        x: 9.0,
        y: 7.0,
        z: 25.0,
        curl: 0.5,
    };

    PoseSeq::new(
        &[
            (0.0, base, false),
            (0.24, wind, false),
            (PAW_HIT, hit, true),
            (0.55, settle, false),
            (0.76, rec, false),
            (1.0, base, false),
        ],
        &[
            (PoseGroup::Tail, 0.07),
            (PoseGroup::EarL, 0.03),
            (PoseGroup::EarR, 0.03),
        ],
    )
}

fn build_tables() -> ClipTables {
    let fq = pose_idle(0.0);
    let la = sit_base();
    let wa = sleep_base();
    let tv = pose_sleep(0.0);

    // lie_down
    let mut ld1 = la;
    ld1.eyes.open = 1.0;
    ld1.head.pitch = 3.0 * DEG;
    let mut ld1b = ld1;
    ld1b.head.y = 61.0;

    let mut ld2 = la;
    ld2.pelvis.y = 11.0;
    ld2.pelvis.z = -12.0;
    ld2.chest.y = 12.0;
    ld2.chest.z = 6.0;
    ld2.head.y = 32.0;
    ld2.head.z = 16.0;
    ld2.head.pitch = 6.0 * DEG;
    ld2.head.yaw = 8.0 * DEG;
    ld2.leg_fl.x = 8.0;
    ld2.leg_fl.z = 24.0;
    ld2.leg_fr.x = -8.0;
    ld2.leg_fr.z = 24.0;
    ld2.leg_bl.x = 13.0;
    ld2.leg_bl.z = -5.0;
    ld2.leg_br.x = -12.0;
    ld2.leg_br.z = -6.0;
    ld2.tail.side = 112.0 * DEG;
    ld2.tail.curl_side = 0.0;
    ld2.eyes.open = 0.78;

    let mut ld3 = wa;
    ld3.pelvis.y = 13.0;
    ld3.head.y = 22.0;
    ld3.head.x = 5.0;
    ld3.head.z = 21.0;
    ld3.head.yaw = 36.0 * DEG;
    ld3.head.roll = 5.0 * DEG;
    ld3.head.pitch = 2.0 * DEG;
    ld3.chest.y = 13.0;
    ld3.leg_fl.z = 19.0;
    ld3.leg_fl.curl = 0.6;
    ld3.leg_fr.z = 19.0;
    ld3.leg_fr.curl = 0.6;
    ld3.tail.curl_side = 100.0 * DEG;
    ld3.eyes.open = 0.08;

    let mut ld4 = tv;
    ld4.root.squash = 0.95;
    ld4.head.y = 13.2;
    ld4.fx.zzz = 0.0;

    let lie_down = PoseSeq::new(
        &[
            (0.0, fq, false),
            (0.26, ld1, false),
            (0.36, ld1b, false),
            (0.58, ld2, false),
            (0.78, ld3, false),
            (0.9, ld4, false),
            (1.0, tv, false),
        ],
        &[
            (PoseGroup::Tail, 0.05),
            (PoseGroup::EarL, 0.03),
            (PoseGroup::EarR, 0.03),
            (PoseGroup::Head, 0.02),
        ],
    );

    // wake
    let mut wk1 = wa;
    wk1.head.y = 24.0;
    wk1.head.x = 8.0;
    wk1.head.yaw = 26.0 * DEG;
    wk1.head.roll = 4.0 * DEG;
    wk1.head.pitch = 0.0;
    wk1.eyes.open = 0.55;
    wk1.fx.zzz = 0.0;

    let mut wk1b = wk1;
    wk1b.head.y = 24.6;

    let mut wk2 = fq;
    wk2.pelvis.y = 21.0;
    wk2.pelvis.z = -14.0;
    wk2.chest.y = 19.0;
    wk2.chest.z = 7.0;
    wk2.head.y = 40.0;
    wk2.head.z = 18.0;
    wk2.head.pitch = 4.0 * DEG;
    wk2.leg_fl.z = 20.0;
    wk2.leg_fr.z = 20.0;
    wk2.tail.lift = 30.0 * DEG;
    wk2.tail.side = 20.0 * DEG;
    wk2.tail.curl_side = 30.0 * DEG;
    wk2.eyes.open = 0.6;

    let mut wk3 = fq;
    wk3.pelvis.y = 32.0;
    wk3.pelvis.z = -18.0;
    wk3.chest.y = 13.0;
    wk3.chest.z = 7.0;
    wk3.head.y = 27.0;
    wk3.head.z = 21.0;
    wk3.head.pitch = -8.0 * DEG;
    wk3.leg_fl.x = 11.0;
    wk3.leg_fl.z = 38.0;
    wk3.leg_fr.x = -11.0;
    wk3.leg_fr.z = 38.0;
    wk3.leg_bl.x = 11.0;
    wk3.leg_bl.z = -18.0;
    wk3.leg_br.x = -11.0;
    wk3.leg_br.z = -18.0;
    wk3.ear_l.pitch = 13.0 * DEG;
    wk3.ear_l.splay = 10.0 * DEG;
    wk3.ear_r.pitch = 13.0 * DEG;
    wk3.ear_r.splay = 10.0 * DEG;
    wk3.tail.lift = 88.0 * DEG;
    wk3.tail.curl_up = 55.0 * DEG;
    wk3.eyes.open = 0.0;

    let mut wk4 = wk3;
    wk4.pelvis.y = 33.5;
    wk4.pelvis.z = -19.0;
    wk4.chest.y = 11.5;
    wk4.head.y = 25.0;
    wk4.head.pitch = -14.0 * DEG;
    wk4.leg_fl.z = 40.0;
    wk4.leg_fr.z = 40.0;
    wk4.tail.lift = 96.0 * DEG;
    wk4.tail.curl_up = 40.0 * DEG;

    let mut wk5 = fq;
    wk5.pelvis.y = 27.0;
    wk5.chest.y = 31.0;
    wk5.chest.z = 15.0;
    wk5.head.y = 55.0;
    wk5.head.z = 24.0;
    wk5.head.pitch = -3.0 * DEG;
    wk5.eyes.open = 0.35;

    let wake = PoseSeq::new(
        &[
            (0.0, tv, false),
            (0.13, wk1, false),
            (0.2, wk1b, false),
            (0.34, wk2, false),
            (0.46, wk3, false),
            (0.6, wk4, false),
            (0.74, wk5, false),
            (0.9, fq, false),
            (1.0, fq, false),
        ],
        &[
            (PoseGroup::Tail, 0.035),
            (PoseGroup::EarL, 0.025),
            (PoseGroup::EarR, 0.025),
        ],
    );

    // paw sequences
    let mfq = mirror_pose(&fq);
    let paw_l_turn = build_paw_seq(fq, true);
    let paw_l_flat = build_paw_seq(fq, false);
    let paw_r_turn = build_paw_seq(mfq, true);
    let paw_r_flat = build_paw_seq(mfq, false);

    // pawBoth
    let sym_front = |base: CatPose, lx: f64, ly: f64, lz: f64, curl: f64| -> CatPose {
        let mut p = base;
        p.leg_fl = super::pose::LegPose {
            x: lx,
            y: ly,
            z: lz,
            curl,
        };
        p.leg_fr = super::pose::LegPose {
            x: -lx,
            y: ly,
            z: lz,
            curl,
        };
        p
    };
    let mut pb1 = sym_front(fq, 11.0, 4.0, 19.0, 0.5);
    pb1.pelvis.y = 22.0;
    pb1.pelvis.z = -15.0;
    pb1.chest.y = 25.0;
    pb1.chest.z = 9.0;
    pb1.head.x = 0.0;
    pb1.head.y = 46.0;
    pb1.head.z = 19.0;
    pb1.head.pitch = 6.0 * DEG;
    pb1.ear_l.pitch = 8.0 * DEG;
    pb1.ear_r.pitch = 8.0 * DEG;

    let mut pb2 = sym_front(fq, 39.0, 58.0, 9.0, 0.1);
    pb2.pelvis.x = 0.0;
    pb2.pelvis.y = 21.0;
    pb2.pelvis.z = -13.0;
    pb2.chest.x = 0.0;
    pb2.chest.y = 43.0;
    pb2.chest.z = 0.0;
    pb2.head.x = 0.0;
    pb2.head.y = 65.0;
    pb2.head.z = 6.0;
    pb2.head.yaw = 0.0;
    pb2.head.pitch = -4.0 * DEG;
    pb2.head.roll = 0.0;
    pb2.ear_l.pitch = 10.0 * DEG;
    pb2.ear_l.splay = 8.0 * DEG;
    pb2.ear_r.pitch = 10.0 * DEG;
    pb2.ear_r.splay = 8.0 * DEG;
    pb2.tail.lift = 25.0 * DEG;
    pb2.tail.curl_up = 50.0 * DEG;
    pb2.tail.side = 0.0;
    pb2.tail.curl_side = 0.0;
    pb2.eyes.open = 1.12;

    let mut pb3 = sym_front(fq, 7.5, 0.0, PAW_REACH_Z, 0.0);
    pb3.pelvis.x = 0.0;
    pb3.pelvis.y = 28.0;
    pb3.pelvis.z = -11.0;
    pb3.chest.x = 0.0;
    pb3.chest.y = 19.5;
    pb3.chest.z = 18.0;
    pb3.head.x = 0.0;
    pb3.head.y = 37.0;
    pb3.head.z = 26.0;
    pb3.head.yaw = 0.0;
    pb3.head.pitch = 16.0 * DEG;
    pb3.head.roll = 0.0;
    pb3.ear_l.pitch = 28.0 * DEG;
    pb3.ear_l.splay = 10.0 * DEG;
    pb3.ear_r.pitch = 28.0 * DEG;
    pb3.ear_r.splay = 10.0 * DEG;
    pb3.tail.lift = 72.0 * DEG;
    pb3.tail.side = 0.0;
    pb3.tail.curl_side = 0.0;

    let mut pb4 = pb3;
    pb4.chest.y = 18.6;
    pb4.head.y = 35.5;

    let mut pb5 = sym_front(fq, 9.5, 6.0, 25.0, 0.5);
    pb5.chest.y = 28.0;
    pb5.chest.z = 14.5;
    pb5.head.x = 0.0;
    pb5.head.y = 50.0;
    pb5.head.z = 23.5;
    pb5.head.pitch = 4.0 * DEG;

    let paw_both = PoseSeq::new(
        &[
            (0.0, fq, false),
            (0.07, pb1, false),
            (0.27, pb2, false),
            (PAW_HIT, pb3, true),
            (0.56, pb4, false),
            (0.78, pb5, false),
            (1.0, fq, false),
        ],
        &[
            (PoseGroup::Tail, 0.07),
            (PoseGroup::EarL, 0.03),
            (PoseGroup::EarR, 0.03),
        ],
    );

    // purr360 base
    let mut pr1 = fq;
    pr1.chest.y = 27.0;
    pr1.head.y = 49.0;
    pr1.head.pitch = 6.0 * DEG;
    pr1.pelvis.y = 26.0;
    pr1.tail.lift = 60.0 * DEG;

    let mut pr2 = fq;
    pr2.chest.y = 32.0;
    pr2.chest.z = 14.0;
    pr2.pelvis.y = 29.5;
    pr2.head.y = 57.0;
    pr2.head.z = 22.0;
    pr2.head.pitch = -7.0 * DEG;
    pr2.tail.lift = 90.0 * DEG;
    pr2.tail.curl_up = 6.0 * DEG;

    let mut pr3 = fq;
    pr3.chest.y = 28.5;
    pr3.head.y = 51.0;

    let purr_base = PoseSeq::new(
        &[
            (0.0, fq, false),
            (0.07, pr1, false),
            (0.17, pr2, false),
            (0.84, pr2, false),
            (0.93, pr3, false),
            (1.0, fq, false),
        ],
        &[
            (PoseGroup::Tail, 0.03),
            (PoseGroup::EarL, 0.02),
            (PoseGroup::EarR, 0.02),
        ],
    );

    // spinFall base
    let mut wide = fq;
    wide.leg_fl.x = 14.0;
    wide.leg_fl.z = 19.0;
    wide.leg_fr.x = -14.0;
    wide.leg_fr.z = 19.0;
    wide.leg_bl.x = 14.0;
    wide.leg_bl.z = -19.0;
    wide.leg_br.x = -14.0;
    wide.leg_br.z = -19.0;

    let mut sf_v = fq;
    sf_v.root.yaw = -26.0 * DEG;
    sf_v.chest.y = 22.0;
    sf_v.pelvis.y = 21.0;
    sf_v.head.y = 42.0;
    sf_v.head.yaw = -14.0 * DEG;
    sf_v.tail.side = 20.0 * DEG;
    sf_v.tail.curl_side = 40.0 * DEG;
    sf_v.ear_l.pitch = 8.0 * DEG;
    sf_v.ear_r.pitch = 8.0 * DEG;

    let mut sf_r = wide;
    sf_r.chest.y = 26.0;
    sf_r.pelvis.y = 24.0;
    sf_r.head.y = 48.0;
    sf_r.head.pitch = -2.0 * DEG;
    sf_r.ear_l.pitch = 8.0 * DEG;
    sf_r.ear_l.splay = 14.0 * DEG;
    sf_r.ear_r.pitch = 8.0 * DEG;
    sf_r.ear_r.splay = 14.0 * DEG;
    sf_r.tail.lift = 30.0 * DEG;
    sf_r.tail.curl_up = 10.0 * DEG;
    sf_r.tail.side = -25.0 * DEG;
    sf_r.tail.curl_side = -95.0 * DEG;
    sf_r.eyes.dizzy = 0.7;

    let mut sf_g = wide;
    sf_g.root.roll = -10.0 * DEG;
    sf_g.chest.x = 6.0;
    sf_g.chest.y = 24.0;
    sf_g.pelvis.x = 3.0;
    sf_g.pelvis.y = 22.0;
    sf_g.head.x = 12.0;
    sf_g.head.y = 44.0;
    sf_g.head.roll = -18.0 * DEG;
    sf_g.head.pitch = 4.0 * DEG;
    sf_g.tail.lift = 45.0 * DEG;
    sf_g.tail.side = 25.0 * DEG;
    sf_g.tail.curl_side = 60.0 * DEG;
    sf_g.eyes.dizzy = 1.0;
    sf_g.leg_fr.y = 9.0;
    sf_g.leg_fr.x = -14.0;
    sf_g.leg_fr.z = 21.0;
    sf_g.leg_fr.curl = 0.3;
    sf_g.leg_br.y = 4.0;

    let mut sf_c = wide;
    sf_c.root.roll = 13.0 * DEG;
    sf_c.root.yaw = -10.0 * DEG;
    sf_c.chest.x = -6.0;
    sf_c.chest.y = 25.0;
    sf_c.pelvis.x = -4.0;
    sf_c.pelvis.y = 22.0;
    sf_c.head.x = -14.0;
    sf_c.head.y = 45.0;
    sf_c.head.roll = 20.0 * DEG;
    sf_c.head.pitch = -6.0 * DEG;
    sf_c.tail.lift = 60.0 * DEG;
    sf_c.tail.side = -20.0 * DEG;
    sf_c.tail.curl_side = -50.0 * DEG;
    sf_c.eyes.dizzy = 1.0;
    sf_c.leg_fl.y = 17.0;
    sf_c.leg_fl.x = 18.0;
    sf_c.leg_fl.z = 22.0;
    sf_c.leg_fl.curl = 0.2;
    sf_c.leg_bl.y = 9.0;
    sf_c.leg_bl.x = 17.0;

    let mut sf_w = fq;
    sf_w.root.roll = 90.0 * DEG;
    sf_w.root.yaw = -30.0 * DEG;
    sf_w.root.x = 24.0;
    sf_w.root.z = 6.0;
    sf_w.root.y = 7.0;
    sf_w.chest.y = 25.0;
    sf_w.chest.z = 11.0;
    sf_w.pelvis.y = 25.0;
    sf_w.head.x = -2.0;
    sf_w.head.y = 38.0;
    sf_w.head.z = 27.0;
    sf_w.head.yaw = 8.0 * DEG;
    sf_w.head.pitch = 40.0 * DEG;
    sf_w.leg_fl.x = 12.0;
    sf_w.leg_fl.y = -6.0;
    sf_w.leg_fl.z = 18.0;
    sf_w.leg_fr.x = -6.0;
    sf_w.leg_fr.y = -8.0;
    sf_w.leg_fr.z = 23.0;
    sf_w.leg_bl.x = 12.0;
    sf_w.leg_bl.y = -6.0;
    sf_w.leg_bl.z = -18.0;
    sf_w.leg_br.x = -6.0;
    sf_w.leg_br.y = -8.0;
    sf_w.leg_br.z = -23.0;
    sf_w.tail.lift = 25.0 * DEG;
    sf_w.tail.side = -10.0 * DEG;
    sf_w.tail.curl_up = 25.0 * DEG;
    sf_w.tail.curl_side = 0.0;
    sf_w.eyes.dizzy = 1.0;

    let mut sf_l = sf_w;
    sf_l.root.roll = 150.0 * DEG;
    sf_l.root.yaw = -35.0 * DEG;
    sf_l.root.x = 12.0;
    sf_l.root.z = 9.0;
    sf_l.root.y = 9.0;
    sf_l.head.y = 34.0;
    sf_l.head.yaw = -25.0 * DEG;
    sf_l.head.pitch = 62.0 * DEG;
    sf_l.leg_fl.x = 24.0;
    sf_l.leg_fl.y = -13.0;
    sf_l.leg_fl.z = 13.0;
    sf_l.leg_fr.x = -24.0;
    sf_l.leg_fr.y = -9.0;
    sf_l.leg_fr.z = 12.0;
    sf_l.leg_bl.x = 26.0;
    sf_l.leg_bl.y = -8.0;
    sf_l.leg_bl.z = -22.0;
    sf_l.leg_br.x = -18.0;
    sf_l.leg_br.y = -13.0;
    sf_l.leg_br.z = -22.0;
    sf_l.tail.side = 0.0;
    sf_l.tail.curl_up = -20.0 * DEG;
    sf_l.tail.curl_side = -55.0 * DEG;

    let mut sf_p = sf_l;
    sf_p.root.roll = 162.0 * DEG;
    sf_p.root.y = 13.0;
    sf_p.head.pitch = 50.0 * DEG;
    sf_p.leg_fl.x = 28.0;
    sf_p.leg_fl.y = -14.0;
    sf_p.leg_fl.z = 18.0;
    sf_p.leg_bl.x = 30.0;
    sf_p.leg_bl.y = -8.0;
    sf_p.leg_bl.z = -28.0;
    sf_p.leg_fr.x = -23.0;
    sf_p.leg_fr.y = -10.0;
    sf_p.leg_br.x = -21.0;
    sf_p.leg_br.y = -14.0;
    sf_p.tail.curl_up = 20.0 * DEG;

    let mut sf_ea = fq;
    sf_ea.root.roll = 34.0 * DEG;
    sf_ea.root.yaw = -14.0 * DEG;
    sf_ea.root.x = 8.0;
    sf_ea.root.y = 3.0;
    sf_ea.chest.y = 18.0;
    sf_ea.pelvis.y = 17.0;
    sf_ea.head.x = 5.0;
    sf_ea.head.y = 37.0;
    sf_ea.head.z = 21.0;
    sf_ea.head.pitch = 14.0 * DEG;
    sf_ea.head.roll = -16.0 * DEG;
    sf_ea.eyes.dizzy = 0.5;
    sf_ea.leg_fl.x = 15.0;
    sf_ea.leg_fl.z = 20.0;
    sf_ea.leg_fr.x = -6.0;
    sf_ea.leg_fr.z = 17.0;
    sf_ea.leg_bl.x = 14.0;
    sf_ea.leg_br.x = -7.0;

    let mut sf_z = wide;
    sf_z.chest.y = 25.0;
    sf_z.pelvis.y = 23.5;
    sf_z.head.y = 46.0;
    sf_z.head.pitch = 5.0 * DEG;

    let spin_base = PoseSeq::new(
        &[
            (0.0, fq, false),
            (0.05, sf_v, false),
            (0.13, sf_r, false),
            (0.34, sf_r, false),
            (0.43, sf_g, false),
            (0.51, sf_c, false),
            (0.57, sf_w, true),
            (0.61, sf_p, false),
            (0.65, sf_l, false),
            (0.82, sf_l, false),
            (0.885, sf_ea, false),
            (0.925, sf_z, false),
            (1.0, fq, false),
        ],
        &[
            (PoseGroup::Tail, 0.02),
            (PoseGroup::EarL, 0.012),
            (PoseGroup::EarR, 0.012),
        ],
    );

    let mut spin_integral = Vec::with_capacity(201);
    spin_integral.push(0.0);
    for g in 0..200 {
        let u = (g as f64 + 0.5) / 200.0;
        let vel = (u / 0.14).min(1.0) * (1.0 - u).powf(0.75);
        spin_integral.push(spin_integral[g] + vel);
    }

    ClipTables {
        lie_down,
        wake,
        paw_l_turn,
        paw_l_flat,
        paw_r_turn,
        paw_r_flat,
        paw_both,
        purr_base,
        spin_base,
        spin_integral,
    }
}

fn foot_cycle(phase: f64, stride: f64, duty: f64, lift: f64) -> (f64, f64, f64, f64) {
    let q = frac(phase);
    let half = stride * duty * 0.5;
    if q < duty {
        return (half - stride * q, 0.0, 0.0, 0.0);
    }
    let w = (q - duty) / (1.0 - duty);
    let l = 1.0 - duty;
    let p = -stride * l;
    let w2 = w * w;
    let w3 = w2 * w;
    let z = (2.0 * w3 - 3.0 * w2 + 1.0) * (-half)
        + (w3 - 2.0 * w2 + w) * p
        + (3.0 * w2 - 2.0 * w3) * half
        + (w3 - w2) * p;
    let y = lift * (PI * w.powf(0.85)).sin().powf(1.25);
    let curl = (PI * w.powf(0.7)).sin().powi(2);
    let swing = (PI * w).sin();
    (z, y, curl, swing)
}

fn head_shake(p: &mut CatPose, t: f64, t0: f64, t1: f64, cycles: f64) {
    if t <= t0 || t >= t1 {
        return;
    }
    let w = (t - t0) / (t1 - t0);
    let env = (PI * w).sin().powf(1.2);
    let s1 = sin_tau(cycles * w);
    let s2 = sin_tau(cycles * w - 0.16);
    p.head.roll += 15.0 * DEG * env * s1;
    p.head.yaw += 13.0 * DEG * env * s1;
    p.ear_l.splay += 20.0 * DEG * env * (0.6 - s2);
    p.ear_r.splay += 20.0 * DEG * env * (0.6 + s2);
    p.chest.roll += 4.0 * DEG * env * sin_tau(cycles * w - 0.1);
    p.tail.curl_side -= 14.0 * DEG * env * sin_tau(cycles * w - 0.3);
    p.eyes.open *= 1.0 - 0.95 * smoothstep(0.0, 0.2, w) * (1.0 - smoothstep(0.8, 1.0, w));
}

fn pivot_steps(p: &mut CatPose, yaw: f64, step_ang: f64, duty: f64, lift: f64, weight: f64) {
    const OFFSETS: [(LegId, f64); 4] = [
        (LegId::FL, 0.0),
        (LegId::BR, 0.04),
        (LegId::FR, 0.5),
        (LegId::BL, 0.54),
    ];
    for (leg_id, off) in OFFSETS {
        let ph = frac(yaw / step_ang - off);
        let (mut ang, sw, curl);
        if ph < duty {
            ang = step_ang * (duty * 0.5 - ph);
            sw = 0.0;
            curl = 0.0;
        } else {
            let wa = (ph - duty) / (1.0 - duty);
            ang = step_ang * duty * (smoothstep(0.0, 1.0, wa) - 0.5);
            sw = (PI * wa).sin();
            curl = sw * sw;
        }
        ang *= weight;
        let leg = p.leg_mut(leg_id);
        let x0 = leg.x;
        let z0 = leg.z;
        leg.x = x0 * ang.cos() + z0 * ang.sin();
        leg.z = z0 * ang.cos() - x0 * ang.sin();
        leg.y += lift * weight * sw;
        leg.curl = leg.curl.max(0.9 * weight * curl);
    }
}

pub fn pose_idle(q: f64) -> CatPose {
    let mut v = idle_base();
    let r = 0.5 - 0.5 * cos_tau(2.0 * q);
    v.chest.y += 0.9 * r;
    v.pelvis.y += 0.5 * r;
    v.head.y += 1.4 * (0.5 - 0.5 * cos_tau(2.0 * q - 0.08));
    v.head.x += 0.9 * sin_tau(q);
    v.head.yaw += 6.0 * DEG * bump(q, 0.62, 0.2);
    v.head.roll += 4.0 * DEG * bump(q, 0.62, 0.22);
    v.pelvis.x += 0.7 * sin_tau(q);
    v.chest.x += 0.7 * sin_tau(q);
    v.tail.side += 14.0 * DEG * sin_tau(q);
    v.tail.curl_side += 30.0 * DEG * sin_tau(q - 0.14);
    v.tail.curl_up += 8.0 * DEG * sin_tau(2.0 * q - 0.2);
    v.eyes.open = 1.0 - bump(q, 0.3, 0.035);
    let g = bump(q, 0.545, 0.022) + 0.7 * bump(q, 0.6, 0.022);
    v.ear_l.splay += 24.0 * DEG * g;
    v.ear_l.pitch += 14.0 * DEG * g;
    v
}

pub fn pose_walk(q: f64) -> CatPose {
    let mut v = stand_base();
    const OFFSETS: [(LegId, f64); 4] = [
        (LegId::BL, 0.0),
        (LegId::FL, 0.25),
        (LegId::BR, 0.5),
        (LegId::FR, 0.75),
    ];
    for (leg_id, off) in OFFSETS {
        let lift = if leg_id.is_front() { 10.5 } else { 9.0 };
        let (dz, y, curl, swing) = foot_cycle(q - off, WALK_STRIDE, WALK_DUTY, lift);
        let leg = v.leg_mut(leg_id);
        leg.z += dz;
        leg.y = y;
        leg.curl = 0.8 * curl;
        leg.x = leg_id.side_sign() * (8.6 - 1.4 * swing);
    }
    v.pelvis.y = 27.4 + 1.3 * cos_tau(2.0 * q - 0.62);
    v.chest.y = 29.0 + 1.3 * cos_tau(2.0 * q - 0.62 - 0.5);
    v.pelvis.x = 1.6 * cos_tau(q - 0.31);
    v.chest.x = 1.4 * cos_tau(q - 0.56);
    v.pelvis.roll = 6.0 * DEG * cos_tau(q - 0.31);
    v.chest.roll = 5.0 * DEG * cos_tau(q - 0.56);
    v.head.y = 52.0 + 1.2 * cos_tau(2.0 * q - 1.28);
    v.head.z = 24.5 + 0.8 * cos_tau(2.0 * q - 0.3);
    v.head.x = 1.0 * cos_tau(q - 0.62);
    v.head.pitch = 3.0 * DEG + 2.2 * DEG * cos_tau(2.0 * q - 0.2);
    v.head.roll = -2.0 * DEG * cos_tau(q - 0.6);
    v.ear_l.pitch = 5.0 * DEG + 3.0 * DEG * cos_tau(2.0 * q - 0.45);
    v.ear_r.pitch = v.ear_l.pitch;
    v.tail.lift = 48.0 * DEG + 4.0 * DEG * cos_tau(2.0 * q - 0.8);
    v.tail.curl_up = 62.0 * DEG + 9.0 * DEG * cos_tau(2.0 * q - 1.05);
    v.tail.side = 12.0 * DEG * cos_tau(q - 0.45);
    v.tail.curl_side = 30.0 * DEG * cos_tau(q - 0.68);
    v
}

pub fn pose_run(q: f64) -> CatPose {
    let mut v = stand_base();
    let r = cos_tau(q - 0.36);
    let g = 0.5 + 0.5 * cos_tau(2.0 * q - 0.74);
    const OFFSETS: [(LegId, f64); 4] = [
        (LegId::BL, 0.0),
        (LegId::BR, 0.07),
        (LegId::FR, 0.43),
        (LegId::FL, 0.51),
    ];
    for (leg_id, off) in OFFSETS {
        let is_f = leg_id.is_front();
        let (dz, y, curl, _) = foot_cycle(q - off, RUN_STRIDE, RUN_DUTY, if is_f { 13.0 } else { 12.0 });
        let leg = v.leg_mut(leg_id);
        leg.z = (if is_f { 22.0 } else { -16.0 }) + dz;
        leg.y = y;
        leg.curl = 0.9 * curl;
        leg.x = leg_id.side_sign() * if is_f { 7.5 } else { 9.0 };
    }
    v.pelvis.y = 26.0 + 4.0 * g + 4.5 * cos_tau(q - 0.86);
    v.chest.y = 27.0 + 4.0 * g + 4.0 * cos_tau(q - 0.3);
    v.pelvis.z = -16.0 - 4.5 * r;
    v.chest.z = 14.0 + 5.0 * r;
    v.head.y = 47.0 + 4.0 * g + 2.6 * cos_tau(q - 0.36);
    v.head.z = 27.0 + 5.0 * r;
    v.head.pitch = 7.0 * DEG - 6.0 * DEG * cos_tau(q - 0.42);
    v.ear_l.pitch = 18.0 * DEG + 7.0 * DEG * cos_tau(q - 0.62);
    v.ear_r.pitch = v.ear_l.pitch;
    v.ear_l.splay = 6.0 * DEG;
    v.ear_r.splay = 6.0 * DEG;
    v.tail.lift = 20.0 * DEG + 13.0 * DEG * cos_tau(q - 0.16);
    v.tail.curl_up = 12.0 * DEG + 28.0 * DEG * cos_tau(q - 0.42);
    v.tail.side = 5.0 * DEG * sin_tau(q);
    v.tail.curl_side = 10.0 * DEG * sin_tau(q - 0.15);
    v.tail.wave = 0.1;
    v.tail.phase = -TAU * q;
    v.shadow.scale = 1.0 - 0.1 * g;
    v.shadow.alpha = 1.0 - 0.15 * g;
    v
}

pub fn pose_sit(q: f64) -> CatPose {
    let mut v = sit_base();
    let r = 0.5 - 0.5 * cos_tau(2.0 * q);
    v.chest.y += 0.9 * r;
    v.head.y += 1.3 * (0.5 - 0.5 * cos_tau(2.0 * q - 0.08));
    v.head.x += 0.5 * sin_tau(q);
    v.head.roll += 3.0 * DEG * sin_tau(q);
    v.tail.curl_side += 16.0 * DEG * sin_tau(q - 0.1);
    v.tail.side += 4.0 * DEG * sin_tau(q);
    v.tail.curl_up += 14.0 * DEG * bump(q, 0.55, 0.13);
    v.eyes.open = 1.0 - bump(q, 0.4, 0.035);
    let g = bump(q, 0.7, 0.025);
    v.ear_r.splay += 22.0 * DEG * g;
    v.ear_r.pitch += 12.0 * DEG * g;
    v
}

pub fn pose_loading(q: f64) -> CatPose {
    let mut v = sit_base();
    let r = 0.5 - 0.5 * cos_tau(2.0 * q);
    v.chest.y += 0.8 * r;
    v.head.y += 1.3 * (0.5 - 0.5 * cos_tau(2.0 * q - 0.08));
    let g = win(q, 0.12, 0.46, 0.09);
    let c = win(q, 0.58, 0.92, 0.09);
    v.head.roll += 9.0 * DEG * g - 8.0 * DEG * c;
    v.head.x += 1.6 * g - 1.4 * c;
    v.ear_l.splay += 5.0 * DEG * g;
    v.ear_r.splay += 5.0 * DEG * c;
    v.eyes.look_x = 0.0;
    v.eyes.open = 1.0 - bump(q, 0.53, 0.03);
    v.tail.curl_side += 16.0 * DEG * sin_tau(q - 0.1);
    v.tail.side += 4.0 * DEG * sin_tau(q);
    v.spinner.alpha = 1.0;
    v.spinner.phase = frac(0.75 + 4.0 * q);
    v
}

pub fn pose_sleep(q: f64) -> CatPose {
    let mut v = sleep_base();
    let r = 0.5 - 0.5 * cos_tau(q);
    v.root.squash = 1.0 + 0.035 * r;
    v.chest.y += 1.3 * r;
    v.pelvis.y += 1.0 * r;
    v.head.y += 0.7 * (0.5 - 0.5 * cos_tau(q - 0.08));
    v.tail.curl_side += 5.0 * DEG * r;
    let g = bump(q, 0.72, 0.03) + 0.6 * bump(q, 0.79, 0.03);
    v.ear_l.splay += 14.0 * DEG * g;
    v.fx.zzz = 1.0;
    v.fx.phase = q;
    v
}

pub fn pose_lie_down(q: f64) -> CatPose {
    let mut v = tables().lie_down.eval(q);
    v.eyes.open *= 1.0 - bump(q, 0.33, 0.045);
    v.leg_bl.y += 3.5 * bump(q, 0.12, 0.07);
    v.leg_br.y += 3.5 * bump(q, 0.19, 0.07);
    v.leg_fl.y += 3.0 * bump(q, 0.43, 0.05);
    v.leg_fr.y += 3.0 * bump(q, 0.5, 0.05);
    v.fx.zzz = smoothstep(0.92, 1.0, q);
    v.fx.phase = 0.0;
    v
}

pub fn pose_wake(q: f64) -> CatPose {
    let mut v = tables().wake.eval(q);
    v.fx.zzz = 1.0 - smoothstep(0.0, 0.09, q);
    v.fx.phase = 0.0;
    v.leg_fl.y += 4.0 * bump(q, 0.27, 0.05) + 3.0 * bump(q, 0.4, 0.05) + 5.0 * bump(q, 0.66, 0.05);
    v.leg_fr.y += 4.0 * bump(q, 0.31, 0.05) + 3.0 * bump(q, 0.43, 0.05) + 5.0 * bump(q, 0.7, 0.05);
    let r = win(q, 0.44, 0.62, 0.05) * (q * 230.0).sin();
    v.tail.curl_side += 8.0 * DEG * r;
    head_shake(&mut v, q, 0.76, 0.93, 3.5);
    v.eyes.open *= 1.0 - bump(q, 0.17, 0.03);
    v
}

fn paw_one(q: f64, yaw: f64, side: f64) -> CatPose {
    let turn_w = smoothstep(-0.6, 0.6, -side * yaw.sin()).max(smoothstep(-0.1, 0.6, -yaw.cos()));
    let tb = tables();
    let mut g = if side > 0.0 {
        CatPose::lerp(&tb.paw_l_flat.eval(q), &tb.paw_l_turn.eval(q), turn_w)
    } else {
        CatPose::lerp(&tb.paw_r_flat.eval(q), &tb.paw_r_turn.eval(q), turn_w)
    };
    let c = g.root.yaw.cos();
    let s = g.root.yaw.sin();
    for id in [LegId::FR, LegId::BL, LegId::BR] {
        let leg = g.leg_mut(id);
        let x0 = leg.x;
        let z0 = leg.z;
        leg.x = x0 * c - z0 * s;
        leg.z = z0 * c + x0 * s;
    }
    g.fx.impact_l = if q < PAW_HIT {
        0.0
    } else {
        clamp(1.0 - (q - PAW_HIT) / 0.36, 0.0, 1.0).powf(1.4)
    };
    if q >= PAW_HIT {
        g.fx.phase = if q < 1.0 {
            clamp((q - PAW_HIT) / 0.36, 0.0, 1.0)
        } else {
            0.0
        };
    }
    if side > 0.0 { g } else { mirror_pose(&g) }
}

pub fn pose_paw_left(q: f64, yaw: f64) -> CatPose {
    paw_one(q, yaw, 1.0)
}

pub fn pose_paw_right(q: f64, yaw: f64) -> CatPose {
    paw_one(q, yaw, -1.0)
}

pub fn pose_paw_both(q: f64, yaw: f64) -> CatPose {
    let mut r = tables().paw_both.eval(q);
    let g = -38.0 * DEG * yaw.sin() * smoothstep(0.04, 0.24, q) * (1.0 - smoothstep(0.28, PAW_HIT, q));
    r.root.yaw += g;
    let c = g.cos();
    let s = g.sin();
    for id in [LegId::BL, LegId::BR] {
        let leg = r.leg_mut(id);
        let x0 = leg.x;
        let z0 = leg.z;
        leg.x = x0 * c - z0 * s;
        leg.z = z0 * c + x0 * s;
    }
    let imp = if q < PAW_HIT {
        0.0
    } else {
        clamp(1.0 - (q - PAW_HIT) / 0.36, 0.0, 1.0).powf(1.4)
    };
    r.fx.impact_l = imp;
    r.fx.impact_r = imp;
    if q >= PAW_HIT {
        r.fx.phase = if q < 1.0 {
            clamp((q - PAW_HIT) / 0.36, 0.0, 1.0)
        } else {
            0.0
        };
    }
    r
}

pub fn pose_purr360(q: f64) -> CatPose {
    let mut v = tables().purr_base.eval(q);
    let r = win(q, 0.07, 0.95, 0.1);
    let g = clamp((q - 0.09) / 0.8, 0.0, 1.0);
    let c = 0.16;
    let w = TAU
        * (if g < c {
            g * g / (2.0 * c)
        } else if g > 1.0 - c {
            1.0 - c - (1.0 - g) * (1.0 - g) / (2.0 * c)
        } else {
            g - c * 0.5
        })
        / (1.0 - c);
    v.root.yaw = if q >= 0.89 { TAU } else { w };
    let steps = 6.0;
    let p = v.root.yaw / TAU * steps;
    let yaw_now = v.root.yaw;
    pivot_steps(&mut v, yaw_now, TAU / steps, 0.56, 12.0, win(q, 0.08, 0.92, 0.07));
    let ea = 0.5 - 0.5 * cos_tau(2.0 * p - 0.05);
    v.chest.y += 1.9 * r * ea;
    v.pelvis.y += 1.6 * r * (0.5 - 0.5 * cos_tau(2.0 * p - 0.12));
    v.head.y += 2.0 * r * (0.5 - 0.5 * cos_tau(2.0 * p - 0.16));
    v.head.roll += 7.0 * DEG * r * sin_tau(p - 0.1);
    v.head.yaw += 14.0 * DEG * r;
    v.chest.roll += 4.0 * DEG * r * sin_tau(p);
    v.pelvis.roll -= 4.0 * DEG * r * sin_tau(p);
    v.tail.wave += 0.1 * r;
    v.tail.phase = -TAU * 9.0 * q;
    v.tail.curl_side += 9.0 * DEG * r * (TAU * 17.0 * q).sin() - 10.0 * DEG * r * win(q, 0.1, 0.9, 0.15);
    v.eyes.happy = smoothstep(0.09, 0.14, q) * (1.0 - smoothstep(0.9, 0.95, q));
    v.fx.purr = r;
    v.fx.hearts = win(q, 0.16, 0.97, 0.1);
    v.fx.phase = if q < 1.0 { frac(q * 2.0) } else { 0.0 };
    v
}

pub fn pose_spin_fall(q: f64) -> CatPose {
    let tb = tables();
    let mut v = tb.spin_base.eval(q);
    // bake root x/z into parts
    let rx = v.root.x;
    let rz = v.root.z;
    let cr = v.root.roll.cos();
    let sr = v.root.roll.sin();
    v.root.x = 0.0;
    v.root.z = 0.0;
    v.pelvis.x += rx * cr;
    v.pelvis.y -= rx * sr;
    v.pelvis.z += rz;
    v.chest.x += rx * cr;
    v.chest.y -= rx * sr;
    v.chest.z += rz;
    v.head.x += rx * cr;
    v.head.y -= rx * sr;
    v.head.z += rz;
    for id in ALL_LEGS {
        let leg = v.leg_mut(id);
        leg.x += rx * cr;
        leg.y -= rx * sr;
        leg.z += rz;
    }

    let r = clamp((q - 0.05) / (0.4 - 0.05), 0.0, 1.0);
    let cf = r * 200.0;
    let wi = (cf.floor() as usize).min(199);
    let g = 3.0 * TAU * lerp(tb.spin_integral[wi], tb.spin_integral[wi + 1], cf - wi as f64)
        / tb.spin_integral[200];
    let c = win(q, 0.07, 0.43, 0.05);
    v.root.yaw += g;
    pivot_steps(&mut v, g, TAU * 0.42, 0.5, 12.0, c);
    v.root.x += 3.5 * c * sin_tau(g / TAU);
    v.root.z += 3.5 * c * cos_tau(g / TAU);
    v.root.roll += 6.0 * DEG * c * sin_tau(r * 3.0);
    v.head.roll += 9.0 * DEG * c * sin_tau(r * 3.0 - 0.12);

    let w = win(q, 0.64, 0.85, 0.05);
    let l = (q - 0.64) / 0.115;
    v.leg_fl.z += 3.5 * w * sin_tau(l);
    v.leg_bl.z += 3.0 * w * sin_tau(l - 0.3);
    v.leg_fr.z += 2.0 * w * sin_tau(l - 0.5);
    v.leg_br.y += 2.0 * w * sin_tau(l - 0.2);
    v.head.roll += 7.0 * DEG * w * sin_tau(l * 0.5);
    v.tail.curl_up += 40.0 * DEG * bump(q, 0.745, 0.05);
    v.eyes.dizzy = smoothstep(0.12, 0.2, q) * (1.0 - smoothstep(0.885, 0.9, q));
    head_shake(&mut v, q, 0.885, 0.985, 3.0);
    v.eyes.phase = if q < 0.92 { 3.0 * q * TAU } else { 0.0 };
    v.fx.stars = smoothstep(0.52, 0.6, q) * (1.0 - smoothstep(0.85, 0.9, q));
    v.fx.phase = if q < 0.95 { frac(q * 3.0) } else { 0.0 };
    v
}

pub fn stretch_at(q: f64, height: f64) -> CatPose {
    let r = clamp(height / 34.0, 0.0, 1.0);
    let g = 0.5 - 0.5 * cos_tau(2.0 * q);
    let c = 0.5 - 0.5 * cos_tau(q);
    let mut w = pose_idle(0.0);
    w.pelvis.x = 0.0;
    w.pelvis.y = 32.0 - 2.0 * r;
    w.pelvis.z = -20.0 - 1.5 * c;
    w.chest.x = 0.0;
    w.chest.y = 15.5 + 8.0 * r + 0.6 * g;
    w.chest.z = 11.0 - c;
    w.head.x = 0.0;
    w.head.y = 32.0 + 27.0 * r + 0.8 * g;
    w.head.z = 21.0 - 9.0 * r - c;
    w.head.yaw = 0.0;
    w.head.roll = 3.0 * DEG * sin_tau(q);
    w.head.pitch = (4.0 - 2.0 * r) * DEG;
    w.ear_l.pitch = 14.0 * DEG;
    w.ear_l.splay = 8.0 * DEG;
    w.ear_r.pitch = 14.0 * DEG;
    w.ear_r.splay = 8.0 * DEG;
    w.tail.lift = 74.0 * DEG;
    w.tail.curl_up = 34.0 * DEG;
    w.tail.side = 12.0 * DEG * sin_tau(q);
    w.tail.curl_side = 34.0 * DEG * sin_tau(q - 0.14);

    for (f_id, b_id, sign) in [(LegId::FL, LegId::BL, 1.0), (LegId::FR, LegId::BR, -1.0)] {
        let pf = w.leg_mut(f_id);
        pf.x = sign * (6.5 - r);
        pf.y = height;
        pf.z = PAW_REACH_Z;
        pf.curl = 0.0;
        w.leg_mut(b_id).z = -22.0;
    }
    w.eyes.open = 1.0 - bump(q, 0.5, 0.05);
    w
}

pub fn meow_at(q: f64) -> f64 {
    smoothstep(0.03, MEOW_UP, q) * (1.0 - smoothstep(MEOW_DOWN, MEOW_END, q))
        - 0.16 * bump(q, 0.03, 0.05)
}

pub fn apply_scream(p: &mut CatPose, v: f64, loud: f64, clock: f64) {
    let c = v * (0.6 + 0.4 * loud);
    let w = clamp(v, 0.0, 1.0);
    let l = v.max(0.0) * loud;
    p.pelvis.y += -1.5 * c;
    p.chest.y += 3.0 * c;
    p.chest.z += 1.5 * c;
    p.head.y += 6.0 * c;
    p.head.z += 3.0 * c;
    p.head.pitch += -19.0 * DEG * c;
    p.ear_l.pitch += 20.0 * DEG * c;
    p.ear_l.splay += 16.0 * DEG * c;
    p.ear_r.pitch += 20.0 * DEG * c;
    p.ear_r.splay += 16.0 * DEG * c;
    p.tail.lift += 16.0 * DEG * c;
    p.tail.curl_up += -22.0 * DEG * c;

    p.mouth.open = p
        .mouth
        .open
        .max(w * (0.62 + 0.38 * loud) * (1.0 + 0.07 * (clock * 41.0).sin()));
    p.head.x += 0.5 * l * (clock * 67.0).sin();
    p.head.roll += 1.6 * DEG * l * (clock * 53.0).sin();
    p.eyes.happy = p.eyes.happy.max(smoothstep(0.3, 0.7, v));
    p.fx.meow = p.fx.meow.max(w);
    p.fx.loud = loud;
    p.fx.boil = ((clock * 7.0).floor() as i64).rem_euclid(3) as f64;
}

pub fn pose_meow(q: f64) -> CatPose {
    let mut p = pose_idle(0.0);
    apply_scream(&mut p, meow_at(q), 1.0, q * 1.1);
    p
}

pub fn pose_roll(q: f64) -> CatPose {
    let mut v = roll_base();
    let r = TAU * q;
    v.root.pitch = r;
    let g = (0.5 + 0.5 * (r - 130.0 * DEG).cos()).powf(1.5);
    v.ear_l.pitch = (10.0 + 85.0 * g) * DEG;
    v.ear_r.pitch = v.ear_l.pitch;
    v.root.y = 2.0 * g;
    v.shadow.scale = 1.0 - 0.06 * g;
    v
}

pub fn eval_clip(id: ClipId, t: f64, yaw: f64) -> CatPose {
    match id {
        ClipId::Idle => pose_idle(t),
        ClipId::Walk => pose_walk(t),
        ClipId::Run => pose_run(t),
        ClipId::Sit => pose_sit(t),
        ClipId::Loading => pose_loading(t),
        ClipId::LieDown => pose_lie_down(t),
        ClipId::Sleep => pose_sleep(t),
        ClipId::Wake => pose_wake(t),
        ClipId::PawLeft => pose_paw_left(t, yaw),
        ClipId::PawRight => pose_paw_right(t, yaw),
        ClipId::PawBoth => pose_paw_both(t, yaw),
        ClipId::SpinFall => pose_spin_fall(t),
        ClipId::Purr360 => pose_purr360(t),
        ClipId::Stretch => stretch_at(t, 0.0),
        ClipId::Meow => pose_meow(t),
        ClipId::Roll => pose_roll(t),
    }
}
