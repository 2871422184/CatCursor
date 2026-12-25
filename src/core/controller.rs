use std::f64::consts::PI;

use super::animals::{apply_scream_for, eval_clip_for, stretch_at_for};
use super::clips::{ClipId, DEFAULT_HEADING, MEOW_DOWN, MEOW_UP, PAW_HIT, meow_at};
use super::coats::AnimalId;
use super::math::{TAU, clamp, frac, lerp, sin_e, smoothstep, soft_clamp, wrap_angle};
use super::pose::{ALL_LEGS, BLEND_CHANNELS, CHANNEL_META, CatPose, LegId, ROOT_YAW_CHANNEL};
use super::shake::{ShakeDetector, ShakeKind, ShakeReading};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PawSide {
    Left,
    Right,
    Both,
}

impl PawSide {
    pub const fn clip(self) -> ClipId {
        match self {
            Self::Left => ClipId::PawLeft,
            Self::Right => ClipId::PawRight,
            Self::Both => ClipId::PawBoth,
        }
    }

    pub fn legs(self) -> &'static [LegId] {
        match self {
            Self::Left => &[LegId::FL],
            Self::Right => &[LegId::FR],
            Self::Both => &[LegId::FL, LegId::FR],
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct GrabOpts {
    pub height: f64,
    pub dy: f64,
    pub until_ms: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct GripOutput {
    pub x: f64,
    pub y: f64,
    pub g: f64,
    pub on: bool,
}

#[derive(Debug, Clone)]
pub struct ControllerOutput {
    pub pose: CatPose,
    pub x: f64,
    pub y: f64,
    pub scale: f64,
    pub state: &'static str,
    pub hotspot_x: f64,
    pub hotspot_y: f64,
    pub grip: Option<GripOutput>,
    pub away: f64,
}

struct GaitFacts {
    stride: f64,
    mid: [f64; 4],
    air: [f64; 72],
}

impl GaitFacts {
    fn air_at(&self, phase: f64) -> f64 {
        let idx = ((frac(phase) * 72.0).floor() as usize) % 72;
        self.air[idx]
    }
}

struct ControllerFacts {
    sit_at: f64,
    rise_at: f64,
    walk: GaitFacts,
    run: GaitFacts,
    hit: f64,
    reach: f64,
    spin: f64,
    spin0: f64,
}

fn compute_facts(animal: AnimalId) -> ControllerFacts {
    let sit0 = eval_clip_for(animal, ClipId::Sit, 0.0, DEFAULT_HEADING);
    let mut sit_at = 0.0;
    let mut best_d = 1e9;
    for w in 0..=80 {
        let t = lerp(0.0, 0.6, w as f64 / 80.0);
        let p = eval_clip_for(animal, ClipId::LieDown, t, DEFAULT_HEADING);
        let d = (p.pelvis.x - sit0.pelvis.x).powi(2)
            + (p.pelvis.y - sit0.pelvis.y).powi(2)
            + (p.pelvis.z - sit0.pelvis.z).powi(2)
            + (p.chest.x - sit0.chest.x).powi(2)
            + (p.chest.y - sit0.chest.y).powi(2)
            + (p.chest.z - sit0.chest.z).powi(2)
            + (p.head.x - sit0.head.x).powi(2)
            + (p.head.y - sit0.head.y).powi(2)
            + (p.head.z - sit0.head.z).powi(2);
        if d < best_d {
            best_d = d;
            sit_at = t;
        }
    }

    let idle0 = eval_clip_for(animal, ClipId::Idle, 0.0, DEFAULT_HEADING);
    let mut rise_at = 0.35;
    for g in 0..=100 {
        let t = g as f64 / 100.0;
        if eval_clip_for(animal, ClipId::Wake, t, DEFAULT_HEADING).pelvis.y > 0.8 * idle0.pelvis.y {
            rise_at = t;
            break;
        }
    }

    let build_gait = |clip: ClipId| -> GaitFacts {
        let stride = clip.stride_length().unwrap_or(60.0);
        let mut lo = [1e9_f64; 4];
        let mut hi = [-1e9_f64; 4];
        let mut airborne = [false; 72];
        for i in 0..72 {
            let p = eval_clip_for(animal, clip, i as f64 / 72.0, DEFAULT_HEADING);
            let mut min_y = 1e9_f64;
            for leg in ALL_LEGS {
                let lp = p.leg(leg);
                let idx = leg as usize;
                min_y = min_y.min(lp.y);
                lo[idx] = lo[idx].min(lp.z);
                hi[idx] = hi[idx].max(lp.z);
            }
            airborne[i] = min_y > 0.4;
        }
        let mut mid = [0.0; 4];
        for i in 0..4 {
            mid[i] = (lo[i] + hi[i]) * 0.5;
        }
        let mut air = [-1.0; 72];
        for i in 0..72 {
            if !airborne[i] {
                continue;
            }
            let mut before = 0usize;
            while before < 72 && airborne[(i + 72 - before - 1) % 72] {
                before += 1;
            }
            let mut after = 0usize;
            while after < 72 && airborne[(i + after + 1) % 72] {
                after += 1;
            }
            air[i] = (before as f64 + 0.5) / (before + after + 1) as f64;
        }
        GaitFacts { stride, mid, air }
    };

    let walk = build_gait(ClipId::Walk);
    let run = build_gait(ClipId::Run);
    let reach = super::clips::PAW_REACH_Z + 1.8;
    let l0 = eval_clip_for(animal, ClipId::Loading, 0.0, DEFAULT_HEADING).spinner.phase;
    let l2 = eval_clip_for(animal, ClipId::Loading, 0.02, DEFAULT_HEADING).spinner.phase;
    let spin = ((l2 - l0 + 1.0).rem_euclid(1.0)) / 0.02 / ClipId::Loading.duration();

    ControllerFacts {
        sit_at,
        rise_at,
        walk,
        run,
        hit: PAW_HIT,
        reach,
        spin,
        spin0: l0,
    }
}

// TUNE constants matching controller.js wA verbatim
const TUNE_TOW: f64 = 0.026;
const TUNE_TOW_MAX: f64 = 34.0;
const TUNE_BACK: f64 = 200.0;
const TUNE_BACK_LAG: f64 = 0.06;
const TUNE_LEAD_LO: f64 = 0.045;
const TUNE_LEAD_HI: f64 = 0.115;
const TUNE_LOOK: f64 = 0.12;
const TUNE_TURN: f64 = 21.0;
const TUNE_TURN_MAX: f64 = 17.0;
const TUNE_DASH: f64 = 0.3;
const TUNE_JUMP_PX: f64 = 150.0;
const TUNE_WALK_ON: f64 = 20.0;
const TUNE_WALK_OFF: f64 = 9.0;
const TUNE_RUN_ON: f64 = 185.0;
const TUNE_RUN_OFF: f64 = 130.0;
const TUNE_WALK_RATE: f64 = 3.5;
const TUNE_RUN_RATE: f64 = 4.6;
const TUNE_STRETCH_LO: f64 = 1.32;
const TUNE_STRETCH_HI: f64 = 1.8;
const TUNE_EASE_WALK: f64 = 2.4;
const TUNE_EASE_RUN: f64 = 2.9;
const TUNE_STEP_AT: f64 = 9.0;
const TUNE_STEP_MAX: f64 = 17.0;
const TUNE_SETTLE_AT: f64 = 2.2;
const TUNE_SIT_AFTER: f64 = 1.0;
const TUNE_SLEEP_AFTER: f64 = 2.2;
const TUNE_FACE_AFTER: f64 = 0.5;
const TUNE_WAKE_PX: f64 = 5.0;
const TUNE_RUN_WAKE_PX: f64 = 26.0;
const TUNE_FAST_WAKE: f64 = 0.26;
const TUNE_COOLDOWN: f64 = 1.2;
const TUNE_QUIET: f64 = 0.35;
const TUNE_ROLL_RATE_LO: f64 = 1.15;
const TUNE_ROLL_RATE_HI: f64 = 3.0;
const TUNE_ROLL_PX_LO: f64 = 250.0;
const TUNE_ROLL_PX_HI: f64 = 4500.0;
const TUNE_ROLL_QUIET: f64 = 0.16;
const TUNE_ROLL_FINISH: f64 = 3.3;
const TUNE_ROLL_UP: f64 = 0.9;
const TUNE_ROLL_DEMO: f64 = 1.6;

#[derive(Debug, Clone, Copy)]
struct HistPt {
    x: f64,
    y: f64,
    t: f64,
}

#[derive(Debug, Clone, Copy)]
struct DashState {
    v: f64,
    max: f64,
}

#[derive(Debug, Clone, Copy)]
struct TurnTarget {
    to: f64,
    w: f64,
}

#[derive(Debug, Clone, Copy)]
struct DemoLoop {
    t: f64,
    dur: f64,
    r: f64,
    s: f64,
    yaw: f64,
    x: f64,
    z: f64,
    px: f64,
    py: f64,
}

#[derive(Debug, Clone, Copy)]
struct ActiveState {
    name: ClipId,
    t: f64,
    full: bool,
    hx: Option<f64>,
    hz: Option<f64>,
    len: f64,
    far: f64,
    v: f64,
    sum: f64,
}

#[derive(Debug, Clone, Copy)]
struct PawState {
    side: PawSide,
    t: f64,
    hit: bool,
    now: bool,
    chained: bool,
    hx: Option<f64>,
    hz: Option<f64>,
    mv: Option<f64>,
}

#[derive(Debug, Clone, Copy)]
struct MeowState {
    t: f64,
    clock: f64,
    loud: f64,
    to: f64,
}

#[derive(Debug, Clone, Copy)]
struct GrabState {
    on: bool,
    g: f64,
    h: f64,
    dy: f64,
    off: f64,
    t: f64,
    until: f64,
    x: f64,
    z: f64,
}

#[derive(Debug, Clone, Copy)]
struct BlendState {
    dur: f64,
    t: f64,
    fresh: bool,
}

#[derive(Debug, Clone, Copy)]
struct FootStep {
    u: f64,
    dur: f64,
    x: f64,
    z: f64,
    h: f64,
    tx: Option<f64>,
    tz: Option<f64>,
}

#[derive(Debug, Clone, Copy)]
struct FootState {
    x: f64,
    z: f64,
    y: f64,
    bx: f64,
    bz: f64,
    rx: f64,
    rz: f64,
    h: f64,
    curl: f64,
    step: Option<FootStep>,
    down: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum GaitMode {
    Idle,
    Walk,
    Run,
}

pub struct CatController {
    animal: AnimalId,
    facts: ControllerFacts,
    scale: f64,
    reach_scale: f64,
    eff_reach: f64,
    stay_at: Option<(f64, f64)>,
    reduced_motion: bool,
    bound_w: f64,
    bound_h: f64,

    // Pointer state
    ptr_x: f64,
    ptr_y: f64,
    ptr_t: Option<f64>,
    ptr_hist: Vec<HistPt>,
    ptr_seen: bool,

    shake: ShakeDetector,
    now_ms: f64,
    hold_blend: f64,
    hold_x: f64,
    hold_z: f64,
    shake_reading: ShakeReading,
    shake_armed: bool,
    last_shake_ms: f64,
    hard_cd_ms: f64,
    soft_cd_ms: f64,
    pending_shake: Option<ClipId>,
    soft_blocked: bool,

    // World root
    pos_x: f64,
    pos_z: f64,
    vel_x: f64,
    vel_z: f64,
    yaw: f64,
    yaw_vel: f64,
    turn_dir: f64,
    target_yaw: f64,

    // Target tracking
    tgt_x: f64,
    tgt_z: f64,
    dash: Option<DashState>,
    back_accum: f64,
    orbit_mode: bool,
    back_side: f64,
    turn_target: Option<TurnTarget>,
    demo_loop: Option<DemoLoop>,
    pending_rest: Option<ClipId>,

    // Gait & locomotion
    speed_smooth: f64,
    gait: GaitMode,
    gait_phase: f64,
    idle_phase: f64,
    walk_stop_t: f64,
    run_hold_t: f64,
    overspeed: f64,
    wake_hop: f64,
    air_hop: f64,
    idle_time: f64,
    still_x: f64,
    still_y: f64,
    still_slop: f64,

    // Active clip state
    act: ActiveState,
    loading_flag: bool,
    loading_until: f64,
    spin_accum: f64,
    spin_alpha: f64,
    paw: Option<PawState>,
    paw_queue: Vec<PawSide>,
    dash_paw_queue: Option<Vec<PawSide>>,
    meow: Option<MeowState>,
    grab: Option<GrabState>,

    // Scroll roll
    roll_d: f64,
    roll_dir: f64,
    roll_rate: f64,
    roll_until: f64,
    roll_demo: f64,

    // Quintic pose transition smoother
    prev_pose: [f64; BLEND_CHANNELS],
    prev2_pose: [f64; BLEND_CHANNELS],
    cur_pose: [f64; BLEND_CHANNELS],
    blend_off: [f64; BLEND_CHANNELS],
    blend_vel: [f64; BLEND_CHANNELS],
    blend: Option<BlendState>,
    last_dt: f64,
    fx_phase: f64,
    eye_phase: f64,

    // Secondary motion springs
    spring_vx: f64,
    spring_vz: f64,
    spring_tx: f64,
    spring_tz: f64,
    spring_ax: f64,
    spring_az: f64,
    tail_spring_x: f64,
    tail_spring_v: f64,
    look_yaw: f64,
    look_ex: f64,
    look_ey: f64,
    look_w: f64,

    feet: [Option<FootState>; 4],
    last_output: Option<ControllerOutput>,
}

fn is_spin_or_purr(id: ClipId) -> bool {
    matches!(id, ClipId::SpinFall | ClipId::Purr360)
}

fn is_resting(id: ClipId) -> bool {
    matches!(id, ClipId::Sit | ClipId::LieDown | ClipId::Sleep)
}

fn quintic_basis(dur: f64, t: f64) -> (f64, f64) {
    let s = (t / dur).min(1.0);
    let s3 = s * s * s;
    let s4 = s3 * s;
    let s5 = s4 * s;
    (
        1.0 - 10.0 * s3 + 15.0 * s4 - 6.0 * s5,
        (s - 6.0 * s3 + 8.0 * s4 - 3.0 * s5) * dur,
    )
}

impl CatController {
    pub fn new(x: f64, y: f64, scale: f64) -> Self {
        let animal = AnimalId::Cat;
        let facts = compute_facts(animal);
        let dv = sin_e();
        let reach = facts.reach;
        let heading = DEFAULT_HEADING;
        let wx = x / scale;
        let wz = y / (scale * dv);
        let pos_x = wx - reach * heading.sin();
        let pos_z = wz - reach * heading.cos();

        let mut prev_pose = [0.0; BLEND_CHANNELS];
        eval_clip_for(animal, ClipId::Idle, 0.0, heading).pack_blend(&mut prev_pose);

        Self {
            animal,
            facts,
            scale,
            reach_scale: 1.0,
            eff_reach: reach,
            stay_at: None,
            reduced_motion: false,
            bound_w: f64::INFINITY,
            bound_h: f64::INFINITY,
            ptr_x: x,
            ptr_y: y,
            ptr_t: None,
            ptr_hist: Vec::new(),
            ptr_seen: false,
            shake: ShakeDetector::new(),
            now_ms: 0.0,
            hold_blend: 0.0,
            hold_x: 0.0,
            hold_z: 0.0,
            shake_reading: ShakeReading::default(),
            shake_armed: true,
            last_shake_ms: -1e9,
            hard_cd_ms: -1e9,
            soft_cd_ms: -1e9,
            pending_shake: None,
            soft_blocked: false,
            pos_x,
            pos_z,
            vel_x: 0.0,
            vel_z: 0.0,
            yaw: heading,
            yaw_vel: 0.0,
            turn_dir: 0.0,
            target_yaw: heading,
            tgt_x: wx,
            tgt_z: wz,
            dash: None,
            back_accum: 0.0,
            orbit_mode: false,
            back_side: 0.0,
            turn_target: None,
            demo_loop: None,
            pending_rest: None,
            speed_smooth: 0.0,
            gait: GaitMode::Idle,
            gait_phase: 0.0,
            idle_phase: 0.0,
            walk_stop_t: 0.0,
            run_hold_t: 0.0,
            overspeed: 0.0,
            wake_hop: 0.0,
            air_hop: 0.0,
            idle_time: 0.0,
            still_x: x,
            still_y: y,
            still_slop: 0.0,
            act: ActiveState {
                name: ClipId::Idle,
                t: 0.0,
                full: false,
                hx: None,
                hz: None,
                len: 0.0,
                far: 0.0,
                v: 0.0,
                sum: 0.0,
            },
            loading_flag: false,
            loading_until: 0.0,
            spin_accum: 0.0,
            spin_alpha: 0.0,
            paw: None,
            paw_queue: Vec::new(),
            dash_paw_queue: None,
            meow: None,
            grab: None,
            roll_d: 0.0,
            roll_dir: 1.0,
            roll_rate: 0.0,
            roll_until: -1e9,
            roll_demo: -1e9,
            prev_pose,
            prev2_pose: prev_pose,
            cur_pose: prev_pose,
            blend_off: [0.0; BLEND_CHANNELS],
            blend_vel: [0.0; BLEND_CHANNELS],
            blend: None,
            last_dt: 1.0 / 60.0,
            fx_phase: 0.0,
            eye_phase: 0.0,
            spring_vx: 0.0,
            spring_vz: 0.0,
            spring_tx: 0.0,
            spring_tz: 0.0,
            spring_ax: 0.0,
            spring_az: 0.0,
            tail_spring_x: 0.0,
            tail_spring_v: 0.0,
            look_yaw: 0.0,
            look_ex: 0.0,
            look_ey: 0.0,
            look_w: 1.0,
            feet: [None; 4],
            last_output: None,
        }
    }

    #[inline]
    fn to_world_x(&self, sx: f64) -> f64 {
        sx / self.scale
    }
    #[inline]
    fn to_world_z(&self, sy: f64) -> f64 {
        sy / (self.scale * sin_e())
    }
    #[inline]
    fn to_screen_x(&self, wx: f64) -> f64 {
        wx * self.scale
    }
    #[inline]
    fn to_screen_y(&self, wz: f64) -> f64 {
        wz * self.scale * sin_e()
    }

    pub fn set_bounds(&mut self, w: f64, h: f64) {
        self.bound_w = if w > 0.0 { w } else { f64::INFINITY };
        self.bound_h = if h > 0.0 { h } else { f64::INFINITY };
        let nx = clamp(self.ptr_x, 0.0, self.bound_w);
        let ny = clamp(self.ptr_y, 0.0, self.bound_h);
        if nx != self.ptr_x || ny != self.ptr_y {
            self.ptr_x = nx;
            self.ptr_y = ny;
            self.ptr_hist.clear();
            self.shake.reset();
            if self.stay_at.is_none() {
                self.start_dash();
            }
        }
    }

    /// Sets the follow distance multiplier relative to the original paw reach (`1.0` = original).
    pub fn set_reach_scale(&mut self, scale: f64) {
        if scale.is_finite() && scale > 0.0 {
            self.reach_scale = clamp(scale, 1.0, 3.0);
        }
    }

    /// Switches the active animal species (recomputes gait/rest facts when changed).
    pub fn set_animal(&mut self, animal: AnimalId) {
        if self.animal != animal {
            self.animal = animal;
            self.facts = compute_facts(animal);
            self.start_blend(0.18);
        }
    }

    /// Anchors the cat at a fixed stage center `(sx, sy)` for showcase preview mode,
    /// where the cat stays centered and tracks the pointer with head & eyes only.
    pub fn set_stay_at(&mut self, pos: Option<(f64, f64)>) {
        self.stay_at = pos;
        if let Some((sx, sy)) = pos {
            self.dash = None;
            self.demo_loop = None;
            self.shake.reset();
            self.shake_reading = ShakeReading::default();
            self.ptr_hist.clear();
            self.still_x = sx;
            self.still_y = sy;
        }
    }

    /// Repositions the cat's anchor/target to `(sx, sy)` without abrupt teleporting of feet.
    pub fn recenter_to(&mut self, sx: f64, sy: f64) {
        let wx = self.to_world_x(sx);
        let wz = self.to_world_z(sy);
        self.pos_x = wx;
        self.pos_z = wz;
        self.tgt_x = wx + self.facts.reach * DEFAULT_HEADING.sin();
        self.tgt_z = wz + self.facts.reach * DEFAULT_HEADING.cos();
        self.yaw = DEFAULT_HEADING;
        self.target_yaw = DEFAULT_HEADING;
        self.yaw_vel = 0.0;
        self.vel_x = 0.0;
        self.vel_z = 0.0;
        self.speed_smooth = 0.0;
        self.dash = None;
        self.turn_target = None;
        self.feet = [None; 4];
    }

    pub fn set_scale(&mut self, new_scale: f64) {
        if !(new_scale > 0.0) || (new_scale - self.scale).abs() < 1e-9 {
            return;
        }
        let old_wx = self.to_world_x(self.ptr_x);
        let old_wz = self.to_world_z(self.ptr_y);
        self.scale = new_scale;
        let dx = self.to_world_x(self.ptr_x) - old_wx;
        let dz = self.to_world_z(self.ptr_y) - old_wz;
        self.pos_x += dx;
        self.pos_z += dz;
        self.tgt_x += dx;
        self.tgt_z += dz;
        self.hold_x += dx;
        self.hold_z += dz;
        if let Some(hx) = self.act.hx.as_mut() {
            *hx += dx;
        }
        if let Some(hz) = self.act.hz.as_mut() {
            *hz += dz;
        }
        if let Some(g) = self.grab.as_mut() {
            g.x += dx;
            g.z += dz;
        }
        if let Some(d) = self.demo_loop.as_mut() {
            d.x += dx;
            d.z += dz;
        }
        if let Some(p) = self.paw.as_mut() {
            if let Some(hx) = p.hx.as_mut() {
                *hx += dx;
            }
            if let Some(hz) = p.hz.as_mut() {
                *hz += dz;
            }
        }
        for f in self.feet.iter_mut().flatten() {
            f.x += dx;
            f.z += dz;
            if let Some(st) = f.step.as_mut() {
                st.x += dx;
                st.z += dz;
                if let Some(tx) = st.tx.as_mut() {
                    *tx += dx;
                }
                if let Some(tz) = st.tz.as_mut() {
                    *tz += dz;
                }
            }
        }
    }

    fn start_blend(&mut self, dur: f64) {
        self.blend = Some(BlendState {
            dur,
            t: 0.0,
            fresh: true,
        });
    }

    fn switch_state(&mut self, name: ClipId, blend_dur: f64, start_t: f64) {
        if is_spin_or_purr(self.act.name) || self.act.name == ClipId::LieDown {
            let s = self.prev_pose[ROOT_YAW_CHANNEL];
            self.yaw = wrap_angle(self.yaw + s);
            self.target_yaw = wrap_angle(self.target_yaw + s);
            self.prev2_pose[ROOT_YAW_CHANNEL] -= s;
            self.prev_pose[ROOT_YAW_CHANNEL] = 0.0;
            self.yaw_vel = 0.0;
        }
        self.act = ActiveState {
            name,
            t: start_t,
            full: false,
            hx: None,
            hz: None,
            len: 0.0,
            far: 0.0,
            v: 0.0,
            sum: 0.0,
        };
        self.start_blend(blend_dur);
    }

    fn start_dash(&mut self) {
        let d = (self.to_world_x(self.ptr_x) - self.pos_x)
            .hypot(self.to_world_z(self.ptr_y) - self.pos_z)
            - self.eff_reach;
        self.dash = Some(DashState {
            v: 0.0,
            max: clamp(d / TUNE_DASH, 500.0, 9000.0),
        });
    }

    pub fn pointer_move(&mut self, x: f64, y: f64, now_ms: f64) {
        if !x.is_finite() || !y.is_finite() {
            return;
        }
        let mut t = if now_ms.is_finite() { now_ms } else { self.now_ms };
        let x = clamp(x, 0.0, self.bound_w);
        let y = clamp(y, 0.0, self.bound_h);
        if self.stay_at.is_some() {
            self.ptr_x = x;
            self.ptr_y = y;
            self.ptr_t = Some(t);
            self.ptr_seen = true;
            return;
        }
        let dist = (x - self.ptr_x).hypot(y - self.ptr_y);
        let dt_ms = self.ptr_t.map(|pt| t - pt).unwrap_or(1e9);
        if dt_ms < 0.0 {
            t = self.ptr_t.unwrap();
        }
        let jumped = dist > TUNE_JUMP_PX && (dt_ms > 70.0 || !self.ptr_seen);
        self.ptr_x = x;
        self.ptr_y = y;
        self.ptr_t = Some(t);
        self.ptr_seen = true;
        if jumped {
            self.start_dash();
            self.shake.reset();
            self.ptr_hist.clear();
        }
        self.ptr_hist.push(HistPt { x, y, t });
        if self.ptr_hist.len() > 400 {
            self.ptr_hist.drain(0..200);
        }
        if let Some(dl) = self.demo_loop {
            if (x - dl.px).hypot(y - dl.py) > 18.0 {
                self.demo_loop = None;
            }
        }
        if !jumped && self.demo_loop.is_none() && self.shake.add(x, y, t) {
            self.check_shake(t);
        }
    }

    fn check_shake(&mut self, now_ms: f64) {
        let r = self.shake.read(now_ms);
        self.shake_reading = r;
        if r.n >= 2 {
            self.last_shake_ms = now_ms;
        }
        if let Some(kind) = r.kind {
            if self.act.name == ClipId::SpinFall
                || self.grab.is_some()
                || !self.shake_armed
                || now_ms < self.hard_cd_ms
            {
                return;
            }
            if kind == ShakeKind::Soft
                && (self.soft_blocked
                    || now_ms < self.soft_cd_ms
                    || self.act.name == ClipId::Purr360)
            {
                return;
            }
            self.pending_shake = Some(match kind {
                ShakeKind::Hard => ClipId::SpinFall,
                ShakeKind::Soft => ClipId::Purr360,
            });
            self.shake_armed = false;
        }
    }

    pub fn scroll(&mut self, dx: f64, dy: f64, now_ms: f64) {
        let s = if dy.abs() >= dx.abs() { dy } else { dx };
        if s == 0.0 || !s.is_finite() {
            return;
        }
        self.roll_d += clamp(s, -600.0, 600.0);
        self.roll_dir = if s > 0.0 { 1.0 } else { -1.0 };
        let base_t = if now_ms.is_finite() {
            now_ms.min(self.now_ms + 100.0)
        } else {
            self.now_ms
        };
        self.roll_until = self.roll_until.max(base_t + TUNE_ROLL_QUIET * 1000.0);
    }

    pub fn press(&mut self, side: PawSide, x: f64, y: f64, now_ms: f64) {
        if x.is_finite() && y.is_finite() {
            self.pointer_move(x, y, now_ms);
        }
        self.demo_loop = None;
        self.pending_rest = None;
        self.idle_time = 0.0;
        self.still_x = self.ptr_x;
        self.still_y = self.ptr_y;
        self.still_slop = 0.0;
        if self.act.name == ClipId::SpinFall || self.grab.as_ref().is_some_and(|g| g.on) {
            return;
        }
        if let Some(q) = self.dash_paw_queue.as_mut() {
            q.push(side);
            if q.len() > 3 {
                q.remove(0);
            }
            return;
        }
        if self.dash.is_some() {
            self.wake_up(true);
            self.dash_paw_queue = Some(vec![side]);
            return;
        }
        self.queue_paw(side);
    }

    fn wake_up(&mut self, fast: bool) {
        let cur = self.act.name;
        if matches!(cur, ClipId::Sit | ClipId::Loading | ClipId::Roll)
            || (cur == ClipId::LieDown && self.act.t < self.facts.sit_at + 0.12)
        {
            self.switch_state(ClipId::Idle, 0.17, 0.0);
            self.gait = GaitMode::Idle;
            self.idle_phase = 0.0;
        } else if cur == ClipId::Purr360 {
            self.switch_state(ClipId::Idle, 0.14, 0.0);
            self.gait = GaitMode::Idle;
            self.idle_phase = 0.0;
        } else if matches!(cur, ClipId::LieDown | ClipId::Sleep) {
            self.switch_state(
                ClipId::Wake,
                if cur == ClipId::Sleep { 0.05 } else { 0.12 },
                0.0,
            );
            self.act.full = !fast;
            if fast && !self.reduced_motion {
                self.wake_hop = 1.0;
            }
        } else if cur == ClipId::Wake && fast && self.act.full {
            if self.act.t > self.facts.rise_at {
                self.switch_state(ClipId::Idle, 0.16, 0.0);
                self.gait = GaitMode::Idle;
                self.idle_phase = 0.0;
            } else {
                self.act.full = false;
            }
        }
    }

    fn queue_paw(&mut self, side: PawSide) {
        if self.act.name == ClipId::Purr360 {
            self.switch_state(ClipId::Idle, 0.12, 0.0);
        }
        if is_resting(self.act.name)
            || matches!(self.act.name, ClipId::Wake | ClipId::Loading | ClipId::Roll)
        {
            self.switch_state(ClipId::Idle, 0.13, 0.0);
            self.idle_phase = 0.0;
            self.gait = GaitMode::Idle;
        }
        if self.paw.is_none() {
            self.paw = Some(PawState {
                side,
                t: 0.0,
                hit: false,
                now: false,
                chained: false,
                hx: None,
                hz: None,
                mv: None,
            });
            self.paw_queue.clear();
            return;
        }
        if self.paw_queue.len() < 3 {
            self.paw_queue.push(side);
        } else {
            self.paw_queue[2] = side;
        }
    }

    pub fn meow(&mut self, loud: f64) {
        if self.act.name == ClipId::SpinFall {
            return;
        }
        let loud = if loud.is_finite() {
            clamp(loud, 0.0, 1.0)
        } else {
            1.0
        };
        self.idle_time = 0.0;
        self.still_slop = 0.0;
        self.still_x = self.ptr_x;
        self.still_y = self.ptr_y;
        if matches!(self.act.name, ClipId::LieDown | ClipId::Sleep | ClipId::Wake) {
            self.switch_state(ClipId::Idle, 0.16, 0.0);
            self.idle_phase = 0.0;
            self.gait = GaitMode::Idle;
        }
        let Some(m) = self.meow.as_mut() else {
            self.meow = Some(MeowState {
                t: 0.0,
                clock: 0.0,
                loud,
                to: loud,
            });
            return;
        };
        m.to = loud;
        if m.t > MEOW_DOWN {
            let s = meow_at(m.t);
            let mut lo = 0.05;
            let mut hi = MEOW_UP;
            for _ in 0..12 {
                let mid = (lo + hi) * 0.5;
                if meow_at(mid) < s {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            m.t = lo;
        } else if m.t > MEOW_UP {
            m.t = MEOW_UP;
        }
    }

    pub fn grab(&mut self, opts: GrabOpts) -> bool {
        if self.act.name == ClipId::SpinFall {
            return false;
        }
        self.demo_loop = None;
        self.turn_target = None;
        self.pending_rest = None;
        self.dash_paw_queue = None;
        self.paw = None;
        self.paw_queue.clear();
        self.still_slop = 0.0;
        if self.act.name != ClipId::Idle {
            self.switch_state(ClipId::Idle, 0.16, 0.0);
            self.idle_phase = 0.0;
            self.gait = GaitMode::Idle;
        }
        let prev = self.grab;
        self.grab = Some(GrabState {
            on: true,
            g: prev.map(|p| p.g).unwrap_or(0.0),
            h: opts.height,
            dy: opts.dy,
            off: prev.map(|p| p.off).unwrap_or(0.0),
            t: prev.map(|p| p.t).unwrap_or(0.0),
            until: opts.until_ms,
            x: 0.0,
            z: 0.0,
        });
        true
    }

    pub fn drop_grab(&mut self) {
        if let Some(g) = self.grab.as_mut() {
            g.on = false;
        }
    }

    pub fn trigger(&mut self, clip: ClipId) {
        if self.grab.is_some_and(|g| g.until.is_finite()) {
            self.drop_grab();
        }
        self.demo_loop = None;
        self.dash = None;
        self.turn_target = None;
        self.pending_rest = None;
        match clip {
            ClipId::PawLeft => {
                if self.act.name != ClipId::SpinFall {
                    self.queue_paw(PawSide::Left);
                    self.idle_time = 0.0;
                }
            }
            ClipId::PawRight => {
                if self.act.name != ClipId::SpinFall {
                    self.queue_paw(PawSide::Right);
                    self.idle_time = 0.0;
                }
            }
            ClipId::PawBoth => {
                if self.act.name != ClipId::SpinFall {
                    self.queue_paw(PawSide::Both);
                    self.idle_time = 0.0;
                }
            }
            ClipId::Meow => self.meow(1.0),
            ClipId::SpinFall | ClipId::Purr360 => {
                self.paw = None;
                self.paw_queue.clear();
                self.dash_paw_queue = None;
                if self.stay_at.is_some() && self.act.name == ClipId::SpinFall && clip == ClipId::Purr360 {
                    self.switch_state(ClipId::Idle, 0.08, 0.0);
                }
                self.pending_shake = Some(clip);
                self.shake_armed = false;
                self.reset_still();
            }
            ClipId::Stretch => {
                self.paw = None;
                self.paw_queue.clear();
                self.dash_paw_queue = None;
                self.reset_still();
                self.grab(GrabOpts {
                    height: 0.0,
                    dy: 0.0,
                    until_ms: self.now_ms + 2400.0,
                });
            }
            ClipId::Roll => {
                self.paw = None;
                self.paw_queue.clear();
                self.dash_paw_queue = None;
                self.roll_dir = 1.0;
                self.roll_rate = 1800.0;
                self.roll_demo = self.now_ms + TUNE_ROLL_DEMO * 1000.0;
                self.roll_until = self.roll_demo;
                self.reset_still();
            }
            ClipId::Loading => {
                self.paw = None;
                self.paw_queue.clear();
                self.dash_paw_queue = None;
                self.loading_until = self.now_ms + 4000.0;
                self.reset_still();
            }
            ClipId::Walk | ClipId::Run => {
                let is_run = clip == ClipId::Run && !self.reduced_motion;
                let r = if is_run { 135.0 } else { 46.0 };
                let speed = if is_run { 340.0 } else { 105.0 };
                let dx = if self.bound_w.is_finite() {
                    self.to_world_x(self.bound_w * 0.5) - self.pos_x
                } else {
                    1.0
                };
                let dz = if self.bound_h.is_finite() {
                    self.to_world_z(self.bound_h * 0.5) - self.pos_z
                } else {
                    0.0
                };
                let s = if dx * self.yaw.cos() - dz * self.yaw.sin() >= 0.0 {
                    1.0
                } else {
                    -1.0
                };
                self.wake_up(true);
                if self.act.name == ClipId::SpinFall {
                    return;
                }
                self.demo_loop = Some(DemoLoop {
                    t: 0.0,
                    dur: TAU * r / speed,
                    r,
                    s,
                    yaw: self.yaw,
                    x: self.to_world_x(self.ptr_x),
                    z: self.to_world_z(self.ptr_y),
                    px: self.ptr_x,
                    py: self.ptr_y,
                });
                self.reset_still();
            }
            ClipId::Sit | ClipId::LieDown | ClipId::Sleep => {
                self.paw = None;
                self.paw_queue.clear();
                self.dash_paw_queue = None;
                self.reset_still();
                if wrap_angle(self.best_rest_yaw() - self.yaw).abs() > 0.05
                    || self.act.name == ClipId::SpinFall
                {
                    if self.act.name != ClipId::Idle {
                        self.switch_state(ClipId::Idle, 0.16, 0.0);
                        self.idle_phase = 0.0;
                    }
                    self.gait = GaitMode::Idle;
                    self.pending_rest = Some(clip);
                } else {
                    self.enter_rest(clip);
                }
            }
            ClipId::Idle => {
                self.paw = None;
                self.paw_queue.clear();
                self.dash_paw_queue = None;
                self.reset_still();
                self.switch_state(ClipId::Idle, 0.16, 0.0);
                self.idle_phase = 0.0;
                self.gait = GaitMode::Idle;
            }
            other => {
                self.paw = None;
                self.paw_queue.clear();
                self.dash_paw_queue = None;
                self.reset_still();
                self.switch_state(other, 0.32, 0.0);
                self.act.full = true;
            }
        }
    }

    fn reset_still(&mut self) {
        self.idle_time = 0.0;
        self.still_x = self.ptr_x;
        self.still_y = self.ptr_y;
        self.still_slop = 24.0;
    }

    fn enter_rest(&mut self, clip: ClipId) {
        self.pending_rest = None;
        self.idle_time = if clip == ClipId::Sleep {
            TUNE_SLEEP_AFTER
        } else {
            TUNE_SIT_AFTER
        };
        let dur = if clip == ClipId::LieDown { 0.16 } else { 0.32 };
        self.switch_state(clip, dur, 0.0);
    }

    fn pointer_velocity(&self) -> (f64, f64) {
        let hist = &self.ptr_hist;
        if hist.len() < 2 {
            return (0.0, 0.0);
        }
        let latest = hist[hist.len() - 1];
        let ref_t = self.now_ms.max(latest.t) - 50.0;
        let mut s = hist.len() - 1;
        while s > 0 && hist[s].t > ref_t {
            s -= 1;
        }
        let mut u = hist[s];
        if u.t < ref_t && s + 1 < hist.len() {
            let next = hist[s + 1];
            let frac_t = clamp((ref_t - u.t) / (next.t - u.t).max(1.0), 0.0, 1.0);
            if next.t - u.t > 120.0 {
                u = next;
            } else {
                u.x = lerp(u.x, next.x, frac_t);
                u.y = lerp(u.y, next.y, frac_t);
            }
        }
        ((latest.x - u.x) / 0.05, (latest.y - u.y) / 0.05)
    }

    fn best_rest_yaw(&self) -> f64 {
        let i = wrap_angle(self.yaw);
        let lo = -1.35;
        let hi = -0.5;
        let reach = self.eff_reach;
        let penalty = |d: f64| -> f64 {
            let u = self.to_screen_x(self.to_world_x(self.ptr_x) - reach * d.sin());
            let k = self.to_screen_y(self.to_world_z(self.ptr_y) - reach * d.cos());
            let x_pen = 0.06
                * 0.0_f64
                    .max(20.0 - u / self.scale)
                    .max(u / self.scale - (self.bound_w / self.scale - 20.0));
            let y_pen = if k > 60.0 * self.scale && k < self.bound_h {
                0.0
            } else {
                50.0
            };
            x_pen + y_pen
        };
        if i > lo && i < hi && penalty(i) == 0.0 {
            return i;
        }
        let mut best_u = i;
        let mut best_c = 1e9;
        for d in -20..=20 {
            let u = d as f64 * PI / 20.0;
            let cost = wrap_angle(u - i).abs()
                + 3.0 * wrap_angle(u - clamp(u, lo + 0.25, hi - 0.25)).abs()
                + penalty(u);
            if cost < best_c {
                best_c = cost;
                best_u = u;
            }
        }
        best_u
    }

    fn step_locomotion(&mut self, dt: f64, aim_x: f64, aim_z: f64, vel_wx: f64, vel_wz: f64) {
        let fq = sin_e().powf(0.62);
        let reach = self.eff_reach;
        let mut sx = aim_x - self.pos_x;
        let mut sz = aim_z - self.pos_z;
        let mut dist = sx.hypot(sz).max(1e-6);
        let vel_mag = vel_wx.hypot(vel_wz * fq);
        if !self.orbit_mode
            && self.back_accum > 7.0
            && vel_mag > 110.0
            && self.hold_blend == 0.0
            && self.turn_target.is_none()
        {
            self.orbit_mode = true;
        }
        if self.orbit_mode
            && (vel_mag < 70.0
                || self.hold_blend != 0.0
                || sx * vel_wx + sz * vel_wz > 0.3 * reach * vel_wx.hypot(vel_wz))
        {
            self.orbit_mode = false;
        }
        let lead = lerp(TUNE_LEAD_LO, TUNE_LEAD_HI, smoothstep(150.0, 420.0, vel_mag))
            * (1.0 - self.hold_blend);
        let mut lx = vel_wx * lead;
        let mut lz = vel_wz * lead;
        let l_len = lx.hypot(lz);
        let l_cap = 1.6 * reach;
        if l_len > l_cap {
            lx *= l_cap / l_len;
            lz *= l_cap / l_len;
        }
        let ux = sx + lx;
        let uz = sz + lz;
        if let Some(tt) = self.turn_target {
            self.target_yaw = wrap_angle(
                self.target_yaw + clamp(wrap_angle(tt.to - self.target_yaw), -tt.w * dt, tt.w * dt),
            );
        } else if self.orbit_mode {
            self.target_yaw = vel_wx.atan2(vel_wz);
        } else if self.hold_blend < 0.3
            && ux.hypot(uz) > lerp(0.45, 0.2, smoothstep(150.0, 420.0, vel_mag)) * reach
        {
            self.target_yaw = ux.atan2(uz);
        }

        let mut dyaw = wrap_angle(self.target_yaw - self.yaw);
        if dyaw.abs() > 2.6 && self.turn_dir == 0.0 {
            self.turn_dir = if self.yaw.sin() > 0.0 { -1.0 } else { 1.0 };
        }
        let sign_dyaw = if dyaw > 0.0 {
            1.0
        } else if dyaw < 0.0 {
            -1.0
        } else {
            0.0
        };
        if dyaw.abs() > 2.4 && self.turn_dir != 0.0 && sign_dyaw != self.turn_dir {
            dyaw += TAU * self.turn_dir;
        } else {
            self.turn_dir = if dyaw.abs() > 0.6 { sign_dyaw } else { 0.0 };
        }
        let acc = TUNE_TURN * TUNE_TURN * dyaw - 2.0 * TUNE_TURN * self.yaw_vel;
        self.yaw_vel = clamp(self.yaw_vel + acc * dt, -TUNE_TURN_MAX, TUNE_TURN_MAX);
        self.yaw = wrap_angle(self.yaw + self.yaw_vel * dt);

        let old_x = self.pos_x;
        let old_z = self.pos_z;
        if self.turn_target.is_some() {
            let rx = aim_x - reach * self.yaw.sin() - self.pos_x;
            let rz = aim_z - reach * self.yaw.cos() - self.pos_z;
            let step = (700.0 * dt / rx.hypot(rz).max(1.0)).min(1.0);
            self.pos_x += rx * step;
            self.pos_z += rz * step;
        } else if dist > reach {
            let over = dist - reach;
            let rem = if let Some(d) = self.dash.as_mut() {
                d.max = d.max.max(over / 0.35);
                d.v = (d.v + d.max / 0.07 * dt).min(d.max).min(over / 0.055 + 40.0);
                let g = (over - d.v * dt).max(0.0);
                if g < 5.0 {
                    self.dash = None;
                }
                g
            } else {
                (over * (-dt / TUNE_TOW).exp()).min(TUNE_TOW_MAX)
            };
            self.pos_x += sx / dist * (over - rem);
            self.pos_z += sz / dist * (over - rem);
        } else {
            self.dash = None;
        }

        if self.turn_target.is_none() && self.dash.is_none() {
            sx = aim_x - self.pos_x;
            sz = aim_z - self.pos_z;
            dist = sx.hypot(sz).max(1e-6);
            let sy = self.yaw.sin();
            let cy = self.yaw.cos();
            let ta = if dist < 0.45 * reach {
                1.0
            } else {
                smoothstep(-0.1, 0.7, (sx * sy + sz * cy) / dist)
            };
            let na = sx - reach * sy;
            let cq = sz - reach * cy;
            let k = na.hypot(cq);
            let sa = TUNE_BACK
                * (k / na.hypot(cq * fq).max(1.0))
                * ta
                * (1.0 - 0.92 * smoothstep(260.0, 700.0, vel_mag))
                * (if dist < reach + 0.5 { 1.0 } else { 0.4 })
                * (if self.orbit_mode { 0.15 } else { 1.0 });
            let da = smoothstep(4.0, 13.0, self.back_accum)
                * (1.0 - smoothstep(95.0, 125.0, vel_mag));
            let fwd_v = vel_wx * sy + vel_wz * cy;
            let ka = (1.0 - 0.85 * da * smoothstep(4.0, 25.0, -fwd_v))
                * (k * (1.0 - (-dt / TUNE_BACK_LAG).exp())).min(sa * dt);
            if k > 1e-6 {
                self.pos_x += na / k * ka;
                self.pos_z += cq / k * ka;
            }
            if fwd_v < -4.0 {
                self.back_accum = (self.back_accum - fwd_v * dt * sy.hypot(cy * fq)).min(60.0);
                let side_v = vel_wx * cy - vel_wz * sy;
                if (side_v.abs() > 0.3 * vel_mag && self.back_accum < 10.0)
                    || (side_v.abs() <= 0.3 * vel_mag && self.back_side == 0.0)
                {
                    self.back_side = if side_v.abs() > 0.3 * vel_mag {
                        if side_v > 0.0 { -1.0 } else { 1.0 }
                    } else if sy > 0.0 {
                        1.0
                    } else {
                        -1.0
                    };
                }
                let bq = (5.5 * da * (-fwd_v)).min(430.0) * dt;
                self.pos_x += cy * bq * self.back_side;
                self.pos_z -= sy * bq * self.back_side;
            } else {
                self.back_accum = (self.back_accum - 40.0 * dt - fwd_v.max(0.0) * dt).max(0.0);
                if self.back_accum == 0.0 {
                    self.back_side = 0.0;
                }
            }
        }
        self.vel_x = (self.pos_x - old_x) / dt;
        self.vel_z = (self.pos_z - old_z) / dt;
    }

    fn best_gait_phase(&self, clip: ClipId) -> f64 {
        let mut best_ph = 0.0;
        let mut best_err = 1e9;
        let cy = self.yaw.cos();
        let sy = self.yaw.sin();
        for m in 0..24 {
            let ph = m as f64 / 24.0;
            let pose = eval_clip_for(self.animal, clip, ph, self.yaw);
            let mut err = 0.0;
            for leg in ALL_LEGS {
                let Some(f) = self.feet[leg as usize] else {
                    return 0.0;
                };
                let vx = f.x - self.pos_x;
                let vz = f.z - self.pos_z;
                let lz = vx * sy + vz * cy;
                let lp = pose.leg(leg);
                err += (lz - lp.z).powi(2) + 2.0 * (f.y - lp.y).powi(2);
            }
            if err < best_err {
                best_err = err;
                best_ph = ph;
            }
        }
        best_ph
    }

    pub fn update(&mut self, dt_in: f64, now_ms_opt: Option<f64>) -> ControllerOutput {
        let mut dt = clamp(if dt_in.is_finite() { dt_in } else { 0.0 }, 0.0, 0.05);
        self.now_ms = match now_ms_opt {
            Some(ms) if ms.is_finite() => ms,
            _ => self.now_ms + dt * 1000.0,
        };
        if dt < 1e-4 {
            if let Some(out) = self.last_output.clone() {
                return out;
            }
            dt = 1e-4;
        }

        let base_reach = self.facts.reach;
        let rest_reach = base_reach * self.reach_scale;
        let goal_reach = if self.stay_at.is_some() {
            base_reach
        } else if self.grab.as_ref().is_some_and(|g| g.on) {
            base_reach
        } else if self.paw.is_some() || !self.paw_queue.is_empty() {
            lerp(base_reach, rest_reach, 0.35)
        } else {
            rest_reach
        };
        if (self.eff_reach - goal_reach).abs() < 1e-4 {
            self.eff_reach = goal_reach;
        } else {
            self.eff_reach += (goal_reach - self.eff_reach) * (1.0 - (-dt / 0.08).exp());
        }

        let (pvel_x, pvel_y) = if self.stay_at.is_some() {
            (0.0, 0.0)
        } else {
            self.pointer_velocity()
        };
        let pvel_mag = pvel_x.hypot(pvel_y);
        let moved = if self.stay_at.is_some() {
            0.0
        } else {
            (self.ptr_x - self.still_x).hypot(self.ptr_y - self.still_y)
        };
        self.idle_time += dt;
        let wake_thresh = self.still_slop.max(
            if matches!(self.act.name, ClipId::Sleep | ClipId::LieDown) {
                TUNE_WAKE_PX
            } else if is_resting(self.act.name) {
                3.5
            } else {
                2.5
            },
        );
        let did_move = self.stay_at.is_none() && moved > wake_thresh;

        if self.shake_reading.n > 0 && self.now_ms - self.last_shake_ms > TUNE_QUIET * 1000.0 {
            self.shake_reading = ShakeReading::default();
        }
        if self.now_ms - self.last_shake_ms > TUNE_QUIET * 1000.0
            && self.now_ms > self.hard_cd_ms
            && !is_spin_or_purr(self.act.name)
        {
            self.shake_armed = true;
            self.soft_blocked = false;
        }
        if let Some(g) = self.grab {
            self.idle_time = 0.0;
            if self.now_ms > g.until {
                self.drop_grab();
            }
        }
        if let Some(ca) = self.pending_shake.take() {
            if !(ca == ClipId::Purr360 && self.act.name == ClipId::SpinFall) {
                self.paw = None;
                self.paw_queue.clear();
                self.dash_paw_queue = None;
                self.turn_target = None;
                self.demo_loop = None;
                self.dash = None;
                self.switch_state(ca, 0.1, 0.0);
                self.act.hx = Some(if self.hold_blend > 0.0 {
                    self.hold_x
                } else {
                    self.tgt_x
                });
                self.act.hz = Some(if self.hold_blend > 0.0 {
                    self.hold_z
                } else {
                    self.tgt_z
                });
                let slen = if self.shake_reading.len > 0.0 {
                    self.shake_reading.len
                } else {
                    40.0
                };
                self.act.len = self.to_world_x(slen);
                if ca == ClipId::Purr360 {
                    self.shake_armed = true;
                    self.act.far = 0.0;
                }
                self.soft_blocked = true;
            }
        }

        let target_roll_rate = if self.now_ms < self.roll_demo {
            1800.0
        } else {
            self.roll_d.abs() / dt
        };
        self.roll_rate += (target_roll_rate - self.roll_rate) * (1.0 - (-dt / 0.14).exp());
        self.roll_d = 0.0;
        let scrolling = self.now_ms < self.roll_until;
        if scrolling
            && self.act.name != ClipId::Roll
            && self.act.name != ClipId::SpinFall
            && self.paw.is_none()
            && self.dash_paw_queue.is_none()
            && self.grab.is_none()
        {
            self.demo_loop = None;
            self.turn_target = None;
            self.pending_rest = None;
            self.switch_state(ClipId::Roll, 0.15, 0.0);
            self.act.v = 0.0;
            self.act.sum = 0.0;
            let ca = 65.0 * PI / 180.0 * if self.yaw.sin() > 0.0 { 1.0 } else { -1.0 };
            if self.dash.is_none() && self.speed_smooth < TUNE_WALK_ON {
                self.turn_target = Some(TurnTarget {
                    to: ca,
                    w: 260.0 / self.eff_reach,
                });
            }
        }

        // Advance active clip timer
        let cur_name = self.act.name;
        let dur = if self.reduced_motion && is_spin_or_purr(cur_name) {
            1.5
        } else {
            cur_name.duration()
        };
        match cur_name {
            ClipId::SpinFall => {
                self.act.t += dt / dur;
                self.idle_time = 0.0;
                self.still_x = self.ptr_x;
                self.still_y = self.ptr_y;
                if self.act.t >= 1.0 {
                    self.switch_state(ClipId::Idle, 0.12, 0.0);
                    self.gait = GaitMode::Idle;
                    self.idle_phase = 0.0;
                    self.hard_cd_ms = self.now_ms + TUNE_COOLDOWN * 1000.0;
                    self.shake_armed = false;
                    if self.stay_at.is_none()
                        && (self.to_world_x(self.ptr_x) - self.pos_x)
                            .hypot(self.to_world_z(self.ptr_y) - self.pos_z)
                            > self.eff_reach + 30.0
                    {
                        self.start_dash();
                    }
                }
            }
            ClipId::Purr360 => {
                self.act.t += dt / dur;
                self.idle_time = 0.0;
                self.still_x = self.ptr_x;
                self.still_y = self.ptr_y;
                let hx = self.act.hx.unwrap_or(self.tgt_x);
                let hz = self.act.hz.unwrap_or(self.tgt_z);
                if (self.to_world_x(self.ptr_x) - hx).hypot(self.to_world_z(self.ptr_y) - hz)
                    > (80.0_f64).max(self.act.len * 1.2)
                {
                    self.act.far += dt;
                } else {
                    self.act.far = 0.0;
                }
                let broke = self.stay_at.is_none() && self.act.far > 0.14;
                if self.act.t >= 1.0 || broke {
                    self.switch_state(ClipId::Idle, if broke { 0.14 } else { 0.1 }, 0.0);
                    self.gait = GaitMode::Idle;
                    self.idle_phase = 0.0;
                    self.soft_cd_ms = self.now_ms + TUNE_COOLDOWN * 1000.0;
                }
            }
            ClipId::Wake => {
                let fast = !self.act.full;
                self.act.t += dt / if fast { TUNE_FAST_WAKE / self.facts.rise_at } else { dur };
                if self.act.full
                    && (moved > TUNE_RUN_WAKE_PX.max(self.still_slop)
                        || (pvel_mag > 260.0 && moved > self.still_slop + 8.0))
                {
                    self.wake_up(true);
                }
                let fast_now = !self.act.full;
                if (fast_now && self.act.t >= self.facts.rise_at) || (!fast_now && self.act.t >= 1.0)
                {
                    self.switch_state(ClipId::Idle, if fast_now { 0.18 } else { 0.05 }, 0.0);
                    self.gait = GaitMode::Idle;
                    self.idle_phase = 0.0;
                    self.idle_time = 0.0;
                    self.still_x = self.ptr_x;
                    self.still_y = self.ptr_y;
                    self.still_slop = 0.0;
                }
            }
            ClipId::Sit | ClipId::LieDown | ClipId::Sleep => {
                self.act.t += dt / dur;
                if did_move || (self.loading_flag && self.paw.is_none()) {
                    self.wake_up(moved > TUNE_RUN_WAKE_PX || pvel_mag > 260.0 || self.loading_flag);
                } else if self.act.name == ClipId::LieDown && self.act.t >= 1.0 {
                    self.switch_state(ClipId::Sleep, 0.05, 0.0);
                } else if self.act.name == ClipId::Sit && self.idle_time > TUNE_SLEEP_AFTER {
                    let sit_at = self.facts.sit_at;
                    self.switch_state(ClipId::LieDown, 0.12, sit_at);
                }
            }
            ClipId::Loading => {
                self.act.t += dt / dur;
            }
            ClipId::Roll => {
                self.idle_time = 0.0;
                let target_v = if scrolling {
                    self.roll_dir
                        * lerp(
                            TUNE_ROLL_RATE_LO,
                            TUNE_ROLL_RATE_HI,
                            smoothstep(TUNE_ROLL_PX_LO, TUNE_ROLL_PX_HI, self.roll_rate),
                        )
                } else {
                    let s = if self.act.v > 0.0 {
                        1.0
                    } else if self.act.v < 0.0 {
                        -1.0
                    } else {
                        1.0
                    };
                    s * self.act.v.abs().max(TUNE_ROLL_FINISH)
                };
                self.act.v += (target_v - self.act.v) * (1.0 - (-dt / 0.07).exp());
                let prev_u = self.act.t - TUNE_ROLL_UP;
                self.act.t += self.act.v * dt;
                self.act.sum += self.act.v.abs() * dt;
                let next_u = self.act.t - TUNE_ROLL_UP;
                let crossed = prev_u.floor() != next_u.floor() || self.reduced_motion;
                if !scrolling && crossed && (self.act.sum > 0.6 || self.reduced_motion) {
                    if !self.reduced_motion {
                        self.act.t = TUNE_ROLL_UP;
                    }
                    self.switch_state(ClipId::Idle, 0.26, 0.0);
                    self.gait = GaitMode::Idle;
                    self.idle_phase = 0.0;
                    self.still_x = self.ptr_x;
                    self.still_y = self.ptr_y;
                    self.still_slop = 0.0;
                }
            }
            _ => {}
        }

        if did_move && self.act.name != ClipId::Wake {
            self.idle_time = 0.0;
            self.still_x = self.ptr_x;
            self.still_y = self.ptr_y;
            self.still_slop = 0.0;
            if self.turn_target.is_some() && moved > 0.0 {
                self.turn_target = None;
            }
        }
        if self.paw.is_some() || self.dash.is_some() || self.demo_loop.is_some() {
            self.idle_time = self.idle_time.min(0.05);
        }

        let want_loading = self.loading_flag || self.now_ms < self.loading_until;
        let hold_active = self.grab.is_none()
            && self.shake_reading.n >= 2
            && !is_spin_or_purr(self.act.name)
            && self.demo_loop.is_none();
        if let Some(g) = self.grab.as_mut() {
            let target_off = if g.on { g.dy } else { 0.0 };
            g.off += (target_off - g.off) * (1.0 - (-dt / 0.06).exp());
        }
        let grab_off = self.grab.map(|g| g.off).unwrap_or(0.0);
        let n_wx = self.to_world_x(self.ptr_x);
        let o_wz = self.to_world_z(self.ptr_y + grab_off);
        let mut vel_wx = pvel_x / self.scale;
        let mut vel_wz = pvel_y / (self.scale * sin_e());
        let mut aim_x = n_wx;
        let mut aim_z = o_wz;

        if hold_active {
            let ca = self.to_world_x(self.shake_reading.x);
            let sq = self.to_world_z(self.shake_reading.y);
            if self.hold_blend < 0.02 {
                self.hold_x = ca;
                self.hold_z = sq;
            }
            let k = 1.0 - (-dt / 0.1).exp();
            self.hold_x += (ca - self.hold_x) * k;
            self.hold_z += (sq - self.hold_z) * k;
            if (n_wx - self.hold_x).hypot(o_wz - self.hold_z)
                > self.to_world_x(self.shake_reading.len) * 1.25 + 40.0
            {
                self.shake_reading = ShakeReading::default();
            }
        }
        self.hold_blend += ((if hold_active { 1.0 } else { 0.0 }) - self.hold_blend)
            * (1.0 - (-dt / 0.05).exp());
        if self.hold_blend < 0.003 {
            self.hold_blend = 0.0;
        }
        if self.hold_blend != 0.0 {
            aim_x = lerp(aim_x, self.hold_x, self.hold_blend);
            aim_z = lerp(aim_z, self.hold_z, self.hold_blend);
            vel_wx *= 1.0 - self.hold_blend;
            vel_wz *= 1.0 - self.hold_blend;
        }
        if self.act.name == ClipId::Purr360 {
            aim_x = self.act.hx.unwrap_or(aim_x);
            aim_z = self.act.hz.unwrap_or(aim_z);
            vel_wx = 0.0;
            vel_wz = 0.0;
        }
        if let Some(dl) = self.demo_loop.as_mut() {
            dl.t += dt;
            let frac_t = (dl.t / dl.dur).min(1.0);
            let ang = (frac_t - (TAU * frac_t).sin() / TAU * 0.35) * TAU;
            let cx = dl.x + dl.s * dl.r * dl.yaw.cos();
            let cz = dl.z - dl.s * dl.r * dl.yaw.sin();
            let a0 = dl.yaw - dl.s * PI * 0.5;
            let cur_a = a0 + dl.s * ang;
            let nx = cx + dl.r * cur_a.sin();
            let nz = cz + dl.r * cur_a.cos();
            vel_wx = (nx - self.tgt_x) / dt;
            vel_wz = (nz - self.tgt_z) / dt;
            aim_x = nx;
            aim_z = nz;
            if frac_t >= 1.0 {
                self.demo_loop = None;
            }
        }

        if let Some((sx, sy)) = self.stay_at {
            // Showcase centered mode: stay anchored at `(sx, sy)` while allowing
            // subtle head/eye gaze toward `(ptr_x, ptr_y)`.
            let cx_w = self.to_world_x(sx);
            let cz_w = self.to_world_z(sy);
            aim_x = cx_w + self.eff_reach * DEFAULT_HEADING.sin();
            aim_z = cz_w + self.eff_reach * DEFAULT_HEADING.cos();
            vel_wx = 0.0;
            vel_wz = 0.0;
        }

        if self.pending_rest.is_some() && (did_move || self.act.name != ClipId::Idle) {
            self.pending_rest = None;
        }
        if let Some(pr) = self.pending_rest {
            if self.turn_target.is_none()
                && (aim_x - self.pos_x - self.eff_reach * self.yaw.sin())
                    .hypot(aim_z - self.pos_z - self.eff_reach * self.yaw.cos())
                    < 6.0
            {
                let ca = self.best_rest_yaw();
                if wrap_angle(ca - self.yaw).abs() > 0.05 {
                    self.turn_target = Some(TurnTarget {
                        to: ca,
                        w: 150.0 / self.eff_reach,
                    });
                } else {
                    self.enter_rest(pr);
                }
            }
        }

        let calm_idle = self.act.name == ClipId::Idle
            && self.grab.is_none()
            && self.paw.is_none()
            && self.dash.is_none()
            && self.hold_blend == 0.0
            && self.gait == GaitMode::Idle
            && self.pending_rest.is_none();
        if calm_idle
            && self.stay_at.is_none()
            && self.turn_target.is_none()
            && !is_spin_or_purr(self.act.name)
            && self.idle_time > if want_loading { 0.2 } else { TUNE_FACE_AFTER }
        {
            let ca = self.best_rest_yaw();
            if wrap_angle(ca - self.yaw).abs() > 0.25 {
                self.turn_target = Some(TurnTarget {
                    to: ca,
                    w: 95.0 / self.eff_reach,
                });
            }
        }
        if calm_idle
            && self.stay_at.is_none()
            && self.turn_target.is_none()
            && self.meow.is_some_and(|m| m.t < 0.5)
            && self.yaw.cos() < 0.45
        {
            let ca = self.best_rest_yaw();
            self.turn_target = Some(TurnTarget {
                to: ca,
                w: 330.0 / self.eff_reach,
            });
        }
        if let Some(tt) = self.turn_target {
            if wrap_angle(tt.to - self.yaw).abs() < 0.03 || self.paw.is_some() {
                self.turn_target = None;
            }
        }
        if self.act.name == ClipId::SpinFall && self.act.t > 0.05 && self.act.t < 0.4 {
            let k = (dt / (0.4 - self.act.t) / ClipId::SpinFall.duration()).min(1.0);
            self.yaw = wrap_angle(self.yaw + wrap_angle(DEFAULT_HEADING - self.yaw) * k);
            self.target_yaw = self.yaw;
        }
        if self.act.name != ClipId::SpinFall
            && !is_resting(self.act.name)
            && !(self.act.name == ClipId::Wake && self.act.full)
        {
            let sub = ((dt / 0.006).ceil() as usize).max(1);
            let sub_dt = dt / sub as f64;
            let start_tx = self.tgt_x;
            let start_tz = self.tgt_z;
            let mut sum_vx = 0.0;
            let mut sum_vz = 0.0;
            for step_i in 1..=sub {
                let frac_s = step_i as f64 / sub as f64;
                let ix = lerp(start_tx, aim_x, frac_s);
                let iz = lerp(start_tz, aim_z, frac_s);
                self.step_locomotion(sub_dt, ix, iz, vel_wx, vel_wz);
                sum_vx += self.vel_x / sub as f64;
                sum_vz += self.vel_z / sub as f64;
            }
            self.vel_x = sum_vx;
            self.vel_z = sum_vz;
        } else {
            self.vel_x = 0.0;
            self.vel_z = 0.0;
            self.yaw_vel *= (-dt / 0.05).exp();
        }
        self.tgt_x = aim_x;
        self.tgt_z = aim_z;

        let cy = self.yaw.cos();
        let sy = self.yaw.sin();
        let dir_scale = sy.hypot(cy * 0.72);
        let fwd_speed = self.vel_x * sy + self.vel_z * cy;
        let speed_mag = self.vel_x.hypot(self.vel_z);
        let side_speed = self.vel_x * cy - self.vel_z * sy;
        self.speed_smooth +=
            (fwd_speed.hypot(0.45 * side_speed) - self.speed_smooth) * (1.0 - (-dt / 0.045).exp());

        if self.dash_paw_queue.is_some() {
            let rem = (n_wx - self.pos_x).hypot(o_wz - self.pos_z) - self.eff_reach;
            let eta = self.dash.map(|d| rem / d.v.max(1.0)).unwrap_or(0.0);
            if self.dash.is_none() || eta < 0.07 {
                if let Some(q) = self.dash_paw_queue.take() {
                    for s in q {
                        self.queue_paw(s);
                    }
                }
            }
        }

        let eff_speed = self.speed_smooth * dir_scale;
        if self.act.name == ClipId::Idle {
            let prev_gait = self.gait;
            if self.grab.is_some() && self.gait == GaitMode::Run {
                self.gait = GaitMode::Walk;
            }
            self.walk_stop_t = if eff_speed < TUNE_WALK_OFF {
                self.walk_stop_t + dt
            } else {
                0.0
            };
            if self.reduced_motion {
                if eff_speed > TUNE_WALK_ON {
                    self.gait = GaitMode::Walk;
                } else if self.walk_stop_t > 0.05 {
                    self.gait = GaitMode::Idle;
                }
            } else {
                match self.gait {
                    GaitMode::Run => {
                        if eff_speed < TUNE_RUN_OFF {
                            self.gait = if eff_speed < TUNE_WALK_ON {
                                GaitMode::Idle
                            } else {
                                GaitMode::Walk
                            };
                        }
                    }
                    GaitMode::Walk => {
                        if eff_speed > TUNE_RUN_ON && self.grab.is_none() {
                            self.run_hold_t += dt;
                            if self.run_hold_t > 0.07 * (1.0 - smoothstep(190.0, 290.0, eff_speed))
                            {
                                self.gait = GaitMode::Run;
                            }
                        } else if self.walk_stop_t > 0.05 {
                            self.gait = GaitMode::Idle;
                        }
                    }
                    GaitMode::Idle => {
                        if eff_speed > TUNE_RUN_ON && self.grab.is_none() {
                            self.run_hold_t += dt;
                            if self.run_hold_t > 0.07 * (1.0 - smoothstep(190.0, 290.0, eff_speed))
                            {
                                self.gait = GaitMode::Run;
                            }
                        } else if eff_speed > TUNE_WALK_ON && self.turn_target.is_none() {
                            self.gait = GaitMode::Walk;
                        }
                    }
                }
            }
            if eff_speed <= TUNE_RUN_ON {
                self.run_hold_t = 0.0;
            }
            if self.gait != prev_gait {
                if self.gait == GaitMode::Idle {
                    self.idle_phase = 0.0;
                    self.start_blend(0.17);
                } else {
                    let clip = if self.gait == GaitMode::Run {
                        ClipId::Run
                    } else {
                        ClipId::Walk
                    };
                    self.gait_phase = self.best_gait_phase(clip);
                    self.start_blend(if prev_gait == GaitMode::Idle { 0.13 } else { 0.11 });
                }
            }
            if self.gait == GaitMode::Idle {
                self.idle_phase += dt / ClipId::Idle.duration();
            }
        }

        let mut stride_stretch = 1.0;
        self.overspeed = 0.0;
        let mut air_y = 0.0;
        if self.act.name == ClipId::Idle && self.gait != GaitMode::Idle {
            let (gf, rate, ease) = if self.gait == GaitMode::Walk {
                (&self.facts.walk, TUNE_WALK_RATE, TUNE_EASE_WALK)
            } else {
                (&self.facts.run, TUNE_RUN_RATE, TUNE_EASE_RUN)
            };
            let max_stretch = lerp(TUNE_STRETCH_LO, TUNE_STRETCH_HI, cy.powi(4));
            stride_stretch = clamp(self.speed_smooth / (gf.stride * ease), 1.0, max_stretch);
            let mut cyc = if fwd_speed.abs() > 0.4 * speed_mag {
                fwd_speed
            } else {
                0.0
            } / (gf.stride * stride_stretch);
            let cap = rate * 1.02;
            self.overspeed = if self.gait == GaitMode::Run || self.reduced_motion {
                smoothstep(1.0, 1.25, cyc.abs() / cap)
            } else {
                0.0
            };
            if self.gait == GaitMode::Run && self.overspeed > 0.0 {
                let sv = clamp(cyc.abs() / cap, 1.0, 4.0);
                let cv = gf.air_at(self.gait_phase);
                let sign_c = if cyc >= 0.0 { 1.0 } else { -1.0 };
                cyc = sign_c
                    * if cv >= 0.0 {
                        lerp(cap, 2.7, smoothstep(1.0, 2.0, sv))
                    } else {
                        cap * lerp(1.0, 1.45, smoothstep(1.0, 2.0, sv))
                    };
                air_y = if cv >= 0.0 {
                    (PI * cv).sin() * 9.0 * smoothstep(1.0, 2.4, sv)
                } else {
                    0.0
                };
            } else {
                cyc = clamp(cyc, -cap, cap);
            }
            if self.gait == GaitMode::Run && cyc.abs() < 1.6 {
                cyc = if cyc < -0.3 { cyc } else { 1.6 };
            }
            self.gait_phase = frac(self.gait_phase + cyc * dt);
        }
        self.air_hop += (air_y - self.air_hop) * (1.0 - (-dt / 0.03).exp());

        if self.act.name == ClipId::Idle
            && self.paw.is_none()
            && self.dash_paw_queue.is_none()
            && self.dash.is_none()
            && self.demo_loop.is_none()
            && self.turn_target.is_none()
            && self.hold_blend == 0.0
            && self.gait == GaitMode::Idle
            && self.pending_rest.is_none()
            && (calm_idle || self.reduced_motion)
        {
            if want_loading {
                if self.idle_time > 0.22 {
                    self.switch_state(ClipId::Loading, 0.3, 0.0);
                }
            } else if self.stay_at.is_none() && self.idle_time > TUNE_SIT_AFTER {
                self.switch_state(ClipId::Sit, 0.34, 0.0);
            }
        }
        if self.act.name == ClipId::Loading {
            if did_move {
                self.switch_state(ClipId::Idle, 0.16, 0.0);
                self.gait = GaitMode::Idle;
                self.idle_phase = 0.0;
            } else if !want_loading {
                let pt = frac(self.act.t);
                self.switch_state(ClipId::Sit, 0.2, pt);
                self.idle_time = self.idle_time.max(TUNE_SIT_AFTER);
            }
        }

        // Sample pose
        let ka = self.act.name;
        let animal = self.animal;
        let mut pose = if ka == ClipId::Idle {
            match self.gait {
                GaitMode::Idle => eval_clip_for(
                    animal,
                    ClipId::Idle,
                    if self.reduced_motion {
                        0.0
                    } else {
                        frac(self.idle_phase)
                    },
                    self.yaw,
                ),
                GaitMode::Walk | GaitMode::Run => {
                    if self.reduced_motion && self.overspeed > 0.0 {
                        eval_clip_for(animal, ClipId::Idle, 0.0, self.yaw)
                    } else {
                        let clip = if self.gait == GaitMode::Run {
                            ClipId::Run
                        } else {
                            ClipId::Walk
                        };
                        let mut p = eval_clip_for(animal, clip, self.gait_phase, self.yaw);
                        if stride_stretch > 1.0 {
                            let gf = if self.gait == GaitMode::Run {
                                &self.facts.run
                            } else {
                                &self.facts.walk
                            };
                            for leg in ALL_LEGS {
                                let mid = gf.mid[leg as usize];
                                let lp = p.leg_mut(leg);
                                lp.z = mid + (lp.z - mid) * stride_stretch;
                            }
                        }
                        p
                    }
                }
            }
        } else if self.reduced_motion && ka == ClipId::Roll {
            eval_clip_for(animal, ClipId::Roll, 0.86, self.yaw)
        } else if self.reduced_motion && is_spin_or_purr(ka) {
            let mut p = eval_clip_for(
                animal,
                ka,
                if ka == ClipId::SpinFall { 0.74 } else { 0.5 },
                self.yaw,
            );
            if ka == ClipId::Purr360 {
                p.root.yaw = 0.0;
            }
            p
        } else {
            let pt = if ka.is_loop() {
                frac(self.act.t)
            } else {
                self.act.t.min(1.0)
            };
            eval_clip_for(animal, ka, pt, self.yaw)
        };

        // Overlay paw swat
        if self.paw.is_some() {
            self.apply_paw(&mut pose, dt);
        }

        // Overlay grab/stretch
        if let Some(mut g) = self.grab {
            let near = self.stay_at.is_some()
                || (self.dash.is_none()
                    && (n_wx - self.pos_x).hypot(o_wz - self.pos_z) < self.eff_reach + 34.0);
            g.t += dt;
            let target_g = if g.on && near && ka == ClipId::Idle {
                1.0
            } else {
                0.0
            };
            g.g += (target_g - g.g) * (1.0 - (-dt / 0.075).exp());
            if ka == ClipId::SpinFall || (!g.on && g.g < 0.01) {
                self.grab = None;
            } else {
                let sq = stretch_at_for(
                    animal,
                    if self.reduced_motion {
                        0.0
                    } else {
                        frac(g.t / ClipId::Stretch.duration())
                    },
                    g.h,
                );
                let vq = g.g;
                let mix_part = |a: &mut f64, b: f64, w: f64| *a = lerp(*a, b, w);
                mix_part(&mut pose.pelvis.x, sq.pelvis.x, vq * 0.85);
                mix_part(&mut pose.pelvis.y, sq.pelvis.y, vq * 0.85);
                mix_part(&mut pose.pelvis.z, sq.pelvis.z, vq * 0.85);
                mix_part(&mut pose.pelvis.roll, sq.pelvis.roll, vq * 0.85);
                mix_part(&mut pose.chest.x, sq.chest.x, vq * 0.9);
                mix_part(&mut pose.chest.y, sq.chest.y, vq * 0.9);
                mix_part(&mut pose.chest.z, sq.chest.z, vq * 0.9);
                mix_part(&mut pose.chest.roll, sq.chest.roll, vq * 0.9);
                mix_part(&mut pose.head.x, sq.head.x, vq * 0.9);
                mix_part(&mut pose.head.y, sq.head.y, vq * 0.9);
                mix_part(&mut pose.head.z, sq.head.z, vq * 0.9);
                mix_part(&mut pose.head.yaw, sq.head.yaw, vq * 0.9);
                mix_part(&mut pose.head.pitch, sq.head.pitch, vq * 0.9);
                mix_part(&mut pose.head.roll, sq.head.roll, vq * 0.9);
                mix_part(&mut pose.ear_l.pitch, sq.ear_l.pitch, vq);
                mix_part(&mut pose.ear_l.splay, sq.ear_l.splay, vq);
                mix_part(&mut pose.ear_r.pitch, sq.ear_r.pitch, vq);
                mix_part(&mut pose.ear_r.splay, sq.ear_r.splay, vq);
                mix_part(&mut pose.tail.lift, sq.tail.lift, vq * 0.9);
                mix_part(&mut pose.tail.side, sq.tail.side, vq * 0.9);
                mix_part(&mut pose.tail.curl_up, sq.tail.curl_up, vq * 0.9);
                mix_part(&mut pose.tail.curl_side, sq.tail.curl_side, vq * 0.9);
                mix_part(&mut pose.tail.wave, sq.tail.wave, vq * 0.9);
                mix_part(&mut pose.tail.phase, sq.tail.phase, vq * 0.9);
                mix_part(&mut pose.tail.ground, sq.tail.ground, vq * 0.9);
                pose.leg_bl.z -= 5.0 * vq;
                pose.leg_br.z -= 5.0 * vq;
                for id in [LegId::FL, LegId::FR] {
                    let dst = pose.leg_mut(id);
                    let src = sq.leg(id);
                    dst.x = lerp(dst.x, src.x, vq);
                    dst.y = lerp(dst.y, src.y, vq);
                    dst.z = lerp(dst.z, src.z, vq);
                    dst.curl = lerp(dst.curl, src.curl, vq);
                }
                self.grab = Some(g);
            }
        }

        // Overlay meow
        if let Some(mut m) = self.meow {
            m.t += dt / ClipId::Meow.duration();
            m.clock += dt;
            m.loud += (m.to - m.loud) * (1.0 - (-dt / 0.05).exp());
            self.idle_time = self.idle_time.min(0.1);
            if m.t >= 1.0 || ka == ClipId::SpinFall {
                self.meow = None;
            } else {
                apply_scream_for(
                    animal,
                    &mut pose,
                    meow_at(m.t),
                    m.loud,
                    if self.reduced_motion { 0.0 } else { m.clock },
                );
                self.meow = Some(m);
            }
        }

        // Active paw/grab target legs
        let reach_legs: &[LegId] = if let Some(p) = self.paw {
            p.side.legs()
        } else if self.grab.is_some_and(|g| g.g > 0.02) {
            PawSide::Both.legs()
        } else {
            &[]
        };

        // Quintic transition blend
        pose.pack_blend(&mut self.cur_pose);
        if let Some(bl) = self.blend.as_mut() {
            if bl.fresh {
                bl.fresh = false;
                for i in 0..BLEND_CHANNELS {
                    let mut off = self.prev_pose[i] - self.cur_pose[i];
                    let mut vel = self.prev_pose[i] - self.prev2_pose[i];
                    if CHANNEL_META[i].0 {
                        off = wrap_angle(off);
                        vel = wrap_angle(vel);
                    }
                    vel /= self.last_dt;
                    let lim = 3.0 * off.abs() / bl.dur;
                    let sign_v = if vel > 0.0 {
                        1.0
                    } else if vel < 0.0 {
                        -1.0
                    } else {
                        0.0
                    };
                    self.blend_off[i] = off;
                    self.blend_vel[i] = if vel * off > 0.0 {
                        sign_v * vel.abs().min(lim * 0.5)
                    } else {
                        sign_v * vel.abs().min(lim)
                    };
                }
            }
            bl.t += dt;
            let ca = quintic_basis(bl.dur, bl.t);
            let sq = quintic_basis(bl.dur * 1.6, bl.t);
            for i in 0..BLEND_CHANNELS {
                let b = if CHANNEL_META[i].1 { sq } else { ca };
                self.cur_pose[i] += self.blend_off[i] * b.0 + self.blend_vel[i] * b.1;
            }
            pose.unpack_blend(&self.cur_pose);
            pose.fx.zzz = clamp(pose.fx.zzz, 0.0, 1.0);
            pose.fx.hearts = clamp(pose.fx.hearts, 0.0, 1.0);
            pose.fx.stars = clamp(pose.fx.stars, 0.0, 1.0);
            pose.fx.impact_l = clamp(pose.fx.impact_l, 0.0, 1.0);
            pose.fx.impact_r = clamp(pose.fx.impact_r, 0.0, 1.0);
            pose.fx.purr = clamp(pose.fx.purr, 0.0, 1.0);
            pose.fx.meow = clamp(pose.fx.meow, 0.0, 1.0);
            pose.fx.loud = clamp(pose.fx.loud, 0.0, 1.0);
            pose.eyes.open = clamp(pose.eyes.open, 0.0, 1.0);
            pose.eyes.happy = clamp(pose.eyes.happy, 0.0, 1.0);
            pose.eyes.dizzy = clamp(pose.eyes.dizzy, 0.0, 1.0);
            let roll_zero = pose.root.roll == 0.0;
            for leg in ALL_LEGS {
                let lp = pose.leg_mut(leg);
                lp.curl = clamp(lp.curl, 0.0, 1.0);
                if roll_zero {
                    lp.y = lp.y.max(0.0);
                }
            }
            if bl.t >= bl.dur * 1.6 {
                self.blend = None;
            }
        }
        self.prev2_pose = self.prev_pose;
        self.prev_pose = self.cur_pose;
        self.last_dt = dt;

        self.fx_phase = if matches!(ka, ClipId::Sleep | ClipId::SpinFall | ClipId::Purr360) {
            pose.fx.phase
        } else {
            frac(self.fx_phase + dt * 0.35)
        };
        pose.fx.phase = self.fx_phase;
        if ka == ClipId::SpinFall {
            self.eye_phase = pose.eyes.phase;
        } else {
            pose.eyes.phase = self.eye_phase;
        }

        self.spin_alpha +=
            ((if want_loading { 1.0 } else { 0.0 }) - self.spin_alpha) * (1.0 - (-dt / 0.06).exp());
        if self.spin_alpha < 0.004 {
            self.spin_alpha = 0.0;
            self.spin_accum = 0.0;
        } else {
            self.spin_accum += dt * self.facts.spin;
        }
        pose.spinner.alpha = (self.spin_alpha * 1.02).min(1.0);
        pose.spinner.phase = frac(self.facts.spin0 + self.spin_accum);

        self.apply_secondary(&mut pose, dt, vel_wx, vel_wz, n_wx, o_wz);
        self.wake_hop = (self.wake_hop - dt / 0.3).max(0.0);
        let turn_hop = if self.reduced_motion {
            0.0
        } else {
            4.5 * smoothstep(9.0, 15.0, self.yaw_vel.abs()) * if ka == ClipId::Idle { 1.0 } else { 0.0 }
        };
        let hop_y = if self.reduced_motion {
            0.0
        } else {
            self.air_hop + 11.0 * (PI * self.wake_hop).sin() + turn_hop
        };
        if hop_y > 0.0 {
            pose.root.y += hop_y;
            pose.shadow.scale *= 1.0 - 0.012 * hop_y;
            pose.shadow.alpha *= 1.0 - 0.015 * hop_y;
        }

        self.apply_feet(&mut pose, dt, ka, reach_legs, hop_y);
        pose.root.yaw += self.yaw;

        let state_str = if ka == ClipId::SpinFall {
            ka.as_str()
        } else if let Some(p) = self.paw {
            p.side.clip().as_str()
        } else if self.grab.is_some_and(|g| g.on) {
            "stretch"
        } else if self.meow.is_some() {
            "meow"
        } else if matches!(ka, ClipId::Purr360 | ClipId::Roll) {
            ka.as_str()
        } else if want_loading {
            "loading"
        } else if ka == ClipId::Idle {
            if self.turn_target.is_some() {
                "walk"
            } else {
                match self.gait {
                    GaitMode::Idle => "idle",
                    GaitMode::Walk => "walk",
                    GaitMode::Run => "run",
                }
            }
        } else {
            ka.as_str()
        };

        let grip = self.grab.and_then(|g| {
            if g.g > 0.02 {
                Some(GripOutput {
                    x: self.to_screen_x(g.x),
                    y: self.to_screen_y(g.z),
                    g: g.g,
                    on: g.on,
                })
            } else {
                None
            }
        });
        let away = (self.to_screen_x(self.pos_x + self.eff_reach * self.yaw.sin()) - self.ptr_x)
            .hypot(self.to_screen_y(self.pos_z + self.eff_reach * self.yaw.cos()) - self.ptr_y);

        if let Some(p) = self.paw.as_mut() {
            p.now = false;
        }

        let out = ControllerOutput {
            pose,
            x: self.to_screen_x(self.pos_x),
            y: self.to_screen_y(self.pos_z),
            scale: self.scale,
            state: state_str,
            hotspot_x: self.ptr_x,
            hotspot_y: self.ptr_y,
            grip,
            away,
        };
        self.last_output = Some(out.clone());
        out
    }

    fn apply_paw(&mut self, pose: &mut CatPose, dt: f64) {
        let Some(mut p) = self.paw else { return };
        let clip = p.side.clip();
        let spd = if !self.paw_queue.is_empty() { 1.7 } else { 1.0 };
        p.t += dt / clip.duration() * if p.t < self.facts.hit { spd } else { spd * 1.25 };
        if p.t >= self.facts.hit && !p.hit {
            p.hit = true;
            p.now = true;
            p.hx = Some(self.tgt_x);
            p.hz = Some(self.tgt_z);
        }
        if !self.paw_queue.is_empty() && p.hit && !p.now && p.t > self.facts.hit + 0.08 {
            let next_side = self.paw_queue.remove(0);
            p = PawState {
                side: next_side,
                t: 0.1,
                hit: false,
                now: false,
                chained: true,
                hx: None,
                hz: None,
                mv: p.mv,
            };
            self.start_blend(0.07);
        }
        if p.t >= 1.0 {
            self.paw = None;
            self.idle_time = 0.0;
            return;
        }
        let clip_now = p.side.clip();
        let m = eval_clip_for(self.animal, clip_now, p.t, self.yaw);
        let d = eval_clip_for(self.animal, clip_now, 0.0, self.yaw);
        let active_legs = p.side.legs();
        let moving = if self.gait == GaitMode::Idle { 0.0 } else { 1.0 };
        let mv = match p.mv {
            None => moving,
            Some(prev) => prev + (moving - prev) * (1.0 - (-dt / 0.05).exp()),
        };
        p.mv = Some(mv);
        let f = (if p.chained {
            1.0
        } else {
            smoothstep(0.0, 0.1, p.t)
        }) * (1.0 - smoothstep(0.76, 1.0, p.t));

        // Blend active legs directly, add delta for other parts
        let w_root = 1.0 - 0.6 * mv;
        pose.root.x += (m.root.x - d.root.x) * w_root;
        pose.root.y += (m.root.y - d.root.y) * w_root;
        pose.root.z += (m.root.z - d.root.z) * w_root;
        pose.root.yaw += (m.root.yaw - d.root.yaw) * w_root;
        pose.root.pitch += (m.root.pitch - d.root.pitch) * w_root;
        pose.root.roll += (m.root.roll - d.root.roll) * w_root;
        pose.root.pivot_y += (m.root.pivot_y - d.root.pivot_y) * w_root;
        pose.root.squash += (m.root.squash - d.root.squash) * w_root;

        let w_pelvis = 1.0 - 0.55 * mv;
        pose.pelvis.x += (m.pelvis.x - d.pelvis.x) * w_pelvis;
        pose.pelvis.y += (m.pelvis.y - d.pelvis.y) * w_pelvis;
        pose.pelvis.z += (m.pelvis.z - d.pelvis.z) * w_pelvis;
        pose.pelvis.roll += (m.pelvis.roll - d.pelvis.roll) * w_pelvis;

        let w_chest = 1.0 - 0.3 * mv;
        pose.chest.x += (m.chest.x - d.chest.x) * w_chest;
        pose.chest.y += (m.chest.y - d.chest.y) * w_chest;
        pose.chest.z += (m.chest.z - d.chest.z) * w_chest;
        pose.chest.roll += (m.chest.roll - d.chest.roll) * w_chest;

        let w_other = 1.0 - 0.15 * mv;
        pose.head.x += (m.head.x - d.head.x) * w_other;
        pose.head.y += (m.head.y - d.head.y) * w_other;
        pose.head.z += (m.head.z - d.head.z) * w_other;
        pose.head.yaw += (m.head.yaw - d.head.yaw) * w_other;
        pose.head.pitch += (m.head.pitch - d.head.pitch) * w_other;
        pose.head.roll += (m.head.roll - d.head.roll) * w_other;
        pose.ear_l.pitch += (m.ear_l.pitch - d.ear_l.pitch) * w_other;
        pose.ear_l.splay += (m.ear_l.splay - d.ear_l.splay) * w_other;
        pose.ear_r.pitch += (m.ear_r.pitch - d.ear_r.pitch) * w_other;
        pose.ear_r.splay += (m.ear_r.splay - d.ear_r.splay) * w_other;
        pose.tail.lift += (m.tail.lift - d.tail.lift) * w_other;
        pose.tail.side += (m.tail.side - d.tail.side) * w_other;
        pose.tail.curl_up += (m.tail.curl_up - d.tail.curl_up) * w_other;
        pose.tail.curl_side += (m.tail.curl_side - d.tail.curl_side) * w_other;
        pose.tail.wave += (m.tail.wave - d.tail.wave) * w_other;
        pose.tail.phase += (m.tail.phase - d.tail.phase) * w_other;
        pose.tail.ground += (m.tail.ground - d.tail.ground) * w_other;
        pose.eyes.open += (m.eyes.open - d.eyes.open) * w_other;
        pose.eyes.look_x += (m.eyes.look_x - d.eyes.look_x) * w_other;
        pose.eyes.look_y += (m.eyes.look_y - d.eyes.look_y) * w_other;
        pose.eyes.happy += (m.eyes.happy - d.eyes.happy) * w_other;
        pose.eyes.dizzy += (m.eyes.dizzy - d.eyes.dizzy) * w_other;
        pose.mouth.open += (m.mouth.open - d.mouth.open) * w_other;

        let w_leg = 1.0 - mv;
        for leg in ALL_LEGS {
            let ml = m.leg(leg);
            let dl = d.leg(leg);
            let dst = pose.leg_mut(leg);
            if active_legs.contains(&leg) {
                dst.x = lerp(dst.x, ml.x, f);
                dst.y = lerp(dst.y, ml.y, f);
                dst.z = lerp(dst.z, ml.z, f);
                dst.curl = lerp(dst.curl, ml.curl, f);
            } else {
                dst.x += (ml.x - dl.x) * w_leg;
                dst.y += (ml.y - dl.y) * w_leg;
                dst.z += (ml.z - dl.z) * w_leg;
                dst.curl += (ml.curl - dl.curl) * w_leg;
            }
        }
        pose.fx.impact_l += m.fx.impact_l - d.fx.impact_l;
        pose.fx.impact_r += m.fx.impact_r - d.fx.impact_r;
        self.paw = Some(p);
    }

    fn apply_secondary(
        &mut self,
        pose: &mut CatPose,
        dt: f64,
        vel_wx: f64,
        vel_wz: f64,
        n_wx: f64,
        o_wz: f64,
    ) {
        let name = self.act.name;
        let active_idle = name == ClipId::Idle && !self.reduced_motion;
        let target_w = if active_idle {
            1.0
        } else if matches!(name, ClipId::Sit | ClipId::Loading) {
            0.25
        } else {
            0.0
        };
        self.look_w += (target_w - self.look_w) * (1.0 - (-dt / 0.09).exp());

        let sub_dt = dt * 0.25;
        let k_exp = 1.0 - (-sub_dt / 0.03).exp();
        for _ in 0..4 {
            self.spring_vx += (self.vel_x - self.spring_vx) * k_exp;
            self.spring_vz += (self.vel_z - self.spring_vz) * k_exp;
            self.spring_ax += ((self.spring_vx - self.spring_tx) * 300.0 - self.spring_ax * 17.0) * sub_dt;
            self.spring_az += ((self.spring_vz - self.spring_tz) * 300.0 - self.spring_az * 17.0) * sub_dt;
            self.spring_tx += self.spring_ax * sub_dt;
            self.spring_tz += self.spring_az * sub_dt;
            self.tail_spring_v +=
                ((clamp(self.yaw_vel, -9.0, 9.0) * 0.075 - self.tail_spring_x) * 210.0
                    - self.tail_spring_v * 13.0)
                    * sub_dt;
            self.tail_spring_x += self.tail_spring_v * sub_dt;
        }
        if self.reduced_motion {
            return;
        }
        let cy = self.yaw.cos();
        let sy = self.yaw.sin();
        let ux = self.spring_tx - self.spring_vx;
        let uz = self.spring_tz - self.spring_vz;
        let nw = self.look_w;
        let o = soft_clamp((ux * sy + uz * cy) * 0.02, 6.0) * nw;
        let h = soft_clamp((ux * cy - uz * sy) * 0.016, 4.0) * nw;
        pose.pelvis.z += o * 0.4;
        pose.chest.z += o * 0.8;
        pose.head.z += o * 1.35;
        pose.head.y -= o.abs() * 0.3;
        pose.chest.y -= o.abs() * 0.15;
        pose.head.pitch += o * 0.022;
        pose.pelvis.x += h * 0.3;
        pose.chest.x += h * 0.6;
        pose.head.x += h * 1.1;
        pose.head.roll -= h * 0.02;
        pose.ear_l.pitch += (-o).max(0.0) * 0.02;
        pose.ear_r.pitch += (-o).max(0.0) * 0.02;

        let aa = soft_clamp(self.tail_spring_x, 0.75) * nw;
        pose.tail.side -= aa * 0.6;
        pose.tail.curl_side -= aa * 1.5;
        pose.tail.curl_up += soft_clamp(o * 0.05, 0.3);

        let ma = n_wx + vel_wx * TUNE_LOOK - self.pos_x;
        let mx = o_wz + vel_wz * TUNE_LOOK - self.pos_z;
        let dist = ma.hypot(mx);
        let (mut ta, mut na, mut cq) = (0.0, 0.0, 0.0);
        if active_idle && dist > 0.5 * self.facts.reach {
            let sa = wrap_angle(ma.atan2(mx) - self.yaw);
            ta = clamp(sa, -0.85, 0.85) * if sa.abs() > 2.6 { 0.3 } else { 1.0 };
            na = clamp(sa * 1.4, -1.0, 1.0);
            cq = -clamp((self.facts.reach - dist) / self.facts.reach, 0.0, 0.6)
                + if self.paw.is_some() { -0.35 } else { 0.0 };
        }
        let k_look = 1.0 - (-dt / 0.055).exp();
        self.look_yaw += (ta * 0.8 - self.look_yaw) * k_look;
        self.look_ex += (na - self.look_ex) * k_look;
        self.look_ey += (cq - self.look_ey) * k_look;
        pose.head.yaw += self.look_yaw * nw;
        pose.head.roll -= self.look_yaw * 0.12 * nw;
        pose.eyes.look_x = clamp(pose.eyes.look_x + self.look_ex * nw, -1.0, 1.0);
        pose.eyes.look_y = clamp(pose.eyes.look_y + self.look_ey * nw, -1.0, 1.0);
    }

    fn apply_feet(
        &mut self,
        pose: &mut CatPose,
        dt: f64,
        ka: ClipId,
        reach_legs: &[LegId],
        hop_y: f64,
    ) {
        let fq = sin_e().powf(0.62);
        let m = self.yaw + pose.root.yaw;
        let dm = m.cos();
        let um = m.sin();
        let kx = self.pos_x + pose.root.x;
        let kz = self.pos_z + pose.root.z;
        let grounded_clip = matches!(ka, ClipId::Idle | ClipId::Sit | ClipId::Loading);
        let unlock = hop_y > 1.2 || !grounded_clip;
        let mut stepping_count = self
            .feet
            .iter()
            .filter(|f| f.is_some_and(|fs| fs.step.is_some()))
            .count();
        let calm = self.speed_smooth < 14.0 && self.yaw_vel.abs() < 0.6;
        let n_spd = self.vel_x.hypot(self.vel_z * fq) + self.yaw_vel.abs() * 20.0;
        let step_dur = clamp(0.17 - n_spd * 2e-4, 0.09, 0.17);

        let mut candidates: Vec<(f64, LegId)> = Vec::with_capacity(4);
        for leg in ALL_LEGS {
            let lp = pose.leg(leg);
            let bx = kx + lp.x * dm + lp.z * um;
            let bz = kz - lp.x * um + lp.z * dm;
            let idx = leg as usize;
            let fs = self.feet[idx].get_or_insert(FootState {
                x: bx,
                z: bz,
                y: lp.y,
                bx,
                bz,
                rx: 0.0,
                rz: 0.0,
                h: 0.0,
                curl: lp.curl,
                step: None,
                down: true,
            });
            fs.bx = bx;
            fs.bz = bz;
            fs.curl = lp.curl;
            let is_reach = reach_legs.contains(&leg);
            if unlock || lp.y > 0.9 || is_reach {
                fs.step = None;
                fs.down = false;
                let damp = (-dt / if is_reach { 0.03 } else if unlock { 0.05 } else { 0.04 }).exp();
                fs.rx *= damp;
                fs.rz *= damp;
                fs.h *= damp;
            } else if let Some(st) = fs.step.as_mut() {
                st.u = (st.u + dt / st.dur).min(1.0);
                let ka_s = smoothstep(0.0, 1.0, st.u);
                let dq = if st.tx.is_none() {
                    1.0
                } else {
                    1.0 - smoothstep(0.35, 0.7, st.u)
                };
                let bq = bx + clamp(self.vel_x * st.dur * 0.6, -14.0, 14.0);
                let qv = bz + clamp(self.vel_z * st.dur * 0.6, -14.0, 14.0);
                let tx = if dq == 1.0 {
                    bq
                } else {
                    lerp(st.tx.unwrap(), bq, dq)
                };
                let tz = if dq == 1.0 {
                    qv
                } else {
                    lerp(st.tz.unwrap(), qv, dq)
                };
                st.tx = Some(tx);
                st.tz = Some(tz);
                fs.rx = lerp(st.x, tx, ka_s) - bx;
                fs.rz = lerp(st.z, tz, ka_s) - bz;
                let s_sin = (PI * st.u).sin();
                fs.h = st.h * s_sin;
                fs.curl = fs.curl.max(0.5 * s_sin);
                if st.u >= 1.0 {
                    fs.step = None;
                    fs.down = true;
                    fs.h = 0.0;
                }
            } else {
                if fs.down {
                    fs.rx = fs.x - bx;
                    fs.rz = fs.z - bz;
                } else {
                    fs.down = true;
                }
                fs.h *= (-dt / 0.03).exp();
                if self.overspeed > 0.0 && self.gait != GaitMode::Idle {
                    let damp = (-dt / 0.05 * self.overspeed).exp();
                    fs.rx *= damp;
                    fs.rz *= damp;
                }
                candidates.push((fs.rx.hypot(fs.rz * fq), leg));
            }
        }

        candidates.sort_by(|a, b| b.0.total_cmp(&a.0));
        let step_at = if calm && self.gait == GaitMode::Idle {
            TUNE_SETTLE_AT
        } else {
            TUNE_STEP_AT
        };
        let step_max = TUNE_STEP_MAX * if self.gait == GaitMode::Run { 1.4 } else { 1.0 };
        for (err, leg) in candidates {
            let opp_stepping = self.feet[leg.opposite() as usize].is_some_and(|f| f.step.is_some());
            if err > step_max || (err > step_at && stepping_count < 2 && !opp_stepping) {
                let fs = self.feet[leg as usize].as_mut().unwrap();
                fs.step = Some(FootStep {
                    u: 0.0,
                    dur: if err > step_max {
                        step_dur * 0.75
                    } else {
                        step_dur
                    },
                    x: fs.x,
                    z: fs.z,
                    h: clamp(3.0 + err * 0.35, 3.0, 9.0),
                    tx: None,
                    tz: None,
                });
                stepping_count += 1;
            }
        }

        for leg in ALL_LEGS {
            let fs = self.feet[leg as usize].as_mut().unwrap();
            let lp = pose.leg(leg);
            let mut k = fs.bx + fs.rx;
            let mut sa = fs.bz + fs.rz;
            let is_reach = reach_legs.contains(&leg);
            if let (Some(g), None, true) = (self.grab.as_mut(), self.paw, is_reach) {
                let cy = self.yaw.cos();
                let sy = self.yaw.sin();
                let qv = g.g;
                let mut hv = self.tgt_x - (self.pos_x + self.facts.reach * sy);
                let mut yq = self.tgt_z - (self.pos_z + self.facts.reach * cy);
                let ca = hv.hypot(yq);
                if ca > 26.0 {
                    hv *= 26.0 / ca;
                    yq *= 26.0 / ca;
                }
                g.x = self.pos_x + self.facts.reach * sy + hv;
                g.z = self.pos_z + self.facts.reach * cy + yq;
                k += hv * qv;
                sa += yq * qv;
                pose.chest.x += (hv * cy - yq * sy) * 0.15 * qv;
                pose.chest.z += (hv * sy + yq * cy) * 0.15 * qv;
            } else if is_reach {
                if let Some(p) = self.paw {
                    let hit_pose = eval_clip_for(self.animal, p.side.clip(), self.facts.hit, self.yaw);
                    let bq = hit_pose.leg(leg);
                    let qv_x = if reach_legs.len() > 1 { 0.0 } else { bq.x };
                    let qv_z = bq.z + 1.8;
                    let hv = 0.25 / reach_legs.len() as f64;
                    let yq = smoothstep(0.12, self.facts.hit, p.t) * (1.0 - smoothstep(0.56, 0.86, p.t));
                    let ca = self.yaw.cos();
                    let sq = self.yaw.sin();
                    let mq = if p.hit { p.hx.unwrap_or(self.tgt_x) } else { self.tgt_x };
                    let jq = if p.hit { p.hz.unwrap_or(self.tgt_z) } else { self.tgt_z };
                    let mut sv = mq - (self.pos_x + qv_x * ca + qv_z * sq);
                    let mut cv = jq - (self.pos_z - qv_x * sq + qv_z * ca);
                    let len = sv.hypot(cv);
                    if len > 26.0 {
                        sv *= 26.0 / len;
                        cv *= 26.0 / len;
                    }
                    let cx = sv * yq;
                    let cz = cv * yq;
                    k += cx;
                    sa += cz;
                    pose.chest.x += (cx * ca - cz * sq) * hv;
                    pose.chest.z += (cx * sq + cz * ca) * hv;
                }
            }
            fs.x = k;
            fs.z = sa;
            fs.y = lp.y + fs.h;
            let dx = k - kx;
            let dz = sa - kz;
            let dst = pose.leg_mut(leg);
            dst.x = dx * dm - dz * um;
            dst.z = dx * um + dz * dm;
            dst.y = fs.y;
            dst.curl = fs.curl;
        }
    }
}
