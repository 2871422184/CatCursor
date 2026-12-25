use super::math::{DEG, lerp, wrap_angle};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RootPose {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub yaw: f64,
    pub pitch: f64,
    pub roll: f64,
    pub pivot_y: f64,
    pub squash: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TorsoPose {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub roll: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeadPose {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub yaw: f64,
    pub pitch: f64,
    pub roll: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EarPose {
    pub pitch: f64,
    pub splay: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LegPose {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub curl: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TailPose {
    pub lift: f64,
    pub side: f64,
    pub curl_up: f64,
    pub curl_side: f64,
    pub wave: f64,
    pub phase: f64,
    pub ground: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EyesPose {
    pub open: f64,
    pub look_x: f64,
    pub look_y: f64,
    pub happy: f64,
    pub dizzy: f64,
    pub phase: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MouthPose {
    pub open: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpinnerPose {
    pub alpha: f64,
    pub phase: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShadowPose {
    pub alpha: f64,
    pub scale: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FxPose {
    pub zzz: f64,
    pub hearts: f64,
    pub stars: f64,
    pub impact_l: f64,
    pub impact_r: f64,
    pub purr: f64,
    pub meow: f64,
    pub loud: f64,
    pub boil: f64,
    pub phase: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LegId {
    FL = 0,
    FR = 1,
    BL = 2,
    BR = 3,
}

pub const ALL_LEGS: [LegId; 4] = [LegId::FL, LegId::FR, LegId::BL, LegId::BR];

impl LegId {
    #[inline]
    pub const fn is_front(self) -> bool {
        matches!(self, Self::FL | Self::FR)
    }

    #[inline]
    pub const fn side_sign(self) -> f64 {
        match self {
            Self::FL | Self::BL => 1.0,
            Self::FR | Self::BR => -1.0,
        }
    }

    #[inline]
    pub const fn opposite(self) -> Self {
        match self {
            Self::FL => Self::FR,
            Self::FR => Self::FL,
            Self::BL => Self::BR,
            Self::BR => Self::BL,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AnimalPoseExtra {
    pub dog_ear_g: [f64; 3],
    pub dog_ear_floor: f64,
    pub ham_cheek: f64,
    pub ham_nose: f64,
    pub rab_tip: f64,
    pub rab_nose: f64,
}

impl Default for AnimalPoseExtra {
    fn default() -> Self {
        Self {
            dog_ear_g: [0.0, -1.0, 0.0],
            dog_ear_floor: 99.0,
            ham_cheek: 0.0,
            ham_nose: 0.0,
            rab_tip: 0.0,
            rab_nose: 0.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CatPose {
    pub root: RootPose,
    pub pelvis: TorsoPose,
    pub chest: TorsoPose,
    pub head: HeadPose,
    pub ear_l: EarPose,
    pub ear_r: EarPose,
    pub leg_fl: LegPose,
    pub leg_fr: LegPose,
    pub leg_bl: LegPose,
    pub leg_br: LegPose,
    pub tail: TailPose,
    pub eyes: EyesPose,
    pub mouth: MouthPose,
    pub spinner: SpinnerPose,
    pub shadow: ShadowPose,
    pub fx: FxPose,
    pub extra: AnimalPoseExtra,
}

/// Number of blendable channels (all pose fields minus eyes.phase, fx.phase, spinner.phase, spinner.alpha).
/// Total fields: 8 + 4 + 4 + 6 + 2 + 2 + 4*4 + 7 + 6 + 1 + 2 + 2 + 10 = 70
/// Excluded from controller blend: 4 -> 66 blendable channels.
pub const BLEND_CHANNELS: usize = 66;
pub const ROOT_YAW_CHANNEL: usize = 3;

/// Metadata for each blendable channel: (is_angle, is_tail).
pub const CHANNEL_META: [(bool, bool); BLEND_CHANNELS] = [
    // root (0..8): x, y, z, yaw, pitch, roll, pivot_y, squash
    (false, false),
    (false, false),
    (false, false),
    (true, false),  // 3: root.yaw
    (true, false),  // 4: root.pitch
    (true, false),  // 5: root.roll
    (false, false),
    (false, false),
    // pelvis (8..12): x, y, z, roll
    (false, false),
    (false, false),
    (false, false),
    (false, false),
    // chest (12..16): x, y, z, roll
    (false, false),
    (false, false),
    (false, false),
    (false, false),
    // head (16..22): x, y, z, yaw, pitch, roll
    (false, false),
    (false, false),
    (false, false),
    (true, false), // 19: head.yaw
    (false, false),
    (false, false),
    // ear_l (22..24)
    (false, false),
    (false, false),
    // ear_r (24..26)
    (false, false),
    (false, false),
    // leg_fl..leg_br (26..42)
    (false, false),
    (false, false),
    (false, false),
    (false, false),
    (false, false),
    (false, false),
    (false, false),
    (false, false),
    (false, false),
    (false, false),
    (false, false),
    (false, false),
    (false, false),
    (false, false),
    (false, false),
    (false, false),
    // tail (42..49): lift, side, curl_up, curl_side, wave, phase, ground
    (false, true),
    (false, true),
    (false, true),
    (false, true),
    (false, true),
    (true, true), // 47: tail.phase
    (false, true),
    // eyes (49..54): open, look_x, look_y, happy, dizzy (phase excluded)
    (false, false),
    (false, false),
    (false, false),
    (false, false),
    (false, false),
    // mouth (54..55): open
    (false, false),
    // shadow (55..57): alpha, scale
    (false, false),
    (false, false),
    // fx (57..66): zzz, hearts, stars, impact_l, impact_r, purr, meow, loud, boil (phase excluded)
    (false, false),
    (false, false),
    (false, false),
    (false, false),
    (false, false),
    (false, false),
    (false, false),
    (false, false),
    (false, false),
];

/// Total fields in CatPose for Hermite sequence interpolation (all 70 fields).
pub const ALL_CHANNELS: usize = 70;

impl Default for CatPose {
    fn default() -> Self {
        Self::rest()
    }
}

impl CatPose {
    pub fn rest() -> Self {
        Self {
            root: RootPose {
                x: 0.0,
                y: 0.0,
                z: 0.0,
                yaw: 0.0,
                pitch: 0.0,
                roll: 0.0,
                pivot_y: 0.0,
                squash: 1.0,
            },
            pelvis: TorsoPose {
                x: 0.0,
                y: 25.0,
                z: -15.0,
                roll: 0.0,
            },
            chest: TorsoPose {
                x: 0.0,
                y: 27.0,
                z: 13.0,
                roll: 0.0,
            },
            head: HeadPose {
                x: 0.0,
                y: 50.0,
                z: 22.0,
                yaw: 0.0,
                pitch: 0.0,
                roll: 0.0,
            },
            ear_l: EarPose {
                pitch: 0.0,
                splay: 0.0,
            },
            ear_r: EarPose {
                pitch: 0.0,
                splay: 0.0,
            },
            leg_fl: LegPose {
                x: 10.0,
                y: 0.0,
                z: 17.0,
                curl: 0.0,
            },
            leg_fr: LegPose {
                x: -10.0,
                y: 0.0,
                z: 17.0,
                curl: 0.0,
            },
            leg_bl: LegPose {
                x: 10.0,
                y: 0.0,
                z: -17.0,
                curl: 0.0,
            },
            leg_br: LegPose {
                x: -10.0,
                y: 0.0,
                z: -17.0,
                curl: 0.0,
            },
            tail: TailPose {
                lift: 35.0 * DEG,
                side: 0.0,
                curl_up: 40.0 * DEG,
                curl_side: 0.0,
                wave: 0.0,
                phase: 0.0,
                ground: 1.0,
            },
            eyes: EyesPose {
                open: 1.0,
                look_x: 0.0,
                look_y: 0.0,
                happy: 0.0,
                dizzy: 0.0,
                phase: 0.0,
            },
            mouth: MouthPose { open: 0.0 },
            spinner: SpinnerPose {
                alpha: 0.0,
                phase: 0.0,
            },
            shadow: ShadowPose {
                alpha: 1.0,
                scale: 1.0,
            },
            fx: FxPose {
                zzz: 0.0,
                hearts: 0.0,
                stars: 0.0,
                impact_l: 0.0,
                impact_r: 0.0,
                purr: 0.0,
                meow: 0.0,
                loud: 1.0,
                boil: 0.0,
                phase: 0.0,
            },
            extra: AnimalPoseExtra::default(),
        }
    }

    #[inline]
    pub fn leg(&self, id: LegId) -> LegPose {
        match id {
            LegId::FL => self.leg_fl,
            LegId::FR => self.leg_fr,
            LegId::BL => self.leg_bl,
            LegId::BR => self.leg_br,
        }
    }

    #[inline]
    pub fn leg_mut(&mut self, id: LegId) -> &mut LegPose {
        match id {
            LegId::FL => &mut self.leg_fl,
            LegId::FR => &mut self.leg_fr,
            LegId::BL => &mut self.leg_bl,
            LegId::BR => &mut self.leg_br,
        }
    }

    pub fn lerp(a: &Self, b: &Self, t: f64) -> Self {
        let la = |x: f64, y: f64| x + wrap_angle(y - x) * t;
        Self {
            root: RootPose {
                x: lerp(a.root.x, b.root.x, t),
                y: lerp(a.root.y, b.root.y, t),
                z: lerp(a.root.z, b.root.z, t),
                yaw: la(a.root.yaw, b.root.yaw),
                pitch: la(a.root.pitch, b.root.pitch),
                roll: la(a.root.roll, b.root.roll),
                pivot_y: lerp(a.root.pivot_y, b.root.pivot_y, t),
                squash: lerp(a.root.squash, b.root.squash, t),
            },
            pelvis: TorsoPose {
                x: lerp(a.pelvis.x, b.pelvis.x, t),
                y: lerp(a.pelvis.y, b.pelvis.y, t),
                z: lerp(a.pelvis.z, b.pelvis.z, t),
                roll: lerp(a.pelvis.roll, b.pelvis.roll, t),
            },
            chest: TorsoPose {
                x: lerp(a.chest.x, b.chest.x, t),
                y: lerp(a.chest.y, b.chest.y, t),
                z: lerp(a.chest.z, b.chest.z, t),
                roll: lerp(a.chest.roll, b.chest.roll, t),
            },
            head: HeadPose {
                x: lerp(a.head.x, b.head.x, t),
                y: lerp(a.head.y, b.head.y, t),
                z: lerp(a.head.z, b.head.z, t),
                yaw: la(a.head.yaw, b.head.yaw),
                pitch: lerp(a.head.pitch, b.head.pitch, t),
                roll: lerp(a.head.roll, b.head.roll, t),
            },
            ear_l: EarPose {
                pitch: lerp(a.ear_l.pitch, b.ear_l.pitch, t),
                splay: lerp(a.ear_l.splay, b.ear_l.splay, t),
            },
            ear_r: EarPose {
                pitch: lerp(a.ear_r.pitch, b.ear_r.pitch, t),
                splay: lerp(a.ear_r.splay, b.ear_r.splay, t),
            },
            leg_fl: Self::lerp_leg(a.leg_fl, b.leg_fl, t),
            leg_fr: Self::lerp_leg(a.leg_fr, b.leg_fr, t),
            leg_bl: Self::lerp_leg(a.leg_bl, b.leg_bl, t),
            leg_br: Self::lerp_leg(a.leg_br, b.leg_br, t),
            tail: TailPose {
                lift: lerp(a.tail.lift, b.tail.lift, t),
                side: lerp(a.tail.side, b.tail.side, t),
                curl_up: lerp(a.tail.curl_up, b.tail.curl_up, t),
                curl_side: lerp(a.tail.curl_side, b.tail.curl_side, t),
                wave: lerp(a.tail.wave, b.tail.wave, t),
                phase: la(a.tail.phase, b.tail.phase),
                ground: lerp(a.tail.ground, b.tail.ground, t),
            },
            eyes: EyesPose {
                open: lerp(a.eyes.open, b.eyes.open, t),
                look_x: lerp(a.eyes.look_x, b.eyes.look_x, t),
                look_y: lerp(a.eyes.look_y, b.eyes.look_y, t),
                happy: lerp(a.eyes.happy, b.eyes.happy, t),
                dizzy: lerp(a.eyes.dizzy, b.eyes.dizzy, t),
                phase: lerp(a.eyes.phase, b.eyes.phase, t),
            },
            mouth: MouthPose {
                open: lerp(a.mouth.open, b.mouth.open, t),
            },
            spinner: SpinnerPose {
                alpha: lerp(a.spinner.alpha, b.spinner.alpha, t),
                phase: lerp(a.spinner.phase, b.spinner.phase, t),
            },
            shadow: ShadowPose {
                alpha: lerp(a.shadow.alpha, b.shadow.alpha, t),
                scale: lerp(a.shadow.scale, b.shadow.scale, t),
            },
            fx: FxPose {
                zzz: lerp(a.fx.zzz, b.fx.zzz, t),
                hearts: lerp(a.fx.hearts, b.fx.hearts, t),
                stars: lerp(a.fx.stars, b.fx.stars, t),
                impact_l: lerp(a.fx.impact_l, b.fx.impact_l, t),
                impact_r: lerp(a.fx.impact_r, b.fx.impact_r, t),
                purr: lerp(a.fx.purr, b.fx.purr, t),
                meow: lerp(a.fx.meow, b.fx.meow, t),
                loud: lerp(a.fx.loud, b.fx.loud, t),
                boil: lerp(a.fx.boil, b.fx.boil, t),
                phase: lerp(a.fx.phase, b.fx.phase, t),
            },
            extra: AnimalPoseExtra::default(),
        }
    }

    #[inline]
    fn lerp_leg(a: LegPose, b: LegPose, t: f64) -> LegPose {
        LegPose {
            x: lerp(a.x, b.x, t),
            y: lerp(a.y, b.y, t),
            z: lerp(a.z, b.z, t),
            curl: lerp(a.curl, b.curl, t),
        }
    }

    pub fn pack_blend(&self, out: &mut [f64; BLEND_CHANNELS]) {
        out[0] = self.root.x;
        out[1] = self.root.y;
        out[2] = self.root.z;
        out[3] = self.root.yaw;
        out[4] = self.root.pitch;
        out[5] = self.root.roll;
        out[6] = self.root.pivot_y;
        out[7] = self.root.squash;
        out[8] = self.pelvis.x;
        out[9] = self.pelvis.y;
        out[10] = self.pelvis.z;
        out[11] = self.pelvis.roll;
        out[12] = self.chest.x;
        out[13] = self.chest.y;
        out[14] = self.chest.z;
        out[15] = self.chest.roll;
        out[16] = self.head.x;
        out[17] = self.head.y;
        out[18] = self.head.z;
        out[19] = self.head.yaw;
        out[20] = self.head.pitch;
        out[21] = self.head.roll;
        out[22] = self.ear_l.pitch;
        out[23] = self.ear_l.splay;
        out[24] = self.ear_r.pitch;
        out[25] = self.ear_r.splay;
        out[26] = self.leg_fl.x;
        out[27] = self.leg_fl.y;
        out[28] = self.leg_fl.z;
        out[29] = self.leg_fl.curl;
        out[30] = self.leg_fr.x;
        out[31] = self.leg_fr.y;
        out[32] = self.leg_fr.z;
        out[33] = self.leg_fr.curl;
        out[34] = self.leg_bl.x;
        out[35] = self.leg_bl.y;
        out[36] = self.leg_bl.z;
        out[37] = self.leg_bl.curl;
        out[38] = self.leg_br.x;
        out[39] = self.leg_br.y;
        out[40] = self.leg_br.z;
        out[41] = self.leg_br.curl;
        out[42] = self.tail.lift;
        out[43] = self.tail.side;
        out[44] = self.tail.curl_up;
        out[45] = self.tail.curl_side;
        out[46] = self.tail.wave;
        out[47] = self.tail.phase;
        out[48] = self.tail.ground;
        out[49] = self.eyes.open;
        out[50] = self.eyes.look_x;
        out[51] = self.eyes.look_y;
        out[52] = self.eyes.happy;
        out[53] = self.eyes.dizzy;
        out[54] = self.mouth.open;
        out[55] = self.shadow.alpha;
        out[56] = self.shadow.scale;
        out[57] = self.fx.zzz;
        out[58] = self.fx.hearts;
        out[59] = self.fx.stars;
        out[60] = self.fx.impact_l;
        out[61] = self.fx.impact_r;
        out[62] = self.fx.purr;
        out[63] = self.fx.meow;
        out[64] = self.fx.loud;
        out[65] = self.fx.boil;
    }

    pub fn unpack_blend(&mut self, src: &[f64; BLEND_CHANNELS]) {
        self.root.x = src[0];
        self.root.y = src[1];
        self.root.z = src[2];
        self.root.yaw = src[3];
        self.root.pitch = src[4];
        self.root.roll = src[5];
        self.root.pivot_y = src[6];
        self.root.squash = src[7];
        self.pelvis.x = src[8];
        self.pelvis.y = src[9];
        self.pelvis.z = src[10];
        self.pelvis.roll = src[11];
        self.chest.x = src[12];
        self.chest.y = src[13];
        self.chest.z = src[14];
        self.chest.roll = src[15];
        self.head.x = src[16];
        self.head.y = src[17];
        self.head.z = src[18];
        self.head.yaw = src[19];
        self.head.pitch = src[20];
        self.head.roll = src[21];
        self.ear_l.pitch = src[22];
        self.ear_l.splay = src[23];
        self.ear_r.pitch = src[24];
        self.ear_r.splay = src[25];
        self.leg_fl.x = src[26];
        self.leg_fl.y = src[27];
        self.leg_fl.z = src[28];
        self.leg_fl.curl = src[29];
        self.leg_fr.x = src[30];
        self.leg_fr.y = src[31];
        self.leg_fr.z = src[32];
        self.leg_fr.curl = src[33];
        self.leg_bl.x = src[34];
        self.leg_bl.y = src[35];
        self.leg_bl.z = src[36];
        self.leg_bl.curl = src[37];
        self.leg_br.x = src[38];
        self.leg_br.y = src[39];
        self.leg_br.z = src[40];
        self.leg_br.curl = src[41];
        self.tail.lift = src[42];
        self.tail.side = src[43];
        self.tail.curl_up = src[44];
        self.tail.curl_side = src[45];
        self.tail.wave = src[46];
        self.tail.phase = src[47];
        self.tail.ground = src[48];
        self.eyes.open = src[49];
        self.eyes.look_x = src[50];
        self.eyes.look_y = src[51];
        self.eyes.happy = src[52];
        self.eyes.dizzy = src[53];
        self.mouth.open = src[54];
        self.shadow.alpha = src[55];
        self.shadow.scale = src[56];
        self.fx.zzz = src[57];
        self.fx.hearts = src[58];
        self.fx.stars = src[59];
        self.fx.impact_l = src[60];
        self.fx.impact_r = src[61];
        self.fx.purr = src[62];
        self.fx.meow = src[63];
        self.fx.loud = src[64];
        self.fx.boil = src[65];
    }

    pub fn pack_all(&self) -> [f64; ALL_CHANNELS] {
        let mut a = [0.0; ALL_CHANNELS];
        let mut b = [0.0; BLEND_CHANNELS];
        self.pack_blend(&mut b);
        a[..BLEND_CHANNELS].copy_from_slice(&b);
        a[66] = self.eyes.phase;
        a[67] = self.spinner.alpha;
        a[68] = self.spinner.phase;
        a[69] = self.fx.phase;
        a
    }

    pub fn unpack_all(a: &[f64; ALL_CHANNELS]) -> Self {
        let mut pose = Self::rest();
        let mut b = [0.0; BLEND_CHANNELS];
        b.copy_from_slice(&a[..BLEND_CHANNELS]);
        pose.unpack_blend(&b);
        pose.eyes.phase = a[66];
        pose.spinner.alpha = a[67];
        pose.spinner.phase = a[68];
        pose.fx.phase = a[69];
        pose
    }

    /// Which part group each ALL_CHANNELS index belongs to (for lag offsets in Hermite Seq).
    pub fn channel_group(idx: usize) -> PoseGroup {
        match idx {
            0..=7 => PoseGroup::Root,
            8..=11 => PoseGroup::Pelvis,
            12..=15 => PoseGroup::Chest,
            16..=21 => PoseGroup::Head,
            22..=23 => PoseGroup::EarL,
            24..=25 => PoseGroup::EarR,
            26..=29 => PoseGroup::LegFL,
            30..=33 => PoseGroup::LegFR,
            34..=37 => PoseGroup::LegBL,
            38..=41 => PoseGroup::LegBR,
            42..=48 => PoseGroup::Tail,
            49..=53 | 66 => PoseGroup::Eyes,
            54 => PoseGroup::Mouth,
            55..=56 => PoseGroup::Shadow,
            67..=68 => PoseGroup::Spinner,
            _ => PoseGroup::Fx,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PoseGroup {
    Root,
    Pelvis,
    Chest,
    Head,
    EarL,
    EarR,
    LegFL,
    LegFR,
    LegBL,
    LegBR,
    Tail,
    Eyes,
    Mouth,
    Shadow,
    Spinner,
    Fx,
}
