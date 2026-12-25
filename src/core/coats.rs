use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rgb(pub u8, pub u8, pub u8);

impl Rgb {
    pub const fn hex(v: u32) -> Self {
        Self(((v >> 16) & 0xFF) as u8, ((v >> 8) & 0xFF) as u8, (v & 0xFF) as u8)
    }

    pub const fn to_u32(self) -> u32 {
        ((self.0 as u32) << 16) | ((self.1 as u32) << 8) | (self.2 as u32)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum AnimalId {
    Cat,
    Dog,
    Pug,
    Dachshund,
    Hamster,
    Rabbit,
}

impl AnimalId {
    pub const fn is_dog_family(self) -> bool {
        matches!(self, Self::Dog | Self::Pug | Self::Dachshund)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum CoatId {
    Black,
    Orange,
    Dog,
    Pug,
    Dachshund,
    Hamster,
    Rabbit,
}

impl Default for CoatId {
    fn default() -> Self {
        Self::Black
    }
}

impl CoatId {
    pub const ALL: [CoatId; 7] = [
        Self::Black,
        Self::Orange,
        Self::Dog,
        Self::Pug,
        Self::Dachshund,
        Self::Hamster,
        Self::Rabbit,
    ];

    pub const fn animal(self) -> AnimalId {
        match self {
            Self::Black | Self::Orange => AnimalId::Cat,
            Self::Dog => AnimalId::Dog,
            Self::Pug => AnimalId::Pug,
            Self::Dachshund => AnimalId::Dachshund,
            Self::Hamster => AnimalId::Hamster,
            Self::Rabbit => AnimalId::Rabbit,
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::Black => "黑猫",
            Self::Orange => "橘猫",
            Self::Dog => "小棕狗",
            Self::Pug => "巴哥犬",
            Self::Dachshund => "腊肠犬",
            Self::Hamster => "小仓鼠",
            Self::Rabbit => "小灰兔",
        }
    }

    pub const fn voice_labels(self) -> (&'static str, &'static str) {
        match self.animal() {
            AnimalId::Cat => ("轻喵", "大声喵!"),
            AnimalId::Dog | AnimalId::Dachshund => ("轻汪", "大声汪!"),
            AnimalId::Pug => ("轻吠", "大声吠!"),
            AnimalId::Hamster => ("轻吱", "大声吱!"),
            AnimalId::Rabbit => ("轻跺", "大声跺!"),
        }
    }

    pub const fn spec(self) -> &'static CoatSpec {
        match self {
            Self::Black => &COAT_BLACK,
            Self::Orange => &COAT_ORANGE,
            Self::Dog => &COAT_DOG,
            Self::Pug => &COAT_PUG,
            Self::Dachshund => &COAT_DACHSHUND,
            Self::Hamster => &COAT_HAMSTER,
            Self::Rabbit => &COAT_RABBIT,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct CoatSpec {
    pub label: &'static str,
    pub fur: Rgb,
    pub rim: Rgb,
    pub eye: Rgb,
    pub lid: Rgb,
    pub pupil: Option<Rgb>,
    pub spin: [Rgb; 2],
    pub stripe: Option<Rgb>,
    pub mouth: Rgb,
    pub ear: Option<Rgb>,
    pub tan: Option<Rgb>,
    pub nose: Option<Rgb>,
    pub tongue: Option<Rgb>,
    pub cream: Option<Rgb>,
    pub light: Option<Rgb>,
    pub pink: Option<Rgb>,
}

pub const COAT_BLACK: CoatSpec = CoatSpec {
    label: "Black cat",
    fur: Rgb(0x05, 0x05, 0x05),
    rim: Rgb(0x41, 0x41, 0x41),
    eye: Rgb(0xEA, 0xB7, 0x3C),
    lid: Rgb(0xEA, 0xB7, 0x3C),
    pupil: None,
    spin: [Rgb(255, 255, 255), Rgb(62, 62, 62)],
    stripe: None,
    mouth: Rgb(0xA3, 0x2A, 0x38),
    ear: None,
    tan: None,
    nose: None,
    tongue: None,
    cream: None,
    light: None,
    pink: None,
};

pub const COAT_ORANGE: CoatSpec = CoatSpec {
    label: "Orange striped cat",
    fur: Rgb(0xEE, 0x8E, 0x35),
    rim: Rgb(0xB4, 0x52, 0x0F),
    eye: Rgb(0xFF, 0xF3, 0xD6),
    lid: Rgb(0x4A, 0x1F, 0x06),
    pupil: Some(Rgb(0x1D, 0x0D, 0x04)),
    spin: [Rgb(255, 255, 255), Rgb(164, 80, 14)],
    stripe: Some(Rgb(0xC5, 0x5F, 0x14)),
    mouth: Rgb(0x6B, 0x14, 0x20),
    ear: None,
    tan: None,
    nose: None,
    tongue: None,
    cream: None,
    light: None,
    pink: None,
};

pub const COAT_DOG: CoatSpec = CoatSpec {
    label: "Brown dog",
    fur: Rgb(0x93, 0x60, 0x3C),
    rim: Rgb(0x56, 0x33, 0x1E),
    eye: Rgb(0xFF, 0xE9, 0xC6),
    lid: Rgb(0x2B, 0x15, 0x09),
    pupil: Some(Rgb(0x1D, 0x0D, 0x04)),
    spin: [Rgb(255, 255, 255), Rgb(84, 48, 25)],
    stripe: None,
    mouth: Rgb(0x70, 0x1B, 0x27),
    ear: Some(Rgb(0x56, 0x33, 0x1E)),
    tan: Some(Rgb(0xEF, 0xCB, 0x99)),
    nose: Some(Rgb(0x17, 0x10, 0x0D)),
    tongue: Some(Rgb(0xF0, 0x8C, 0x91)),
    cream: None,
    light: None,
    pink: None,
};

pub const COAT_PUG: CoatSpec = CoatSpec {
    label: "Pug",
    fur: Rgb(0xD8, 0xC2, 0xA0),
    rim: Rgb(0x46, 0x36, 0x2F),
    eye: Rgb(0xFF, 0xE9, 0xC6),
    lid: Rgb(0x2B, 0x15, 0x09),
    pupil: Some(Rgb(0x1D, 0x0D, 0x04)),
    spin: [Rgb(255, 255, 255), Rgb(128, 102, 68)],
    stripe: None,
    mouth: Rgb(0xB4, 0x38, 0x4A),
    ear: Some(Rgb(0x46, 0x36, 0x2F)),
    tan: Some(Rgb(0x46, 0x36, 0x2F)),
    nose: Some(Rgb(0x12, 0x0C, 0x0B)),
    tongue: Some(Rgb(0xF0, 0x8C, 0x91)),
    cream: None,
    light: None,
    pink: None,
};

pub const COAT_DACHSHUND: CoatSpec = CoatSpec {
    label: "Dachshund",
    fur: Rgb(0x2D, 0x22, 0x1E),
    rim: Rgb(0x58, 0x43, 0x36),
    eye: Rgb(0xFF, 0xE9, 0xC6),
    lid: Rgb(0xF0, 0xCB, 0x98),
    pupil: Some(Rgb(0x1D, 0x0D, 0x04)),
    spin: [Rgb(255, 255, 255), Rgb(90, 76, 70)],
    stripe: None,
    mouth: Rgb(0x70, 0x1B, 0x27),
    ear: Some(Rgb(0x58, 0x43, 0x36)),
    tan: Some(Rgb(0xCB, 0x87, 0x42)),
    nose: Some(Rgb(0x17, 0x10, 0x0D)),
    tongue: Some(Rgb(0xF0, 0x8C, 0x91)),
    cream: None,
    light: None,
    pink: None,
};

pub const COAT_HAMSTER: CoatSpec = CoatSpec {
    label: "Golden hamster",
    fur: Rgb(0xED, 0xBB, 0x72),
    rim: Rgb(0xD9, 0x9F, 0x52),
    eye: Rgb(0xFF, 0xF6, 0xE2),
    lid: Rgb(0x5A, 0x35, 0x12),
    pupil: Some(Rgb(0x1D, 0x0D, 0x04)),
    spin: [Rgb(255, 255, 255), Rgb(176, 112, 42)],
    stripe: None,
    mouth: Rgb(0x7A, 0x1E, 0x2A),
    ear: None,
    tan: None,
    nose: Some(Rgb(0xD9, 0x69, 0x5F)),
    tongue: None,
    cream: Some(Rgb(0xFF, 0xF3, 0xDC)),
    light: None,
    pink: Some(Rgb(0xF2, 0xA7, 0x9B)),
};

pub const COAT_RABBIT: CoatSpec = CoatSpec {
    label: "Grey rabbit",
    fur: Rgb(0x98, 0xA2, 0xAF),
    rim: Rgb(0x78, 0x82, 0x8F),
    eye: Rgb(0xFF, 0xFF, 0xFF),
    lid: Rgb(0x2E, 0x34, 0x3C),
    pupil: Some(Rgb(0x14, 0x17, 0x1B)),
    spin: [Rgb(255, 255, 255), Rgb(92, 101, 112)],
    stripe: None,
    mouth: Rgb(0x7A, 0x1E, 0x2A),
    ear: None,
    tan: None,
    nose: Some(Rgb(0xE0, 0x7C, 0x86)),
    tongue: None,
    cream: None,
    light: Some(Rgb(0xED, 0xEF, 0xF2)),
    pink: Some(Rgb(0xF0, 0xA9, 0xAC)),
};

pub const COLOR_STICKER: Rgb = Rgb(0xFF, 0xFF, 0xFF);
pub const COLOR_AMBER: Rgb = Rgb(0xEA, 0xB7, 0x3C);
pub const COLOR_GREY: Rgb = Rgb(0x55, 0x55, 0x55);
pub const COLOR_INK: Rgb = Rgb(0x1B, 0x1B, 0x1B);
pub const COLOR_ZZZ: Rgb = Rgb(0x26, 0x26, 0x26);
pub const COLOR_TONGUE: Rgb = Rgb(0xF2, 0x87, 0x8C);
pub const COLOR_WHITE: Rgb = Rgb(0xFF, 0xFF, 0xFF);
pub const COLOR_IMPACT_DARK: Rgb = Rgb(0x1E, 0x1E, 0x1E);

#[derive(Debug, Clone, Copy)]
pub struct AnimalDim {
    pub skull: [f64; 3],
    pub thigh: f64,
    pub shin: f64,
    pub upper: f64,
    pub fore: f64,
    pub tail_n: usize,
    pub tail_len: f64,
    pub tail_r0: f64,
    pub tail_r1: f64,
    pub outline: f64,
    pub eye_az: f64,
    pub eye_el: f64,
    pub eye_r: f64,
    pub eye_w: f64,
    pub spin_el: f64,
    pub spin_r: f64,
    pub spoke_l: f64,
    pub spoke_w: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct AnimalBody {
    pub pelvis: [f64; 2],
    pub mid: [f64; 2],
    pub chest: [f64; 2],
    pub neck: [f64; 2],
    pub front: [f64; 2],
    pub back: [[f64; 2]; 2],
    pub paw: f64,
    pub foot: [f64; 3],
}

#[derive(Debug, Clone, Copy)]
pub struct AnimalSpec {
    pub id: AnimalId,
    pub dim: AnimalDim,
    pub head_scale: f64,
    pub head_pull: f64,
    pub render_scale: f64,
    pub body: AnimalBody,
    pub ear_melt: f64,
    pub ear_loose: bool,
    pub word: &'static str,
    pub bubble_offset: f64,
    pub draw_cat_mouth: bool,
}

impl AnimalSpec {
    pub const fn for_animal(id: AnimalId) -> Self {
        match id {
            AnimalId::Cat => CAT_SPEC,
            AnimalId::Dog => DOG_SPEC,
            AnimalId::Pug => PUG_SPEC,
            AnimalId::Dachshund => DACHSHUND_SPEC,
            AnimalId::Hamster => HAMSTER_SPEC,
            AnimalId::Rabbit => RABBIT_SPEC,
        }
    }
}

pub const CAT_SPEC: AnimalSpec = AnimalSpec {
    id: AnimalId::Cat,
    dim: AnimalDim {
        skull: [26.0, 20.0, 21.5],
        thigh: 11.5,
        shin: 11.0,
        upper: 10.5,
        fore: 10.5,
        tail_n: 12,
        tail_len: 52.0,
        tail_r0: 4.5,
        tail_r1: 1.7,
        outline: 3.1,
        eye_az: 0.485,
        eye_el: 0.12,
        eye_r: 5.6,
        eye_w: 1.5,
        spin_el: 0.99,
        spin_r: 7.4,
        spoke_l: 5.4,
        spoke_w: 3.5,
    },
    head_scale: 0.8,
    head_pull: 0.85,
    render_scale: 1.0,
    body: AnimalBody {
        pelvis: [14.8, 19.0],
        mid: [14.4, 19.0],
        chest: [14.6, 16.4],
        neck: [11.2, 12.6],
        front: [7.4, 6.4],
        back: [[8.6, 12.0], [7.2, 9.5]],
        paw: 5.1,
        foot: [4.8, 7.2, 5.4],
    },
    ear_melt: 2.0,
    ear_loose: false,
    word: "MEOW",
    bubble_offset: 0.0,
    draw_cat_mouth: true,
};

pub const DOG_SPEC: AnimalSpec = AnimalSpec {
    id: AnimalId::Dog,
    dim: AnimalDim {
        skull: [25.2, 21.3, 21.0],
        thigh: 11.5,
        shin: 11.0,
        upper: 10.5,
        fore: 10.5,
        tail_n: 12,
        tail_len: 36.0,
        tail_r0: 5.3,
        tail_r1: 3.3,
        outline: 3.1,
        eye_az: 0.44,
        eye_el: 0.24,
        eye_r: 5.3,
        eye_w: 1.5,
        spin_el: 1.14,
        spin_r: 7.0,
        spoke_l: 5.4,
        spoke_w: 3.5,
    },
    head_scale: 0.88,
    head_pull: 0.85,
    render_scale: 1.0,
    body: AnimalBody {
        pelvis: [14.2, 18.4],
        mid: [13.6, 18.4],
        chest: [15.6, 17.4],
        neck: [11.6, 13.4],
        front: [7.4, 6.4],
        back: [[8.6, 12.0], [7.2, 9.5]],
        paw: 5.1,
        foot: [4.8, 7.2, 5.4],
    },
    ear_melt: 3.0,
    ear_loose: true,
    word: "WOOF",
    bubble_offset: 0.0,
    draw_cat_mouth: false,
};

pub const PUG_SPEC: AnimalSpec = AnimalSpec {
    id: AnimalId::Pug,
    dim: AnimalDim {
        skull: [27.0, 20.8, 19.6],
        thigh: 11.5,
        shin: 11.0,
        upper: 10.5,
        fore: 10.5,
        tail_n: 12,
        tail_len: 45.0,
        tail_r0: 5.5,
        tail_r1: 5.0,
        outline: 3.1,
        eye_az: 0.55,
        eye_el: 0.17,
        eye_r: 5.8,
        eye_w: 1.5,
        spin_el: 1.12,
        spin_r: 7.0,
        spoke_l: 5.4,
        spoke_w: 3.5,
    },
    head_scale: 0.95,
    head_pull: 0.85,
    render_scale: 0.95,
    body: AnimalBody {
        pelvis: [14.0, 19.0],
        mid: [14.8, 19.4],
        chest: [17.0, 18.8],
        neck: [13.6, 15.4],
        front: [7.4, 6.4],
        back: [[8.6, 12.0], [7.2, 9.5]],
        paw: 5.1,
        foot: [4.8, 7.2, 5.4],
    },
    ear_melt: 3.0,
    ear_loose: true,
    word: "ARF",
    bubble_offset: 0.0,
    draw_cat_mouth: false,
};

pub const DACHSHUND_SPEC: AnimalSpec = AnimalSpec {
    id: AnimalId::Dachshund,
    dim: AnimalDim {
        skull: [22.2, 19.4, 21.6],
        thigh: 11.5,
        shin: 11.0,
        upper: 10.5,
        fore: 10.5,
        tail_n: 12,
        tail_len: 40.0,
        tail_r0: 4.2,
        tail_r1: 1.9,
        outline: 3.1,
        eye_az: 0.44,
        eye_el: 0.26,
        eye_r: 4.9,
        eye_w: 1.5,
        spin_el: 1.14,
        spin_r: 6.6,
        spoke_l: 5.4,
        spoke_w: 3.5,
    },
    head_scale: 0.8,
    head_pull: 0.85,
    render_scale: 1.0,
    body: AnimalBody {
        pelvis: [12.0, 16.4],
        mid: [11.6, 16.4],
        chest: [13.4, 15.6],
        neck: [10.0, 12.0],
        front: [7.4, 6.4],
        back: [[8.6, 12.0], [7.2, 9.5]],
        paw: 5.1,
        foot: [4.8, 7.2, 5.4],
    },
    ear_melt: 3.0,
    ear_loose: true,
    word: "WOOF",
    bubble_offset: 0.0,
    draw_cat_mouth: false,
};

pub const HAMSTER_SPEC: AnimalSpec = AnimalSpec {
    id: AnimalId::Hamster,
    dim: AnimalDim {
        skull: [24.5, 20.5, 21.0],
        thigh: 9.0,
        shin: 8.5,
        upper: 10.0,
        fore: 10.0,
        tail_n: 12,
        tail_len: 11.5,
        tail_r0: 3.0,
        tail_r1: 2.6,
        outline: 3.1,
        eye_az: 0.45,
        eye_el: 0.16,
        eye_r: 5.7,
        eye_w: 1.5,
        spin_el: 0.92,
        spin_r: 6.6,
        spoke_l: 4.8,
        spoke_w: 3.1,
    },
    head_scale: 0.92,
    head_pull: 1.0,
    render_scale: 0.94,
    body: AnimalBody {
        pelvis: [20.0, 20.5],
        mid: [19.0, 19.0],
        chest: [16.5, 17.0],
        neck: [16.0, 17.5],
        front: [6.4, 5.4],
        back: [[8.0, 10.0], [6.6, 8.0]],
        paw: 4.5,
        foot: [4.2, 6.4, 4.8],
    },
    ear_melt: 3.0,
    ear_loose: true,
    word: "SQUEAK",
    bubble_offset: 0.0,
    draw_cat_mouth: false,
};

pub const RABBIT_SPEC: AnimalSpec = AnimalSpec {
    id: AnimalId::Rabbit,
    dim: AnimalDim {
        skull: [22.5, 20.5, 21.5],
        thigh: 11.0,
        shin: 10.0,
        upper: 10.5,
        fore: 10.5,
        tail_n: 12,
        tail_len: 13.0,
        tail_r0: 5.6,
        tail_r1: 6.0,
        outline: 3.1,
        eye_az: 0.52,
        eye_el: 0.12,
        eye_r: 5.5,
        eye_w: 1.5,
        spin_el: 0.86,
        spin_r: 6.4,
        spoke_l: 4.7,
        spoke_w: 3.0,
    },
    head_scale: 0.84,
    head_pull: 1.0,
    render_scale: 1.0,
    body: AnimalBody {
        pelvis: [18.5, 19.5],
        mid: [19.5, 18.0],
        chest: [13.8, 14.5],
        neck: [11.5, 13.0],
        front: [6.6, 5.4],
        back: [[10.5, 13.0], [8.5, 10.5]],
        paw: 4.6,
        foot: [4.3, 6.8, 4.9],
    },
    ear_melt: 3.0,
    ear_loose: true,
    word: "THUMP",
    bubble_offset: 18.0,
    draw_cat_mouth: false,
};
