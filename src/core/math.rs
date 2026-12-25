use std::f64::consts::PI;

pub const TAU: f64 = PI * 2.0;
pub const DEG: f64 = PI / 180.0;
pub const ELEVATION_DEG: f64 = 22.0;
pub const ELEVATION: f64 = ELEVATION_DEG * DEG;
pub const SIN_E: f64 = 0.374_606_593_415_912; // sin(22 deg)
pub const COS_E: f64 = 0.927_183_854_566_787_4; // cos(22 deg)

#[inline]
pub fn sin_e() -> f64 {
    ELEVATION.sin()
}

#[inline]
pub fn cos_e() -> f64 {
    ELEVATION.cos()
}

#[inline]
pub fn clamp(x: f64, lo: f64, hi: f64) -> f64 {
    if x < lo {
        lo
    } else if x > hi {
        hi
    } else {
        x
    }
}

#[inline]
pub fn lerp(a: f64, b: f64, t: f64) -> f64 {
    a + (b - a) * t
}

#[inline]
pub fn smoothstep(edge0: f64, edge1: f64, x: f64) -> f64 {
    let t = clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

#[inline]
pub fn frac(x: f64) -> f64 {
    x - x.floor()
}

#[inline]
pub fn wrap_angle(a: f64) -> f64 {
    a.sin().atan2(a.cos())
}

#[inline]
pub fn sin_tau(x: f64) -> f64 {
    (x * TAU).sin()
}

#[inline]
pub fn cos_tau(x: f64) -> f64 {
    (x * TAU).cos()
}

#[inline]
pub fn bump(t: f64, center: f64, half_w: f64) -> f64 {
    let d = (t - center).abs() / half_w;
    if d >= 1.0 {
        0.0
    } else {
        (1.0 + (d * PI).cos()) * 0.5
    }
}

#[inline]
pub fn win(t: f64, start: f64, end: f64, edge: f64) -> f64 {
    smoothstep(start, start + edge, t) * (1.0 - smoothstep(end - edge, end, t))
}

#[inline]
pub fn soft_clamp(x: f64, max_val: f64) -> f64 {
    max_val * (x / max_val).tanh()
}

#[inline]
pub fn sign_nonzero(x: f64) -> f64 {
    if x > 0.0 {
        1.0
    } else if x < 0.0 {
        -1.0
    } else {
        0.0
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Vec2 {
    pub x: f64,
    pub y: f64,
}

impl Vec2 {
    #[inline]
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    #[inline]
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    #[inline]
    pub fn add(self, other: Self) -> Self {
        Self::new(self.x + other.x, self.y + other.y, self.z + other.z)
    }

    #[inline]
    pub fn add_scaled(self, other: Self, s: f64) -> Self {
        Self::new(
            self.x + other.x * s,
            self.y + other.y * s,
            self.z + other.z * s,
        )
    }

    #[inline]
    pub fn sub(self, other: Self) -> Self {
        Self::new(self.x - other.x, self.y - other.y, self.z - other.z)
    }

    #[inline]
    pub fn dot(self, other: Self) -> f64 {
        self.x * other.x + self.y * other.y + self.z * other.z
    }

    #[inline]
    pub fn len(self) -> f64 {
        (self.x * self.x + self.y * self.y + self.z * self.z).sqrt()
    }

    #[inline]
    pub fn normalize(self, fallback: Self) -> Self {
        let l = self.len();
        if l > 1e-6 {
            Self::new(self.x / l, self.y / l, self.z / l)
        } else {
            fallback
        }
    }

    #[inline]
    pub fn lerp(self, other: Self, t: f64) -> Self {
        Self::new(
            lerp(self.x, other.x, t),
            lerp(self.y, other.y, t),
            lerp(self.z, other.z, t),
        )
    }

    #[inline]
    pub fn cross(self, other: Self) -> Self {
        Self::new(
            self.y * other.z - self.z * other.y,
            self.z * other.x - self.x * other.z,
            self.x * other.y - self.y * other.x,
        )
    }

    #[inline]
    pub fn bez3(a: Self, b: Self, c: Self, t: f64) -> Self {
        let omt = 1.0 - t;
        let w0 = omt * omt;
        let w1 = 2.0 * omt * t;
        let w2 = t * t;
        Self::new(
            a.x * w0 + b.x * w1 + c.x * w2,
            a.y * w0 + b.y * w1 + c.y * w2,
            a.z * w0 + b.z * w1 + c.z * w2,
        )
    }

    #[inline]
    pub fn rot_axis(self, axis: Self, angle: f64) -> Self {
        let c = angle.cos();
        let s = angle.sin();
        let d = self.dot(axis) * (1.0 - c);
        let cr = axis.cross(self);
        Self::new(
            self.x * c + cr.x * s + axis.x * d,
            self.y * c + cr.y * s + axis.y * d,
            self.z * c + cr.z * s + axis.z * d,
        )
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Proj2 {
    pub x: f64,
    pub y: f64,
    pub depth: f64,
}

#[inline]
pub fn project(v: Vec3) -> Proj2 {
    let se = sin_e();
    let ce = cos_e();
    Proj2 {
        x: v.x,
        y: v.z * se - v.y * ce,
        depth: v.z * ce + v.y * se,
    }
}
