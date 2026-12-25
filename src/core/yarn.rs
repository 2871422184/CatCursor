use super::math::{clamp, cos_e, sin_e};

#[derive(Debug, Clone, Copy, Default)]
pub struct TailNode {
    pub x: f64,
    pub z: f64,
}

#[derive(Debug, Clone)]
pub struct YarnBall {
    pub x: f64,
    pub z: f64,
    pub y: f64,
    pub vx: f64,
    pub vz: f64,
    pub vy: f64,
    pub r: f64,
    pub tail: Vec<TailNode>,
    pub m: [f64; 9],
}

#[derive(Debug, Clone, Copy)]
pub struct YarnBox {
    pub x0: f64,
    pub x1: f64,
    pub z0: f64,
    pub z1: f64,
}

pub struct YarnSim {
    pub b: YarnBall,
    pub bounds_box: YarnBox,
    initialized: bool,
    pub strands: Vec<Vec<[f64; 3]>>,
}

impl Default for YarnSim {
    fn default() -> Self {
        Self::new()
    }
}

impl YarnSim {
    pub fn new() -> Self {
        let mut strands = Vec::new();
        for axis in 0..3 {
            for sign in [1.0_f64, -1.0_f64] {
                for u_idx in -2..=2 {
                    let m = (axis + 1) % 3;
                    let d = u_idx as f64 * 0.27;
                    let u = (1.0 - d * d).sqrt();
                    let mut pts = Vec::new();
                    for f in -9..=9 {
                        let v = (f as f64 / 9.0) * 0.86;
                        let mut p = [0.0; 3];
                        p[m] = d;
                        p[axis] = sign * u * v.cos();
                        p[3 - axis - m] = u * v.sin();
                        if p[axis].abs() >= p[m].abs().max(p[3 - axis - m].abs()) - 0.03 {
                            pts.push(p);
                        }
                    }
                    if pts.len() > 1 {
                        strands.push(pts);
                    }
                }
            }
        }
        Self {
            b: YarnBall {
                x: 0.0,
                z: 0.0,
                y: 0.0,
                vx: 0.0,
                vz: 0.0,
                vy: 0.0,
                r: 20.0,
                tail: Vec::new(),
                m: [0.8, 0.36, 0.48, -0.6, 0.48, 0.64, 0.0, -0.8, 0.6],
            },
            bounds_box: YarnBox {
                x0: 0.0,
                x1: 1.0,
                z0: 0.0,
                z1: 1.0,
            },
            initialized: false,
            strands,
        }
    }

    pub fn set_bounds(&mut self, x: f64, w: f64, y: f64, h: f64, scale: f64, reset: bool) {
        let va = sin_e();
        self.b.r = 17.0 * scale;
        if reset {
            self.initialized = false;
            self.b.tail.clear();
            self.b.vx = 0.0;
            self.b.vz = 0.0;
            self.b.vy = 0.0;
            self.b.y = 0.0;
        }
        let k = self.b.r + 8.0;
        self.bounds_box.x0 = x + k;
        self.bounds_box.x1 = (x + w - k - self.b.r * 0.4).max(self.bounds_box.x0);
        self.bounds_box.z0 = (y + k * 1.2) / va;
        self.bounds_box.z1 = ((h - self.b.r * 0.6) / va).max(self.bounds_box.z0);
        if !self.initialized {
            self.initialized = true;
            self.b.x = x + w * if w < 560.0 { 0.8 } else { 0.74 };
            self.b.z = (y + (h - y) * if w < 560.0 { 0.88 } else { 0.78 }) / va;
            for f in 0..15 {
                let ff = f as f64;
                self.b.tail.push(TailNode {
                    x: self.b.x + self.b.r * 0.2 + ff * self.b.r * 0.2,
                    z: self.b.z + self.b.r * 0.5 + (ff * 0.62).sin() * self.b.r * 0.42,
                });
            }
        }
        self.b.x = clamp(self.b.x, self.bounds_box.x0, self.bounds_box.x1);
        self.b.z = clamp(self.b.z, self.bounds_box.z0, self.bounds_box.z1);
    }

    pub fn place_at_screen(&mut self, x: f64, y: f64) {
        let va = sin_e();
        let ce = cos_e();
        self.b.x = x;
        self.b.z = (y + self.b.r * ce) / va;
        for (i, t) in self.b.tail.iter_mut().enumerate() {
            let fi = i as f64;
            t.x = x + fi * self.b.r * 0.2;
            t.z = self.b.z + (fi * 0.62).sin() * self.b.r * 0.42;
        }
    }

    fn roll(&mut self, dx: f64, dz: f64) {
        let dist = dx.hypot(dz);
        if dist < 1e-4 {
            return;
        }
        let ang = dist / self.b.r;
        let ax = dz / dist;
        let az = -dx / dist;
        let c = ang.cos();
        let s = ang.sin();
        let v = 1.0 - c;
        let rot = [
            v * ax * ax + c,
            -s * az,
            v * ax * az,
            s * az,
            c,
            -s * ax,
            v * ax * az,
            s * ax,
            v * az * az + c,
        ];
        let old = self.b.m;
        let mut out = [0.0; 9];
        for r in 0..3 {
            for col in 0..3 {
                out[r * 3 + col] =
                    rot[r * 3] * old[col] + rot[r * 3 + 1] * old[3 + col] + rot[r * 3 + 2] * old[6 + col];
            }
        }
        self.b.m = out;
    }

    pub fn carry(&mut self, nx: f64, nz: f64, dt: f64) {
        let dx = nx - self.b.x;
        let dz = nz - self.b.z;
        let u = 1.0 - (-dt / 0.06).exp();
        let inv_dt = 1.0 / dt.max(0.004);
        self.b.x = nx;
        self.b.z = nz;
        self.b.y = 0.0;
        self.b.vy = 0.0;
        self.roll(dx, dz);
        self.b.vx += (dx * inv_dt - self.b.vx) * u;
        self.b.vz += (dz * inv_dt - self.b.vz) * u;
    }

    pub fn release_clamp_speed(&mut self) {
        let speed = self.b.vx.hypot(self.b.vz);
        let factor = if speed < 60.0 {
            0.0
        } else {
            (1100.0 / speed).min(1.0)
        };
        self.b.vx *= factor;
        self.b.vz *= factor;
    }

    pub fn step(&mut self, dt: f64, held: bool) {
        let speed = if held {
            0.0
        } else {
            self.b.vx.hypot(self.b.vz)
        };
        let pull = 1.0 - (-dt / 0.09).exp();
        if !held {
            let ex = if self.b.x < self.bounds_box.x0 {
                self.bounds_box.x0 - self.b.x
            } else if self.b.x > self.bounds_box.x1 {
                self.bounds_box.x1 - self.b.x
            } else {
                0.0
            };
            if ex != 0.0 {
                self.b.x += if ex.abs() < 0.5 { ex } else { ex * pull };
                self.b.vx = 0.0;
            }
            let ez = if self.b.z < self.bounds_box.z0 {
                self.bounds_box.z0 - self.b.z
            } else if self.b.z > self.bounds_box.z1 {
                self.bounds_box.z1 - self.b.z
            } else {
                0.0
            };
            if ez != 0.0 {
                self.b.z += if ez.abs() < 0.5 { ez } else { ez * pull };
                self.b.vz = 0.0;
            }
        }
        if speed > 0.0 {
            let new_speed = (speed * (-1.05 * dt).exp() - 46.0 * dt).max(0.0);
            let scale = new_speed / speed;
            self.b.vx *= scale;
            self.b.vz *= scale;
            let dx = self.b.vx * dt;
            let dz = self.b.vz * dt;
            self.b.x += dx;
            self.b.z += dz;
            self.roll(dx, dz);
            if self.b.x < self.bounds_box.x0 && self.b.vx < 0.0 {
                self.b.x = self.bounds_box.x0;
                self.b.vx = self.b.vx.abs() * 0.72;
            }
            if self.b.x > self.bounds_box.x1 && self.b.vx > 0.0 {
                self.b.x = self.bounds_box.x1;
                self.b.vx = -self.b.vx.abs() * 0.72;
            }
            if self.b.z < self.bounds_box.z0 && self.b.vz < 0.0 {
                self.b.z = self.bounds_box.z0;
                self.b.vz = self.b.vz.abs() * 0.72;
            }
            if self.b.z > self.bounds_box.z1 && self.b.vz > 0.0 {
                self.b.z = self.bounds_box.z1;
                self.b.vz = -self.b.vz.abs() * 0.72;
            }
        }
        if self.b.y > 0.0 || self.b.vy > 0.0 {
            self.b.vy -= 1500.0 * dt;
            self.b.y += self.b.vy * dt;
            if self.b.y <= 0.0 {
                self.b.y = 0.0;
                self.b.vy = if self.b.vy < -90.0 {
                    -self.b.vy * 0.42
                } else {
                    0.0
                };
            }
        }
        let mut px = self.b.x;
        let mut pz = self.b.z;
        let mut seg = self.b.r * 0.55;
        for (i, node) in self.b.tail.iter_mut().enumerate() {
            let dx = node.x - px;
            let dz = node.z - pz;
            let dist = dx.hypot(dz);
            let dist = if dist == 0.0 { 1.0 } else { dist };
            if dist > seg {
                let nx = dx / dist;
                let nz = dz / dist;
                let wiggle = (dist - seg).min(seg) * 0.5 * (i as f64 * 0.75).sin();
                node.x = px + nx * seg - nz * wiggle;
                node.z = pz + nz * seg + nx * wiggle;
            }
            px = node.x;
            pz = node.z;
            seg = self.b.r * 0.24;
        }
    }

    pub fn center(&self) -> (f64, f64) {
        (self.b.x, self.b.z * sin_e() - (self.b.y + self.b.r) * cos_e())
    }
}
