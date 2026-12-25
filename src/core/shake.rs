#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShakeKind {
    Hard,
    Soft,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct ShakeReading {
    pub kind: Option<ShakeKind>,
    pub n: usize,
    pub x: f64,
    pub y: f64,
    pub len: f64,
}

#[derive(Debug, Clone, Copy)]
struct Stroke {
    len: f64,
    dur: f64,
    path: f64,
    ux: f64,
    uy: f64,
    t0: f64,
    t: f64,
    mx: f64,
    my: f64,
}

#[derive(Debug, Clone, Copy)]
struct LastPt {
    x: f64,
    y: f64,
}

#[derive(Debug, Clone, Copy)]
struct ActiveStroke {
    px: f64,
    py: f64,
    pt: f64,
    ex: f64,
    ey: f64,
    et: f64,
    path: f64,
    path_e: f64,
}

pub struct ShakeDetector {
    strokes: Vec<Stroke>,
    last: Option<LastPt>,
    cur: Option<ActiveStroke>,
}

const STRAIGHT: f64 = 1.27;
const HARD_STROKES: usize = 4;
const HARD_WITHIN: f64 = 1.0;
const HARD_LEN: f64 = 55.0;
const HARD_SPEED: f64 = 1100.0;
const HARD_EACH: f64 = 420.0;
const HARD_EVEN: f64 = 0.25;

const SOFT_STROKES: usize = 3;
const SOFT_MIN: f64 = 0.45;
const SOFT_WITHIN: f64 = 2.6;
const SOFT_LEN_MIN: f64 = 7.0;
const SOFT_LEN_MAX: f64 = 200.0;
const SOFT_DUR_MIN: f64 = 0.06;
const SOFT_DUR: f64 = 0.36;
const SOFT_SPEED_MIN: f64 = 40.0;
const SOFT_SPEED_MAX: f64 = 1100.0;
const SOFT_EVEN: f64 = 0.3;
const SOFT_GROW: f64 = 1.5;

impl Default for ShakeDetector {
    fn default() -> Self {
        Self::new()
    }
}

impl ShakeDetector {
    pub fn new() -> Self {
        Self {
            strokes: Vec::with_capacity(25),
            last: None,
            cur: None,
        }
    }

    pub fn reset(&mut self) {
        self.strokes.clear();
        self.last = None;
        self.cur = None;
    }

    pub fn add(&mut self, x: f64, y: f64, t_ms: f64) -> bool {
        let Some(prev) = self.last else {
            self.last = Some(LastPt { x, y });
            self.cur = Some(ActiveStroke {
                px: x,
                py: y,
                pt: t_ms,
                ex: x,
                ey: y,
                et: t_ms,
                path: 0.0,
                path_e: 0.0,
            });
            return false;
        };
        let step = (x - prev.x).hypot(y - prev.y);
        let cur = self.cur.as_mut().unwrap();
        if step < 2.5 {
            if (cur.ex - cur.px).hypot(cur.ey - cur.py) < 4.0 {
                cur.pt = t_ms;
            }
            return false;
        }
        self.last = Some(LastPt { x, y });
        cur.path += step;
        let dx = cur.ex - cur.px;
        let dy = cur.ey - cur.py;
        let span = dx.hypot(dy);
        if span < 4.0 {
            cur.ex = x;
            cur.ey = y;
            cur.et = t_ms;
            cur.path_e = cur.path;
            return false;
        }
        let proj = ((x - cur.ex) * dx + (y - cur.ey) * dy) / span;
        if proj >= 0.0 {
            cur.ex = x;
            cur.ey = y;
            cur.et = t_ms;
            cur.path_e = cur.path;
            return false;
        }
        if -proj < 5.0_f64.max(0.1 * span) {
            return false;
        }
        self.strokes.push(Stroke {
            len: span,
            dur: ((cur.et - cur.pt) / 1000.0).max(0.004),
            path: cur.path_e,
            ux: dx / span,
            uy: dy / span,
            t0: cur.pt,
            t: cur.et,
            mx: (cur.ex + cur.px) * 0.5,
            my: (cur.ey + cur.py) * 0.5,
        });
        if self.strokes.len() > 24 {
            self.strokes.remove(0);
        }
        let seg = (x - cur.ex).hypot(y - cur.ey);
        *cur = ActiveStroke {
            px: cur.ex,
            py: cur.ey,
            pt: cur.et,
            ex: x,
            ey: y,
            et: t_ms,
            path: seg,
            path_e: seg,
        };
        true
    }

    fn chain(&self, min_len: f64, max_dur: f64) -> Vec<Stroke> {
        let mut out: Vec<Stroke> = Vec::new();
        for &s in self.strokes.iter().rev() {
            let straight_limit = STRAIGHT + (if s.len < 32.0 { 4.5 } else { 1.5 }) / s.len;
            if s.len < min_len || s.dur > max_dur || s.path / s.len > straight_limit {
                break;
            }
            if let Some(prev) = out.last() {
                if s.ux * prev.ux + s.uy * prev.uy > -0.78 || prev.t0 - s.t > 60.0 {
                    break;
                }
            }
            out.push(s);
        }
        out
    }

    pub fn read(&self, now_ms: f64) -> ShakeReading {
        let ch = self.chain(SOFT_LEN_MIN, 0.6);
        let active = if !ch.is_empty() && now_ms - ch[0].t < 420.0 {
            ch
        } else {
            Vec::new()
        };
        let mut res = ShakeReading {
            kind: None,
            n: active.len(),
            x: 0.0,
            y: 0.0,
            len: 0.0,
        };
        if active.is_empty() {
            return res;
        }
        let top2 = &active[..active.len().min(2)];
        for s in top2 {
            res.x += s.mx / top2.len() as f64;
            res.y += s.my / top2.len() as f64;
            res.len = res.len.max(s.len);
        }
        let sum_len = |slice: &[Stroke]| -> f64 { slice.iter().map(|s| s.len).sum() };
        let sum_dur = |slice: &[Stroke]| -> f64 { slice.iter().map(|s| s.dur).sum() };
        let evenness = |slice: &[Stroke]| -> f64 {
            let mn = slice.iter().map(|s| s.len).fold(f64::INFINITY, f64::min);
            let mx = slice.iter().map(|s| s.len).fold(0.0_f64, f64::max);
            if mx > 0.0 { mn / mx } else { 0.0 }
        };

        if active.len() >= HARD_STROKES {
            let sl = &active[..HARD_STROKES];
            let slen = sum_len(sl);
            let sdur = sum_dur(sl);
            if sdur <= HARD_WITHIN
                && slen / sl.len() as f64 >= HARD_LEN
                && slen / sdur >= HARD_SPEED
                && sl.iter().all(|s| s.len / s.dur >= HARD_EACH)
                && evenness(sl) >= HARD_EVEN
            {
                res.kind = Some(ShakeKind::Hard);
                return res;
            }
        }

        // Prefix filter check matching JS: wq.length === kA.slice(0,wq.length).length && wq[last] === kA[wq.length-1]
        let mut soft_n = 0usize;
        let mut prefix_ok = true;
        for (idx, s) in active.iter().enumerate() {
            let ok = now_ms - s.t0 < SOFT_WITHIN * 1000.0
                && s.len <= SOFT_LEN_MAX
                && s.dur >= SOFT_DUR_MIN;
            if ok {
                if idx != soft_n {
                    prefix_ok = false;
                }
                soft_n += 1;
            }
        }
        if prefix_ok && soft_n >= SOFT_STROKES {
            let wq = &active[..soft_n];
            let slen = sum_len(wq);
            let sdur = sum_dur(wq);
            let rate = |sl: &[Stroke]| sum_len(sl) / sum_dur(sl);
            let r_first = &wq[..SOFT_STROKES];
            let drift = (r_first[0].mx - r_first[r_first.len() - 1].mx)
                .hypot(r_first[0].my - r_first[r_first.len() - 1].my);
            let cur = self.cur.unwrap();
            let cur_dur = ((cur.et - cur.pt) / 1000.0).max(0.03);
            let cur_len = (cur.ex - cur.px).hypot(cur.ey - cur.py);
            let growing = (wq.len() > 2 && rate(&wq[..2]) > SOFT_GROW * rate(&wq[2..]))
                || (cur_len > 0.6 * wq[0].len && cur_len / cur_dur > SOFT_GROW * 1.25 * slen / sdur);
            if (now_ms - wq[soft_n - 1].t0) / 1000.0 >= SOFT_MIN
                && sdur / soft_n as f64 <= SOFT_DUR
                && slen / sdur >= SOFT_SPEED_MIN
                && slen / sdur < SOFT_SPEED_MAX
                && rate(&wq[..2]) < SOFT_SPEED_MAX
                && evenness(r_first) >= SOFT_EVEN
                && drift < 1.1 * slen / soft_n as f64
                && !growing
            {
                res.kind = Some(ShakeKind::Soft);
            }
        }
        res
    }
}
