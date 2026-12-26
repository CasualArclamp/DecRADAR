//! Focus of the objects that move in a spotlight image.
//!
//! The image processor expects ground that does not move. An object with a radial speed `a` is
//! then at a wrong place, and it is smeared: its range changes by `a t`, and a speed `b` across
//! the line of sight bends its phase. On land, buildings are as strong as vehicles. So this step
//! uses the difference of two parts of the antenna, which pass the same point one after the other:
//! fixed ground is equal in both, and only objects that move stay. The step removes the motion of
//! one mover from this difference, tries values near `a` and values of `b`, and keeps the sharpest
//! result. The strong pixels are the object. They go back through the same steps to samples, which
//! the image subtracts.

use super::{Gates, hamming, share};
use crate::dsp::C32;
use crate::world::RE;
use rustfft::{Fft, FftPlanner};
use std::f64::consts::TAU;
use std::sync::Arc;

/// Half of the largest object, metres.
const HALF: f64 = 150.0;
/// Squares that find the parts of one object, metres.
const CELL: f64 = 6.0;
/// The difference of the channels must have at least this part of the signal.
const BLIND: f32 = 0.2;

/// The samples around some movers: the difference of the channels, for a place that the radar passes.
/// Pulse p sees the place at the angle `(m / 2 - p) dphi` from the middle.
pub struct Patch {
    pub lambda: f64,
    /// Points of the azimuth FFT, a power of two.
    pub n: usize,
    pub m: usize,
    pub dphi: f64,
    /// Distance between two lines of the image across the line of sight, metres.
    pub dv: f64,
    pub g: Gates,
    /// Place of the patch, its slant range, and the cosine of the depression angle.
    pub centre: (f64, f64),
    pub rc: f64,
    pub cos: f64,
    pub look: (f64, f64),
    pub along: (f64, f64),
    /// Distance on the ground in the middle of the aperture, and the speed of the aircraft.
    pub d: f64,
    pub v: f64,
    pub time: f64,
    pub res: f64,
    /// Phase between the channels for each m/s, and the radial speed that the samples do not have.
    pub lag: f64,
    pub base: f64,
    /// Power of ground with a sigma zero of 1 in one line of the image, for a window of 1.
    pub unit: f64,
    /// The patch comes from a strip. Its middle is where the Doppler is zero, so the range does not
    /// change with the radial speed, and gates in front of and behind the place have a bend.
    pub strip: bool,
    /// All pulses of a gate, and then the next gate.
    pub diff: Vec<C32>,
}

impl Patch {
    /// FFT bin of a pulse. The first pulse has the largest angle.
    pub fn column(&self, p: usize) -> usize {
        (self.n + self.m / 2 - p) % self.n
    }
    fn differ(&self, away: f64) -> C32 {
        differ(self.lag, self.base + away)
    }
}

/// Part of an echo in the difference of the channels, for a radial speed.
pub fn differ(lag: f64, away: f64) -> C32 {
    C32::new(1.0, 0.0) - C32::from_polar(1.0, (-lag * away) as f32)
}

/// A mover to find: its place in the middle of the aperture, its radial speed and its error.
#[derive(Clone, Copy)]
pub struct Want {
    pub id: u32,
    pub at: (f64, f64),
    pub away: f64,
    pub sigma: f64,
}

/// A mover in focus.
pub struct Object {
    pub at: (f64, f64),
    pub away: f64,
    /// Its power: gate, line across the line of sight from the middle, and power.
    pub power: Vec<(usize, i32, f32)>,
    /// Its echo in the samples of the image and in the difference of the channels: pulse after
    /// pulse, for the gates from `first`.
    pub first: usize,
    pub gates: usize,
    pub echo: Vec<C32>,
    pub part: Vec<C32>,
}

/// Work on all movers of the list. A strong mover can cover a weak one, so try again after its echo
/// is gone. Returns the movers in focus and their places. `one` gives the place and the speed.
/// `done`: the movers that are in focus already.
pub fn all(list: &[Want], mut done: Vec<((f64, f64), f64)>, mut one: impl FnMut(&Want) -> Option<((f64, f64), f64)>) -> Vec<(u32, (f64, f64))> {
    let mut out = vec![];
    let mut left = list.to_vec();
    for _ in 0..3 {
        let n = left.len();
        left.retain(|m| {
            // A long object gives more than one mover.
            if done.iter().any(|(q, a)| (q.0 - m.at.0).hypot(q.1 - m.at.1) < HALF && (a - m.away).abs() < 0.4) {
                out.push((m.id, m.at));
            } else if let Some((at, a)) = one(m) {
                done.push((at, a));
                out.push((m.id, at));
            } else {
                return true;
            }
            false
        });
        if left.is_empty() || left.len() == n {
            break;
        }
    }
    out
}

/// What the movers of a spotlight image give.
pub struct Fixed {
    /// Echo of the movers in the samples of the image. The image subtracts it.
    pub echo: Vec<C32>,
    /// Power of the movers in focus, for each gate and column.
    pub moved: Vec<f32>,
    /// The movers in focus, and their places in the middle of the aperture.
    pub at: Vec<(u32, (f64, f64))>,
}

/// Put all movers of a spotlight image in focus. `width`: columns of the image.
pub fn spot(mut s: Patch, width: usize, list: &[Want]) -> Fixed {
    let mut out = Fixed { echo: vec![C32::default(); s.diff.len()], moved: vec![0.0; s.g.n * width], at: vec![] };
    out.at = all(list, vec![], |m| {
        let o = one(&s, m)?;
        for p in 0..s.m {
            let at = s.column(p);
            for g in 0..o.gates {
                let (i, k) = ((o.first + g) * s.n + at, p * o.gates + g);
                s.diff[i] -= o.part[k];
                out.echo[i] += o.echo[k];
            }
        }
        for (g, j, p) in &o.power {
            // A column is two lines wide.
            let c = (j + width as i32).div_euclid(2);
            if (0..width as i32).contains(&c) {
                out.moved[g * width + c as usize] += p / 2.0;
            }
        }
        Some((o.at, o.away))
    });
    out
}

/// A part of a strip: the difference of the channels, pulse after pulse, and what the focus needs.
pub struct Part {
    pub lambda: f64,
    pub g: Gates,
    pub dx: f64,
    pub px: f64,
    pub band: f64,
    pub y0: f64,
    pub x0: f64,
    pub look: (f64, f64),
    pub alt: f64,
    pub v: f64,
    pub res: f64,
    pub lag: f64,
    /// Index of the first pulse.
    pub first: i64,
    pub diff: Vec<Arc<Vec<C32>>>,
    /// Movers in focus before: the place in the image without a correction, and the speed.
    pub done: Vec<((f64, f64), f64)>,
}

/// A mover for the strip.
#[derive(Clone, Copy)]
pub struct Pass {
    pub id: u32,
    /// The pulse at which its Doppler is zero, and its slant range and distance on the ground then.
    pub pulse: i64,
    pub r: f64,
    pub d: f64,
    /// Its true distance along the flight from the place at which the image shows it.
    pub ahead: f64,
    pub away: f64,
    pub sigma: f64,
}

/// A mover of a strip in focus: how to correct the samples and the columns.
pub struct Moved {
    /// First pulse and first gate of the echo, and its number of gates.
    pub pulse: i64,
    pub gate: usize,
    pub gates: usize,
    pub echo: Vec<C32>,
    pub part: Vec<C32>,
    /// Column, gate, and power to add there.
    pub power: Vec<(i64, usize, f32)>,
}

pub struct Strip {
    pub moved: Vec<Moved>,
    pub at: Vec<(u32, (f64, f64))>,
    pub done: Vec<((f64, f64), f64)>,
}

impl Part {
    /// Half of the aperture at a range, in pulses.
    pub fn half(lambda: f64, band: f64, dx: f64, r: f64) -> i64 {
        (lambda * r * band / 4.0 / dx).ceil() as i64
    }
    /// The slant range at which the radar passes the object: the image has it there.
    fn pass(p: &Pass) -> f64 {
        (p.r * p.r - p.ahead * p.ahead).max(1.0).sqrt()
    }
    /// The samples around a mover, without the change of range of a fixed place.
    fn patch(&self, p: &Pass, gates: (usize, usize), planner: &mut FftPlanner<f32>) -> Patch {
        let m = 2 * Self::half(self.lambda, self.band, self.dx, p.r) as usize;
        let n = (m * 5 / 4).next_power_of_two();
        let all = gates.1 - gates.0;
        let nr = (all + 16).next_power_of_two();
        let (fwd, inv) = (planner.plan_fft_forward(nr), planner.plan_fft_inverse(nr));
        let from = (p.pulse - m as i64 / 2 - self.first) as usize;
        let mut rows = vec![C32::default(); nr * m];
        share(&mut rows, nr, |first, part| {
            let mut scratch = vec![C32::default(); fwd.get_inplace_scratch_len().max(inv.get_inplace_scratch_len())];
            for (i, row) in part.chunks_mut(nr).enumerate() {
                row[..all].copy_from_slice(&self.diff[from + first + i][gates.0..gates.1]);
                fwd.process_with_scratch(row, &mut scratch);
                nearer(row, self.farther(p, m, first + i), self.g.dr, self.lambda, 1.0 / nr as f32);
                inv.process_with_scratch(row, &mut scratch);
            }
        });
        let mut g = self.g.clone();
        g.r0 += gates.0 as f64 * g.dr;
        g.n = all;
        let mut patch = Patch {
            lambda: self.lambda,
            n,
            m,
            dphi: self.dx / p.d,
            dv: self.lambda * p.r / (2.0 * self.dx * n as f64),
            g,
            centre: self.image(p),
            rc: p.r,
            cos: p.d / p.r,
            look: self.look,
            along: (0.0, 1.0),
            d: p.d,
            v: self.v,
            time: m as f64 * self.dx / self.v,
            res: self.res,
            lag: self.lag,
            base: p.away,
            unit: self.dx,
            strip: true,
            diff: vec![C32::default(); n * all],
        };
        for (i, row) in rows.chunks(nr).enumerate() {
            let c = patch.column(i);
            for (g, v) in row[..all].iter().enumerate() {
                patch.diff[g * n + c] = *v;
            }
        }
        patch
    }
    /// The place at which the image shows the mover without a correction.
    fn image(&self, p: &Pass) -> (f64, f64) {
        (self.x0 + self.look.0 * p.d, self.y0 + p.pulse as f64 * self.dx)
    }
    /// The change of range of a fixed place at a pulse of the patch.
    fn farther(&self, p: &Pass, m: usize, i: usize) -> f64 {
        p.r.hypot((m as f64 / 2.0 - i as f64) * self.dx) - p.r
    }
    /// The true place on a flat ground, which is how the image is drawn.
    fn true_place(&self, p: &Pass, at: (f64, f64)) -> (f64, f64) {
        let up = (at.0 - self.x0) * self.look.0 - p.d;
        let r = Self::pass(p) + up * p.d / p.r;
        let mut d = p.d;
        for _ in 0..4 {
            d = (r * r - (self.alt + d * d / (2.0 * RE)).powi(2)).max(1.0).sqrt();
        }
        (self.x0 + self.look.0 * d, at.1 + p.ahead)
    }
}

/// Put movers of a strip in focus.
pub fn strip(mut s: Part, list: &[Pass]) -> Strip {
    let planner = &mut FftPlanner::<f32>::new();
    let mut out = Strip { moved: vec![], at: vec![], done: vec![] };
    let want: Vec<Want> = list.iter().map(|p| Want { id: p.id, at: s.image(p), away: p.away, sigma: p.sigma }).collect();
    let find = |id: u32| list.iter().find(|p| p.id == id);
    let before = std::mem::take(&mut s.done);
    let at = all(&want, before, |w| {
        let p = find(w.id)?;
        let reach = (HALF + 60.0) * p.d / p.r / s.g.dr + 8.0;
        let mid = s.g.pos(p.r);
        let gates = ((mid - reach).max(0.0) as usize, ((mid + reach).max(0.0) as usize).min(s.g.n));
        if gates.1 < gates.0 + 16 {
            return None;
        }
        let patch = s.patch(p, gates, planner);
        let m = patch.m;
        let o = one(&patch, w)?;
        // Back to the samples of the strip, with the change of range.
        let all = o.gates;
        let nr = (all + 16).next_power_of_two();
        let (fwd, inv) = (planner.plan_fft_forward(nr), planner.plan_fft_inverse(nr));
        let back = |x: &[C32]| {
            let mut v = vec![C32::default(); nr * m];
            share(&mut v, nr, |first, part| {
                let mut scratch = vec![C32::default(); fwd.get_inplace_scratch_len().max(inv.get_inplace_scratch_len())];
                for (i, row) in part.chunks_mut(nr).enumerate() {
                    let k = first + i;
                    row[..all].copy_from_slice(&x[k * all..(k + 1) * all]);
                    fwd.process_with_scratch(row, &mut scratch);
                    nearer(row, -s.farther(p, m, k), s.g.dr, s.lambda, 1.0 / nr as f32);
                    inv.process_with_scratch(row, &mut scratch);
                }
            });
            v.chunks(nr).flat_map(|r| r[..all].iter().copied()).collect::<Vec<C32>>()
        };
        let (echo, part) = (back(&o.echo), back(&o.part));
        let (pulse, gate) = (p.pulse - m as i64 / 2, gates.0 + o.first);
        for (i, row) in part.chunks(all).enumerate() {
            let line = Arc::make_mut(&mut s.diff[(pulse - s.first) as usize + i]);
            line[gate..gate + all].iter_mut().zip(row).for_each(|(v, e)| *v -= e);
        }
        let near = (Part::pass(p) - p.r) / s.g.dr;
        let y = p.pulse as f64 * s.dx + p.ahead;
        let power = o
            .power
            .iter()
            .filter_map(|(g, j, v)| {
                let g = (gates.0 + g) as f64 + near;
                let c = ((y + f64::from(*j) * patch.dv) / s.px).floor() as i64;
                (g > 0.0 && g < s.g.n as f64 - 1.0).then_some((c, g.round() as usize, v * (patch.dv / s.px) as f32))
            })
            .collect();
        out.moved.push(Moved { pulse, gate, gates: all, echo, part, power });
        out.done.push((o.at, o.away));
        Some((o.at, o.away))
    });
    out.at = at.into_iter().filter_map(|(id, at)| Some((id, s.true_place(find(id)?, at)))).collect();
    out
}

struct Work<'a> {
    s: &'a Patch,
    lambda: f64,
    /// Time from the middle of the aperture and the angle, for each pulse.
    pulses: Vec<(f64, f64)>,
    /// Range spectrum, pulse after pulse.
    spec: Vec<C32>,
    nr: usize,
    /// First gate of the spectrum.
    first: usize,
    back: Arc<dyn Fft<f32>>,
    azimuth: Arc<dyn Fft<f32>>,
    window: Vec<f32>,
}

/// Move a range spectrum nearer by `d` metres, correct the phase for it, and multiply it with `k`.
fn nearer(row: &mut [C32], d: f64, dr: f64, lambda: f64, k: f32) {
    let n = row.len();
    let (step, phase) = (TAU * d / dr / n as f64, 2.0 * TAU / lambda * d);
    for (j, v) in row.iter_mut().enumerate() {
        let f = if j < n / 2 { j as f64 } else { j as f64 - n as f64 };
        *v *= C32::from_polar(k, ((phase + step * f) % TAU) as f32);
    }
}

impl Work<'_> {
    /// Range lines of all pulses without the radial motion `a`: pulse after pulse.
    fn still(&self, a: f64) -> Vec<C32> {
        let mut x = self.spec.clone();
        share(&mut x, self.nr, |first, part| {
            let mut scratch = vec![C32::default(); self.back.get_inplace_scratch_len()];
            for (i, row) in part.chunks_mut(self.nr).enumerate() {
                self.shift(row, self.pulses[first + i].0 * a, 1.0);
                self.back.process_with_scratch(row, &mut scratch);
            }
        });
        x
    }
    fn shift(&self, row: &mut [C32], away: f64, sign: f64) {
        nearer(row, sign * away * self.s.cos, self.s.g.dr, self.lambda, 1.0 / (self.nr as f32).sqrt());
    }
    fn bend(&self, p: usize, gate: usize, b: f64) -> f32 {
        let (t, ph) = self.pulses[p];
        let curve = if self.s.strip { (self.s.g.pos(self.s.rc) - (self.first + gate) as f64) * self.s.g.dr * (self.s.cos * ph).powi(2) / 2.0 } else { 0.0 };
        (2.0 * TAU / self.lambda * (self.s.cos * b * t * ph + curve) % TAU) as f32
    }
    /// The image of one gate.
    fn line(&self, x: &[C32], gate: usize, b: f64, out: &mut [C32], scratch: &mut [C32]) {
        out.fill(C32::default());
        for (p, w) in self.window.iter().enumerate() {
            out[self.s.column(p)] = x[p * self.nr + gate] * C32::from_polar(*w, self.bend(p, gate, b));
        }
        self.azimuth.process_with_scratch(out, scratch);
    }
    fn image(&self, x: &[C32], b: f64, gates: (usize, usize)) -> Vec<C32> {
        let mut img = vec![C32::default(); (gates.1 - gates.0) * self.s.n];
        share(&mut img, self.s.n, |first, part| {
            let mut scratch = vec![C32::default(); self.azimuth.get_inplace_scratch_len()];
            for (i, out) in part.chunks_mut(self.s.n).enumerate() {
                self.line(x, gates.0 + first + i, b, out, &mut scratch);
            }
        });
        img
    }
}

/// The sum of the squares of the power is large when the power is in few pixels.
fn sharp(img: &[C32], n: usize, cols: &[usize]) -> f64 {
    img.chunks(n).map(|row| cols.iter().map(|c| f64::from(row[*c].norm_sqr()).powi(2)).sum::<f64>()).sum()
}

/// The best of the values, with a parabola through its neighbours. None: the best is outside.
fn best(values: &[f64], score: impl Fn(f64) -> f64) -> Option<f64> {
    let q: Vec<f64> = values.iter().map(|v| score(*v)).collect();
    let i = (0..q.len()).max_by(|a, b| q[*a].total_cmp(&q[*b])).unwrap_or(0);
    if i == 0 || i + 1 == q.len() {
        return None;
    }
    let bend = q[i - 1] - 2.0 * q[i] + q[i + 1];
    Some(values[i] + if bend < 0.0 { 0.5 * (q[i - 1] - q[i + 1]) / bend } else { 0.0 } * (values[i + 1] - values[i]))
}

/// Find one mover and put it in focus. None: no clear object.
pub fn one(s: &Patch, m: &Want) -> Option<Object> {
    let planner = &mut FftPlanner::<f32>::new();
    let (look, along, lambda, size) = (s.look, s.along, s.lambda, s.n);
    let (d, v) = (s.d, s.v);
    // Time for each angle: the aircraft flies on a line past the place.
    let pulses: Vec<(f64, f64)> = (0..s.m)
        .map(|p| {
            let ph = (s.m as f64 / 2.0 - p as f64) * s.dphi;
            let mut t = 0f64;
            for _ in 0..8 {
                t = -ph * (d * d - 2.0 * d * v * t * look.1 + v * v * t * t).sqrt() / (v * along.1);
            }
            (t, ph)
        })
        .collect();
    let place = (m.at.0 - s.centre.0, m.at.1 - s.centre.1);
    let (up, across) = (place.0 * look.0 + place.1 * look.1, place.0 * along.0 + place.1 * along.1);
    let gate = |u: f64| s.g.pos(s.rc + s.cos * u).clamp(0.0, s.g.n as f64) as usize;
    let gates = (gate(up - HALF - 40.0), gate(up + HALF + 40.0));
    // The search needs only the gates near the place.
    let near = (gate(up - 25.0), gate(up + 25.0));
    let half = HALF + 2.0 * m.sigma.min(60.0);
    let column = |v: f64| (v / s.dv).round().clamp(-(size as f64) / 2.0, size as f64 / 2.0 - 1.0) as i64;
    let cols: Vec<usize> = (column(across - half)..column(across + half)).map(|c| c.rem_euclid(size as i64) as usize).collect();
    if near.1 < near.0 + 8 || cols.len() < 8 {
        return None;
    }
    let all = gates.1 - gates.0;
    let nr = (all + 32).next_power_of_two();
    let fwd = planner.plan_fft_forward(nr);
    let mut spec = vec![C32::default(); nr * s.m];
    {
        share(&mut spec, nr, |first, part| {
            let mut scratch = vec![C32::default(); fwd.get_inplace_scratch_len()];
            for (i, row) in part.chunks_mut(nr).enumerate() {
                let c = s.column(first + i);
                row.iter_mut().zip(gates.0..gates.1).for_each(|(o, g)| *o = s.diff[g * size + c]);
                fwd.process_with_scratch(row, &mut scratch);
                row.iter_mut().for_each(|v| *v /= (nr as f32).sqrt());
            }
        });
    }
    let window = (0..s.m).map(|i| hamming((i as f64 + 0.5) / s.m as f64 - 0.5) as f32).collect();
    let w = Work { s, lambda, pulses, spec, nr, first: gates.0, back: planner.plan_fft_inverse(nr), azimuth: planner.plan_fft_inverse(size), window };
    let near = (near.0 - gates.0, near.1 - gates.0);
    let score = |x: &[C32], b: f64| sharp(&w.image(x, b, near), size, &cols);
    let list = |mid: f64, step: f64, n: i32| (-n..=n).map(|i| mid + f64::from(i) * step).collect::<Vec<_>>();
    // Speeds of ground traffic, with steps that bend the phase by about one radian.
    let edge = s.time / 2.0 * s.m as f64 / 2.0 * s.dphi * 2.0 * TAU / lambda * s.cos;
    let step = (1.2 / edge).clamp(0.05, 3.0);
    let away = if s.strip { 0.0 } else { m.away };
    let mut x = w.still(away);
    let b = best(&list(0.0, step, (12.0 / step).ceil() as i32), |b| score(&x, b))?;
    // The range changes by about half a pixel at the end of the aperture for each step.
    let fine = (0.6 * s.res / s.time).min(0.4);
    let a = if s.strip { away } else { best(&list(away, fine, 4), |a| score(&w.still(a), b))? };
    if !s.strip {
        x = w.still(a);
    }
    let b = best(&list(b, step / 2.0, 4), |b| score(&x, b))?;
    // The two speeds have an effect on each other, so do it again with small steps.
    let a = if s.strip { a } else { best(&list(a, fine / 2.0, 2), |a| score(&w.still(a), b)).unwrap_or(a) };
    if !s.strip {
        x = w.still(a);
    }
    let b = best(&list(b, step / 4.0, 3), |b| score(&x, b)).unwrap_or(b);
    let mut img = w.image(&x, b, (0, all));
    drop(x);

    // The strong pixels near the place are the object.
    let mut level: Vec<f32> = img.chunks(size).flat_map(|r| cols.iter().step_by(3).map(|c| r[*c].norm_sqr())).collect();
    let n = level.len() / 2;
    let ground = *level.select_nth_unstable_by(n, f32::total_cmp).1;
    let rows = all;
    // Two vehicles on one road can have the same speed: take the one at the place of the mover.
    let reach = (30.0 + 4.0 * m.sigma).min(HALF);
    let middle = (s.g.pos(s.rc + s.cos * up) - gates.0 as f64, half / s.dv);
    let (peak, pg, pc) = (0..rows)
        .flat_map(|g| cols.iter().enumerate().map(move |(i, c)| (g, i, *c)))
        .filter(|(g, i, _)| (*g as f64 - middle.0).abs() < reach / s.g.dr && (*i as f64 - middle.1).abs() < reach / s.dv)
        .map(|(g, i, c)| (img[g * size + c].norm_sqr(), g, i))
        .max_by(|a, b| a.0.total_cmp(&b.0))?;
    // Part of the signal that stays in the difference of the channels.
    let part = s.differ(a);
    if peak < 60.0 * ground || part.norm() < BLIND {
        return None;
    }
    let least = (10.0 * ground).max(peak / 200.0);
    let (rg, rc) = ((HALF * s.cos / s.g.dr) as usize, (HALF / s.dv) as usize);
    // The object starts at the peak and crosses small gaps. The rest can be the smear of another one.
    let cell = |g: usize, i: usize| ((g as f64 * s.g.dr / s.cos / CELL) as usize, (i as f64 * s.dv / CELL) as usize);
    let (cr, cc) = cell(rows, cols.len());
    let (cr, cc) = (cr + 1, cc + 1);
    let mut bright = vec![false; cr * cc];
    for g in 0..rows {
        for (i, c) in cols.iter().enumerate() {
            if img[g * size + c].norm_sqr() > peak / 200.0 {
                let (a, b) = cell(g, i);
                bright[a * cc + b] = true;
            }
        }
    }
    let around = |(a, b): (usize, usize), n: usize| (a.saturating_sub(n)..(a + n + 1).min(cr)).flat_map(move |a| (b.saturating_sub(n)..(b + n + 1).min(cc)).map(move |b| (a, b)));
    let mut body = vec![false; cr * cc];
    let mut open = vec![cell(pg, pc)];
    while let Some(q) = open.pop() {
        around(q, 1).for_each(|(a, b)| body[a * cc + b] = true);
        for (a, b) in around(q, 3) {
            if std::mem::take(&mut bright[a * cc + b]) {
                open.push((a, b));
            }
        }
    }
    let mut keep = vec![false; img.len()];
    let (mut sum, mut mg, mut mc) = (0f64, 0f64, 0f64);
    for g in pg.saturating_sub(rg)..(pg + rg).min(rows) {
        for i in pc.saturating_sub(rc)..(pc + rc).min(cols.len()) {
            let p = img[g * size + cols[i]].norm_sqr();
            let (a, b) = cell(g, i);
            if p < least || !body[a * cc + b] {
                continue;
            }
            // The place of the object is the middle of its strong pixels.
            let k = if p > peak / 1000.0 { f64::from((1000.0 * p / peak).ln()) } else { 0.0 };
            (sum, mg, mc) = (sum + k, mg + k * g as f64, mc + k * i as f64);
            for h in g.saturating_sub(2)..(g + 3).min(rows) {
                for j in i.saturating_sub(4)..(i + 5).min(cols.len()) {
                    keep[h * size + cols[j]] = true;
                }
            }
        }
    }
    img.iter_mut().zip(&keep).for_each(|(v, k)| if !*k { *v = C32::default() });

    // Power for the image: ground with a sigma zero of 1 has a power of 1.
    let e = w.window.iter().map(|v| v * v).sum::<f32>() * s.unit as f32 * part.norm_sqr();
    let mut power = vec![];
    // The gates are too coarse for a move by a part of a gate, which gives lines in range. A taper
    // on the range spectrum removes them. It makes the object a little wider.
    let nt = rows.next_power_of_two();
    let (ahead, behind) = (planner.plan_fft_forward(nt), planner.plan_fft_inverse(nt));
    let taper: Vec<f32> = (0..nt).map(|k| hamming((if 2 * k < nt { k as f64 } else { k as f64 - nt as f64 }) / nt as f64) as f32).collect();
    let mean = taper.iter().sum::<f32>();
    let mut soft = vec![C32::default(); size * nt];
    {
        let img = &img;
        share(&mut soft, nt, |first, part| {
            let mut scratch = vec![C32::default(); ahead.get_inplace_scratch_len().max(behind.get_inplace_scratch_len())];
            for (i, line) in part.chunks_mut(nt).enumerate() {
                line.iter_mut().zip(0..rows).for_each(|(o, g)| *o = img[g * size + first + i]);
                ahead.process_with_scratch(line, &mut scratch);
                line.iter_mut().zip(&taper).for_each(|(v, t)| *v *= *t / mean);
                behind.process_with_scratch(line, &mut scratch);
            }
        });
    }
    let middle = size as i32 / 2;
    for g in 0..rows {
        for j in -middle..middle {
            let p = soft[j.rem_euclid(size as i32) as usize * nt + g].norm_sqr();
            // Weak pixels are ground that the motion has moved.
            if p > (15.0 * ground).max(peak / 1000.0) {
                power.push((gates.0 + g, j, p / e));
            }
        }
    }
    // Back to the raw samples, with the motion.
    let fwd_az = planner.plan_fft_forward(size);
    share(&mut img, size, |_, part| {
        let mut scratch = vec![C32::default(); fwd_az.get_inplace_scratch_len()];
        part.chunks_mut(size).for_each(|r| fwd_az.process_with_scratch(r, &mut scratch));
    });
    let inv = planner.plan_fft_inverse(nr);
    let mut echo = vec![C32::default(); nr * s.m];
    share(&mut echo, nr, |first, part| {
        let mut scratch = vec![C32::default(); fwd.get_inplace_scratch_len().max(inv.get_inplace_scratch_len())];
        for (i, row) in part.chunks_mut(nr).enumerate() {
            let p = first + i;
            let k = 1.0 / (size as f32 * w.window[p]);
            for g in 0..rows {
                let k = C32::from_polar(k, -w.bend(p, g, b));
                row[g] = img[g * size + w.s.column(p)] * k;
            }
            fwd.process_with_scratch(row, &mut scratch);
            w.shift(row, w.pulses[p].0 * a, -1.0);
            inv.process_with_scratch(row, &mut scratch);
            row.iter_mut().for_each(|v| *v /= (nr as f32).sqrt());
        }
    });
    let u = (s.g.r0 + (gates.0 as f64 + mg / sum) * s.g.dr - s.rc) / s.cos;
    let c = across - half + mc / sum * s.dv;
    let (mut part, mut full) = (Vec::with_capacity(all * s.m), Vec::with_capacity(all * s.m));
    for (row, q) in echo.chunks(nr).zip(&w.pulses) {
        // The difference has this part of the echo that the image has.
        let k = s.differ(a + q.1 * b).inv();
        part.extend_from_slice(&row[..all]);
        full.extend(row[..all].iter().map(|v| v * k));
    }
    let at = (s.centre.0 + look.0 * u + along.0 * c, s.centre.1 + look.1 * u + along.1 * c);
    Some(Object { at, away: s.base + a, power, first: gates.0, gates: all, echo: full, part })
}
