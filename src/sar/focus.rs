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

use super::{SPOT_N, Spot, hamming, share};
use crate::dsp::C32;
use crate::gmti::Mover;
use rustfft::{Fft, FftPlanner};
use std::f64::consts::TAU;
use std::sync::Arc;

/// Half of the largest object, metres.
const HALF: f64 = 150.0;
/// Squares that find the parts of one object, metres.
const CELL: f64 = 6.0;
/// The difference of the channels must have at least this part of the signal.
const BLIND: f32 = 0.2;

/// What the movers of one image give.
pub struct Fixed {
    /// Echo of the movers in the samples of the image. The image subtracts it.
    pub echo: Vec<C32>,
    /// Power of the movers in focus, for each gate and column.
    pub moved: Vec<f32>,
    /// The movers in focus, and their places in the middle of the aperture.
    pub at: Vec<(u32, (f64, f64))>,
}

/// Put all movers of the list in focus. `s` has the difference of the channels.
pub fn all(lambda: f64, s: &mut Spot, movers: &[Mover]) -> Fixed {
    let mut out = Fixed { echo: vec![C32::default(); s.diff.len()], moved: vec![0.0; s.g.n * s.plan.rows], at: vec![] };
    let mut done: Vec<((f64, f64), f64)> = vec![];
    let mut left: Vec<&Mover> = movers.iter().collect();
    // A strong mover can cover a weak one, so try again after its echo is gone.
    for _ in 0..3 {
        let n = left.len();
        left.retain(|m| {
            let p = place(s, m);
            // A long object gives more than one mover.
            if done.iter().any(|(q, a)| (q.0 - p.0).hypot(q.1 - p.1) < HALF && (a - m.away).abs() < 0.4) {
                out.at.push((m.id, p));
            } else if let Some((at, a)) = one(lambda, s, m, &mut out) {
                done.push((at, a));
                out.at.push((m.id, at));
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

/// Place of the mover in the middle of the aperture.
fn place(s: &Spot, m: &Mover) -> (f64, f64) {
    let back = s.mid.2 - m.last;
    (m.pos.0 + m.away * m.az.sin() * back, m.pos.1 + m.away * m.az.cos() * back)
}

struct Work<'a> {
    s: &'a Spot,
    lambda: f64,
    /// Time from the middle of the aperture and the angle, for each pulse.
    pulses: Vec<(f64, f64)>,
    /// Range spectrum, pulse after pulse.
    spec: Vec<C32>,
    nr: usize,
    back: Arc<dyn Fft<f32>>,
    azimuth: Arc<dyn Fft<f32>>,
    window: Vec<f32>,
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
    /// Move a range spectrum nearer by the change of range, and correct the phase for it.
    fn shift(&self, row: &mut [C32], away: f64, sign: f64) {
        let d = sign * away * self.s.cos;
        let step = TAU * d / self.s.g.dr / self.nr as f64;
        let phase = 2.0 * TAU / self.lambda * d;
        let k = 1.0 / (self.nr as f32).sqrt();
        for (j, v) in row.iter_mut().enumerate() {
            let f = if j < self.nr / 2 { j as f64 } else { j as f64 - self.nr as f64 };
            *v *= C32::from_polar(k, ((phase + step * f) % TAU) as f32);
        }
    }
    fn bend(&self, p: usize, b: f64) -> f32 {
        let (t, ph) = self.pulses[p];
        (2.0 * TAU / self.lambda * self.s.cos * b * t * ph) as f32
    }
    /// The image of one gate.
    fn line(&self, x: &[C32], gate: usize, b: f64, out: &mut [C32], scratch: &mut [C32]) {
        out.fill(C32::default());
        for (p, w) in self.window.iter().enumerate() {
            out[self.s.column(p)] = x[p * self.nr + gate] * C32::from_polar(*w, self.bend(p, b));
        }
        self.azimuth.process_with_scratch(out, scratch);
    }
    fn image(&self, x: &[C32], b: f64, gates: (usize, usize)) -> Vec<C32> {
        let mut img = vec![C32::default(); (gates.1 - gates.0) * SPOT_N];
        share(&mut img, SPOT_N, |first, part| {
            let mut scratch = vec![C32::default(); self.azimuth.get_inplace_scratch_len()];
            for (i, out) in part.chunks_mut(SPOT_N).enumerate() {
                self.line(x, gates.0 + first + i, b, out, &mut scratch);
            }
        });
        img
    }
}

/// The sum of the squares of the power is large when the power is in few pixels.
fn sharp(img: &[C32], cols: &[usize]) -> f64 {
    img.chunks(SPOT_N).map(|row| cols.iter().map(|c| f64::from(row[*c].norm_sqr()).powi(2)).sum::<f64>()).sum()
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

/// Returns the place of the object in the middle of the aperture and its radial speed. None: no clear object.
fn one(lambda: f64, s: &mut Spot, m: &Mover, out: &mut Fixed) -> Option<((f64, f64), f64)> {
    let planner = &mut FftPlanner::<f32>::new();
    let (look, along) = (s.plan.look, s.plan.along());
    let (d, v, _) = s.mid;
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
    let place = place(s, m);
    let place = (place.0 - s.centre.0, place.1 - s.centre.1);
    let (up, across) = (place.0 * look.0 + place.1 * look.1, place.0 * along.0 + place.1 * along.1);
    let gate = |u: f64| s.g.pos(s.rc + s.cos * u).clamp(0.0, s.g.n as f64) as usize;
    let gates = (gate(up - HALF - 40.0), gate(up + HALF + 40.0));
    // The search needs only the gates near the place.
    let near = (gate(up - 25.0), gate(up + 25.0));
    let half = HALF + 2.0 * m.sigma.min(60.0);
    let column = |v: f64| (v / s.dv).round().clamp(-(SPOT_N as f64) / 2.0, SPOT_N as f64 / 2.0 - 1.0) as i64;
    let cols: Vec<usize> = (column(across - half)..column(across + half)).map(|c| c.rem_euclid(SPOT_N as i64) as usize).collect();
    if near.1 < near.0 + 8 || cols.len() < 8 {
        return None;
    }
    let all = gates.1 - gates.0;
    let nr = (all + 32).next_power_of_two();
    let fwd = planner.plan_fft_forward(nr);
    let mut spec = vec![C32::default(); nr * s.m];
    {
        let s = &*s;
        share(&mut spec, nr, |first, part| {
            let mut scratch = vec![C32::default(); fwd.get_inplace_scratch_len()];
            for (i, row) in part.chunks_mut(nr).enumerate() {
                let c = s.column(first + i);
                row.iter_mut().zip(gates.0..gates.1).for_each(|(o, g)| *o = s.diff[g * SPOT_N + c]);
                fwd.process_with_scratch(row, &mut scratch);
                row.iter_mut().for_each(|v| *v /= (nr as f32).sqrt());
            }
        });
    }
    let window = (0..s.m).map(|i| hamming((i as f64 + 0.5) / s.m as f64 - 0.5) as f32).collect();
    let w = Work { s, lambda, pulses, spec, nr, back: planner.plan_fft_inverse(nr), azimuth: planner.plan_fft_inverse(SPOT_N), window };
    let near = (near.0 - gates.0, near.1 - gates.0);
    let score = |x: &[C32], b: f64| sharp(&w.image(x, b, near), &cols);
    let list = |mid: f64, step: f64, n: i32| (-n..=n).map(|i| mid + f64::from(i) * step).collect::<Vec<_>>();
    // Speeds of ground traffic, with steps that bend the phase by about one radian.
    let edge = s.plan.time / 2.0 * s.m as f64 / 2.0 * s.dphi * 2.0 * TAU / lambda * s.cos;
    let step = (1.2 / edge).clamp(0.05, 3.0);
    let mut x = w.still(m.away);
    let b = best(&list(0.0, step, (12.0 / step).ceil() as i32), |b| score(&x, b))?;
    // The range changes by about half a pixel at the end of the aperture for each step.
    let fine = (0.6 * s.plan.res / s.plan.time).min(0.4);
    let a = best(&list(m.away, fine, 4), |a| score(&w.still(a), b))?;
    x = w.still(a);
    let b = best(&list(b, step / 2.0, 4), |b| score(&x, b))?;
    // The two speeds have an effect on each other, so do it again with small steps.
    let a = best(&list(a, fine / 2.0, 2), |a| score(&w.still(a), b)).unwrap_or(a);
    x = w.still(a);
    let b = best(&list(b, step / 4.0, 3), |b| score(&x, b)).unwrap_or(b);
    let mut img = w.image(&x, b, (0, all));
    drop(x);

    // The strong pixels near the place are the object.
    let mut level: Vec<f32> = img.chunks(SPOT_N).flat_map(|r| cols.iter().step_by(3).map(|c| r[*c].norm_sqr())).collect();
    let n = level.len() / 2;
    let ground = *level.select_nth_unstable_by(n, f32::total_cmp).1;
    let rows = all;
    // Two vehicles on one road can have the same speed: take the one at the place of the mover.
    let reach = (30.0 + 4.0 * m.sigma).min(HALF);
    let middle = (s.g.pos(s.rc + s.cos * up) - gates.0 as f64, half / s.dv);
    let (peak, pg, pc) = (0..rows)
        .flat_map(|g| cols.iter().enumerate().map(move |(i, c)| (g, i, *c)))
        .filter(|(g, i, _)| (*g as f64 - middle.0).abs() < reach / s.g.dr && (*i as f64 - middle.1).abs() < reach / s.dv)
        .map(|(g, i, c)| (img[g * SPOT_N + c].norm_sqr(), g, i))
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
            if img[g * SPOT_N + c].norm_sqr() > peak / 200.0 {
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
            let p = img[g * SPOT_N + cols[i]].norm_sqr();
            let (a, b) = cell(g, i);
            if p < least || !body[a * cc + b] {
                continue;
            }
            // The place of the object is the middle of its strong pixels.
            let k = if p > peak / 1000.0 { f64::from((1000.0 * p / peak).ln()) } else { 0.0 };
            (sum, mg, mc) = (sum + k, mg + k * g as f64, mc + k * i as f64);
            for h in g.saturating_sub(2)..(g + 3).min(rows) {
                for j in i.saturating_sub(4)..(i + 5).min(cols.len()) {
                    keep[h * SPOT_N + cols[j]] = true;
                }
            }
        }
    }
    img.iter_mut().zip(&keep).for_each(|(v, k)| if !*k { *v = C32::default() });

    // Power for the image, in the unit of `spot_image`.
    let e = w.window.iter().map(|v| v * v).sum::<f32>() * SPOT_N as f32 * s.dv as f32 * part.norm_sqr();
    let width = s.plan.rows;
    let mut moved = vec![];
    // The gates are too coarse for a move by a part of a gate, which gives lines in range. A taper
    // on the range spectrum removes them. It makes the object a little wider.
    let nt = rows.next_power_of_two();
    let (ahead, behind) = (planner.plan_fft_forward(nt), planner.plan_fft_inverse(nt));
    let taper: Vec<f32> = (0..nt).map(|k| hamming((if 2 * k < nt { k as f64 } else { k as f64 - nt as f64 }) / nt as f64) as f32).collect();
    let mean = taper.iter().sum::<f32>();
    let mut soft = vec![C32::default(); SPOT_N * nt];
    {
        let img = &img;
        share(&mut soft, nt, |first, part| {
            let mut scratch = vec![C32::default(); ahead.get_inplace_scratch_len().max(behind.get_inplace_scratch_len())];
            for (i, line) in part.chunks_mut(nt).enumerate() {
                line.iter_mut().zip(0..rows).for_each(|(o, g)| *o = img[g * SPOT_N + first + i]);
                ahead.process_with_scratch(line, &mut scratch);
                line.iter_mut().zip(&taper).for_each(|(v, t)| *v *= *t / mean);
                behind.process_with_scratch(line, &mut scratch);
            }
        });
    }
    for g in 0..rows {
        for c in 0..width {
            let j = SPOT_N - width + 2 * c;
            let p = (soft[j % SPOT_N * nt + g].norm_sqr() + soft[(j + 1) % SPOT_N * nt + g].norm_sqr()) / 2.0;
            // Weak pixels are ground that the motion has moved.
            if p > (15.0 * ground).max(peak / 1000.0) {
                moved.push(((gates.0 + g) * width + c, p / e));
            }
        }
    }
    // Back to the raw samples, with the motion.
    let fwd_az = planner.plan_fft_forward(SPOT_N);
    share(&mut img, SPOT_N, |_, part| {
        let mut scratch = vec![C32::default(); fwd_az.get_inplace_scratch_len()];
        part.chunks_mut(SPOT_N).for_each(|r| fwd_az.process_with_scratch(r, &mut scratch));
    });
    let inv = planner.plan_fft_inverse(nr);
    let mut echo = vec![C32::default(); nr * s.m];
    share(&mut echo, nr, |first, part| {
        let mut scratch = vec![C32::default(); fwd.get_inplace_scratch_len().max(inv.get_inplace_scratch_len())];
        for (i, row) in part.chunks_mut(nr).enumerate() {
            let p = first + i;
            let k = C32::from_polar(1.0 / (SPOT_N as f32 * w.window[p]), -w.bend(p, b));
            for g in 0..rows {
                row[g] = img[g * SPOT_N + w.s.column(p)] * k;
            }
            fwd.process_with_scratch(row, &mut scratch);
            w.shift(row, w.pulses[p].0 * a, -1.0);
            inv.process_with_scratch(row, &mut scratch);
            row.iter_mut().for_each(|v| *v /= (nr as f32).sqrt());
        }
    });
    let u = (s.g.r0 + (gates.0 as f64 + mg / sum) * s.g.dr - s.rc) / s.cos;
    let c = across - half + mc / sum * s.dv;
    let pulses = w.pulses;
    for (p, row) in echo.chunks(nr).enumerate() {
        let at = s.column(p);
        // The difference has this part of the echo that the image has.
        let k = s.differ(a + pulses[p].1 * b).inv();
        for (g, v) in row[..all].iter().enumerate() {
            let i = (gates.0 + g) * SPOT_N + at;
            s.diff[i] -= v;
            out.echo[i] += v * k;
        }
    }
    for (i, p) in moved {
        out.moved[i] += p;
    }
    Some(((s.centre.0 + look.0 * u + along.0 * c, s.centre.1 + look.1 * u + along.1 * c), a))
}
