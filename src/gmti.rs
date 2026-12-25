//! Ground moving target indication (GMTI): find vehicles, trains and ships that move.
//!
//! The antenna receives with three parts side by side. A place on the ground has one Doppler
//! shift for its direction, and the phase between the parts gives the same direction. For an
//! object that moves, the two do not agree. For each Doppler filter, the program measures how
//! the ground looks in the three channels near the gate (a covariance matrix), removes this
//! ground, and tests what stays. This is space-time adaptive processing after the Doppler filter.
//! The channels then give the true direction, and the Doppler shift gives the radial speed.
//! One dwell cannot measure the speed across the line of sight.

use crate::dsp::{C32, Rng, circ, db};
use crate::scene::{self, Kind};
use crate::world::{Hardware, RE, World};
use rustfft::FftPlanner;
use std::collections::{BTreeMap, VecDeque};
use std::f64::consts::TAU;
use std::sync::Arc;

pub const PULSES: usize = 128;
const CELLS: usize = 96;
/// Gates for the covariance on each side, and gates next to the cell that it does not use.
const TRAIN: usize = 18;
const GUARD: usize = 2;
/// Test level. With 32 training gates, noise is above it one time in about 10 million tests.
const LEVEL: f64 = 26.0;
/// Slower objects look like ground that the filter did not remove fully, m/s.
pub const SLOW: f64 = 1.5;

/// One direction and the ground that the dwell looks at.
#[derive(Clone, Copy, Debug)]
pub struct Beam {
    pub az: f64,
    /// Slant range of the first gate, gate size and number of gates.
    pub near: f64,
    pub size: f64,
    pub gates: usize,
    /// A beam that is wide in elevation, for the wide map. It has less gain.
    pub fan: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct Plot {
    pub pos: (f64, f64),
    /// Radial speed on the ground, positive when it goes away, m/s.
    pub away: f64,
    pub range: f64,
    pub az: f64,
    /// Expected error across the line of sight, metres.
    pub sigma: f64,
    pub snr_db: f32,
}

#[derive(Clone, Debug)]
pub struct Mover {
    pub id: u32,
    pub pos: (f64, f64),
    pub away: f64,
    pub range: f64,
    pub az: f64,
    pub sigma: f64,
    pub snr_db: f32,
    pub last: f64,
    /// Looks at different times that found it.
    pub n: u32,
    pub trail: VecDeque<(f64, f64)>,
}

/// What the window shows: the movers, and the true places for the hints.
#[derive(Clone, Debug, Default)]
pub struct Found {
    pub movers: Vec<Mover>,
    pub truth: Vec<(f64, f64)>,
    pub time: f64,
}

/// The result of one dwell.
pub struct Dwell {
    pub plots: Vec<Plot>,
    pub time: f64,
    pub prf: f64,
    /// Doppler power of the middle channel for each gate (gate, filter), and the filter of a
    /// frequency relative to the middle of the beam is `f / prf * PULSES`.
    pub power: Vec<f32>,
    pub echo: Vec<C32>,
    /// True places of the objects that move in this beam.
    pub truth: Vec<(f64, f64)>,
}

/// The PRF is one value for the full sector: the ground in the beam and the speeds must fit.
pub fn prf(hw: &Hardware, v: f64) -> f64 {
    let ground = 2.0 * v / hw.lambda * (60f64.to_radians()).sin() * WIDE * hw.bw_az;
    (1.15 * ground).max(54.0 / hw.lambda).max(700.0)
}

/// Width of the ground in a dwell, in beam widths.
const WIDE: f64 = 2.4;

/// Distance between the receive channels, wavelengths: a third of the antenna.
fn spacing(hw: &Hardware) -> f64 {
    1.15 / hw.bw_az / 3.0
}

/// Inverse of a 3 x 3 Hermitian matrix: diagonal, then (0,1), (0,2), (1,2).
struct Herm([f64; 3], [num::C; 3]);

mod num {
    pub type C = rustfft::num_complex::Complex<f64>;
}
use num::C as C64;

impl Herm {
    fn inverse(&self) -> Option<Self> {
        let ([a, b, c], [d, e, f]) = (self.0, self.1);
        let det = a * (b * c - f.norm_sqr()) - d.norm_sqr() * c - e.norm_sqr() * b + 2.0 * (d * f * e.conj()).re;
        if det <= 0.0 || !det.is_finite() {
            return None;
        }
        let k = 1.0 / det;
        Some(Self(
            [(b * c - f.norm_sqr()) * k, (a * c - e.norm_sqr()) * k, (a * b - d.norm_sqr()) * k],
            [(e * f.conj() - d * c) * k, (d * f - e * b) * k, (d.conj() * e - f * a) * k],
        ))
    }
    fn mul(&self, x: &[C64; 3]) -> [C64; 3] {
        let ([a, b, c], [d, e, f]) = (self.0, self.1);
        [x[0] * a + d * x[1] + e * x[2], d.conj() * x[0] + x[1] * b + f * x[2], e.conj() * x[0] + f.conj() * x[1] + x[2] * c]
    }
}

fn dot(a: &[C64; 3], b: &[C64; 3]) -> C64 {
    a[0].conj() * b[0] + a[1].conj() * b[1] + a[2].conj() * b[2]
}

/// Value of the test, gate, filter, angle step after the filter, and angle step of the phase.
type Hit = (f64, usize, usize, f64, f64);

pub struct Gmti {
    pub movers: Vec<Mover>,
    truth: BTreeMap<i32, Vec<(f64, f64)>>,
    next_id: u32,
    planner: FftPlanner<f32>,
    rng: Rng,
}

impl Gmti {
    pub fn new(seed: u64) -> Self {
        Self { movers: vec![], truth: BTreeMap::new(), next_id: 1, planner: FftPlanner::new(), rng: Rng::new(seed ^ 0x6d71) }
    }

    pub fn clear(&mut self) {
        self.movers.clear();
        self.truth.clear();
    }

    /// Make the samples of one dwell, remove the ground and find what moves.
    pub fn dwell(&mut self, w: &World, hw: &Hardware, b: Beam) -> Dwell {
        let (v, own) = (w.own_speed, w.own);
        let prf = prf(hw, v);
        let time = PULSES as f64 / prf;
        let wide = WIDE * hw.bw_az;
        let gap = spacing(hw);
        let step = wide / CELLS as f64;
        let doppler = |a: f64| 2.0 * v * a.cos() / hw.lambda;
        let fc = doppler(b.az);
        let slant = |g: f64| b.near + g * b.size;
        // Cosine and angle of the line of sight below the horizon, for ground with the height `h`.
        let down = |r: f64, h: f64| {
            let s = ((own[2] - h + r * r / (2.0 * RE)) / r).min(1.0);
            ((1.0 - s * s).sqrt().max(0.05), s.asin())
        };
        let mid = down(slant(b.gates as f64 / 2.0), 0.0).1;
        // The transmitter uses the full antenna, and each channel a third of it.
        let gain = |da: f64, el: f64| 10f64.powf((hw.pattern_db(da, 0.0) + if b.fan { 0.0 } else { 2.0 * hw.pattern_db(0.0, el - mid) }) / 10.0);
        let far = slant(b.gates as f64);
        let corner = [-0.5, 0.5].map(|k| b.az + k * wide).map(|a| [(0.5 * b.near * a.sin(), 0.5 * b.near * a.cos()), (far * a.sin(), far * a.cos())]);
        let all: Vec<(f64, f64)> = corner.into_iter().flatten().collect();
        let span = |f: fn(&(f64, f64)) -> f64, o: f64| (o + all.iter().map(f).fold(f64::MAX, f64::min), o + all.iter().map(f).fold(f64::MIN, f64::max));
        let mut truth = vec![];
        // Gate, Doppler, angle from the beam, amplitude, phase.
        let pts: Vec<(f64, f64, f64, f64, f64)> = scene::points(w.time, span(|p| p.0, own[0]), span(|p| p.1, own[1]))
            .iter()
            .filter_map(|p| {
                let (x, y) = (p.pos[0] - own[0], p.pos[1] - own[1]);
                let d = x.hypot(y);
                let r = d.hypot(own[2] + d * d / (2.0 * RE) - p.pos[2]);
                let (a, g) = (x.atan2(y), (r - b.near) / b.size - 0.5);
                if (a - b.az).abs() > wide / 2.0 || g < 0.0 || g > b.gates as f64 - 2.0 {
                    return None;
                }
                let speed = p.vel[0].hypot(p.vel[1]);
                if p.lead && p.kind != Kind::Fixed && speed > 0.5 && (a - b.az).abs() < 0.5 * hw.bw_az {
                    truth.push((p.pos[0], p.pos[1]));
                }
                let f = 2.0 / hw.lambda * (y * v - x * p.vel[0] - y * p.vel[1]) / r;
                Some((g, f, a, (p.rcs * gain(a - b.az, down(r, p.pos[2]).1)).sqrt(), r * 2.0 * TAU / hw.lambda % TAU))
            })
            .collect();
        let win: Vec<f32> = crate::dsp::window(PULSES);
        let fft = self.planner.plan_fft_forward(PULSES);
        let seed = self.rng.u64();
        // Samples: for each gate, three channels of pulses. Then the Doppler filters.
        let mut data = vec![C32::default(); b.gates * 3 * PULSES];
        let mut raw = vec![C32::default(); PULSES];
        crate::sar::share(&mut data, 3 * PULSES, |first, part| {
            for (i, x) in part.chunks_mut(3 * PULSES).enumerate() {
                let g = first + i;
                let r = slant(g as f64 + 0.5);
                let (dc, el) = down(r, 0.0);
                let mut rng = Rng::new(seed.wrapping_add(g as u64 * 7919));
                let size = r * dc * step * b.size / dc.max(0.2);
                let noise = {
                    let n = crate::sar::noise_m2(hw, own[2], r, time) * PULSES as f64 * 3.0;
                    (if b.fan { n * 31.6 } else { n }).sqrt() as f32
                };
                let sin = (1.0 - dc * dc).sqrt();
                let mut put = |z: C32, f: f64, a: f64| {
                    let turn = C32::from_polar(1.0, (TAU * (f - fc * dc) / prf % TAU) as f32);
                    let side = C32::from_polar(1.0, (TAU * gap * (a - b.az).sin() * dc % TAU) as f32);
                    let [z0, z2] = [z * side.conj(), z * side];
                    let (c0, rest) = x.split_at_mut(PULSES);
                    let (c1, c2) = rest.split_at_mut(PULSES);
                    let mut t = C32::new(1.0, 0.0);
                    for ((o0, o1), o2) in c0.iter_mut().zip(c1).zip(c2) {
                        *o0 += z0 * t;
                        *o1 += z * t;
                        *o2 += z2 * t;
                        t *= turn;
                    }
                };
                for k in 0..CELLS {
                    let a = b.az + (k as f64 + f64::from(rng.f32())) * step - wide / 2.0;
                    let d = (r + (f64::from(rng.f32()) - 0.5) * b.size) * dc;
                    let q = scene::at(own[0] + d * a.sin(), own[1] + d * a.cos());
                    let s = (f64::from(q.gamma) * sin + 0.08 * f64::from(q.shine)) * size * gain(a - b.az, el);
                    // High ground is at a different angle, so it has a different Doppler shift.
                    put(rng.cn() * s.sqrt() as f32, doppler(a) * down(r, f64::from(q.h)).0, a);
                }
                for &(at, f, a, amp, ph) in &pts {
                    let part = 1.0 - (at - g as f64).abs();
                    if part > 0.0 {
                        put(C32::from_polar((amp * part) as f32, -ph as f32), f, a);
                    }
                }
                x.iter_mut().for_each(|v| *v += rng.cn() * noise);
            }
        });
        raw.copy_from_slice(&data[(b.gates / 2 * 3 + 1) * PULSES..(b.gates / 2 * 3 + 2) * PULSES]);
        crate::sar::share(&mut data, 3 * PULSES, |_, part| {
            let mut scratch = vec![C32::default(); fft.get_inplace_scratch_len()];
            for x in part.chunks_mut(PULSES) {
                x.iter_mut().zip(&win).for_each(|(v, w)| *v *= *w);
                fft.process_with_scratch(x, &mut scratch);
            }
        });
        let at = |g: usize, k: usize| [0, 1, 2].map(|c| { let z = data[(g * 3 + c) * PULSES + k]; C64::new(f64::from(z.re), f64::from(z.im)) });
        // Angle steps across the beam, as the phase between two channels.
        const STEPS: usize = 15;
        let most = TAU * gap * (0.8 * hw.bw_az).sin();
        let phase = |i: f64| (i / (STEPS - 1) as f64 * 2.0 - 1.0) * most;
        let steer: Vec<[C64; 3]> = (0..STEPS).map(|i| phase(i as f64)).map(|p| [C64::from_polar(1.0, -p), C64::new(1.0, 0.0), C64::from_polar(1.0, p)]).collect();
        // Each filter alone.
        let mut hits: Vec<Vec<Hit>> = vec![vec![]; PULSES];
        crate::sar::share(&mut hits, 1, |first, part| {
            for (i, out) in part.iter_mut().enumerate() {
                let k = first + i;
                let zero = ([0.0; 3], [C64::default(); 3]);
                // Sums from the first gate, to get the sum of any group of gates.
                let mut sums = Vec::with_capacity(b.gates + 1);
                sums.push(zero);
                for g in 0..b.gates {
                    let (x, (mut d, mut o)) = (at(g, k), sums[g]);
                    for c in 0..3 {
                        d[c] += x[c].norm_sqr();
                    }
                    for (o, (p, q)) in o.iter_mut().zip([(0, 1), (0, 2), (1, 2)]) {
                        *o += x[p] * x[q].conj();
                    }
                    sums.push((d, o));
                }
                for g in 0..b.gates {
                    let (a0, a1) = (g.saturating_sub(TRAIN), g.saturating_sub(GUARD));
                    let (b0, b1) = ((g + GUARD + 1).min(b.gates), (g + TRAIN + 1).min(b.gates));
                    let n = (a1 - a0 + b1 - b0) as f64;
                    let r = Herm(
                        std::array::from_fn(|c| (sums[a1].0[c] - sums[a0].0[c] + sums[b1].0[c] - sums[b0].0[c]) / n * 1.001),
                        std::array::from_fn(|c| (sums[a1].1[c] - sums[a0].1[c] + sums[b1].1[c] - sums[b0].1[c]) / n),
                    );
                    let Some(inv) = r.inverse() else { continue };
                    let x = at(g, k);
                    let y = inv.mul(&x);
                    if dot(&x, &y).re < LEVEL {
                        continue;
                    }
                    let test: Vec<f64> = steer.iter().map(|a| dot(a, &y).norm_sqr() / dot(a, &inv.mul(a)).re.max(1e-30)).collect();
                    let j = (0..STEPS).max_by(|a, b| test[*a].total_cmp(&test[*b])).unwrap_or(0);
                    if test[j] < LEVEL || j == 0 || j == STEPS - 1 {
                        continue;
                    }
                    let (l, m, h) = (test[j - 1], test[j], test[j + 1]);
                    let peak = j as f64 + (0.5 * (l - h) / (l - 2.0 * m + h).min(-1e-9)).clamp(-0.5, 0.5);
                    // An echo that is much stronger than the ground near it, for example a parked
                    // aircraft: the filter moves its direction, but the phase alone is correct.
                    let near = (r.0[0] + r.0[1] + r.0[2]) / 3.0;
                    let turn = x[0].conj() * x[1] + x[1].conj() * x[2];
                    let bright = dot(&x, &x).re / 3.0 > 8.0 * near;
                    let check = if bright { (turn.arg() / most + 1.0) / 2.0 * (STEPS - 1) as f64 } else { peak };
                    out.push((test[j], g, k, peak, check));
                }
            }
        });
        let mut hits: Vec<_> = hits.into_iter().flatten().collect();
        hits.sort_by(|a, b| b.0.total_cmp(&a.0));
        let mut used: Vec<(usize, usize)> = vec![];
        let mut plots: Vec<Plot> = vec![];
        for (q, g, k, j, check) in hits {
            if used.iter().any(|u| u.0.abs_diff(g) <= 2 && circ(u.1 as f64 - k as f64, PULSES as f64).abs() <= 3.0) {
                continue;
            }
            used.push((g, k));
            // The echo is in two gates: use both for the range.
            let amp = |g: usize| dot(&at(g, k), &at(g, k)).re.sqrt();
            let (l, m, h) = (if g > 0 { amp(g - 1) } else { 0.0 }, amp(g), if g + 1 < b.gates { amp(g + 1) } else { 0.0 });
            let shift = if h > l { h / (h + m) } else { -l / (l + m) };
            let r = slant(g as f64 + 0.5 + shift);
            let f = k as f64 * prf / PULSES as f64;
            let read = |j: f64| {
                // The height of the ground comes from a terrain map, as in real radars.
                let flat = down(r, 0.0).0;
                let (mut az, mut dc) = (b.az, flat);
                for _ in 0..3 {
                    az = b.az + (phase(j) / (TAU * gap * dc)).clamp(-1.0, 1.0).asin();
                    let h = scene::at(own[0] + r * dc * az.sin(), own[1] + r * dc * az.cos()).h;
                    dc = down(r, f64::from(h)).0;
                }
                (az, -circ(f + fc * flat - doppler(az) * dc, prf) * hw.lambda / 2.0 / dc, dc)
            };
            let (az, away, dc) = read(j);
            if away.abs() < SLOW || read(check).1.abs() < SLOW {
                continue;
            }
            let d = r * dc;
            let sigma = (0.6 * hw.bw_az / q.sqrt() * d).max(5.0);
            // One long object, for example a train, gives many echoes.
            if plots.iter().any(|p| (p.range - r).abs() < 90.0 && (p.away - away).abs() < 0.8 && (p.az - az).abs() * d < 4.0 * sigma) {
                continue;
            }
            plots.push(Plot { pos: (own[0] + d * az.sin(), own[1] + d * az.cos()), away, range: r, az, sigma, snr_db: db(q as f32) });
        }
        let power = (0..b.gates).flat_map(|g| data[(g * 3 + 1) * PULSES..(g * 3 + 2) * PULSES].iter().map(|c| c.norm_sqr())).collect();
        Dwell { plots, time, prf, power, echo: raw, truth }
    }

    /// Join the plots of a dwell with the movers. `beam`: the number of the beam in the sector.
    /// `again`: time until the next look at the same place. `keep`: how long a mover stays.
    pub fn update(&mut self, t: f64, beam: i32, d: &Dwell, size: f64, again: f64, keep: f64) {
        self.truth.insert(beam, d.truth.clone());
        for p in &d.plots {
            let near = |m: &Mover| {
                let dt = t - m.last;
                if dt > 4.0 * again.max(1.0) || (m.away - p.away).abs() > 1.0 {
                    return None;
                }
                let u = (p.az.sin(), p.az.cos());
                let e = (p.pos.0 - m.pos.0 - m.away * u.0 * dt, p.pos.1 - m.pos.1 - m.away * u.1 * dt);
                let (along, across) = (e.0 * u.0 + e.1 * u.1, e.0 * u.1 - e.1 * u.0);
                let (a, c) = (along / (1.2 * size + 25.0), across / (3.0 * p.sigma.hypot(m.sigma) + 25.0 + 10.0 * dt));
                (a.abs() < 1.0 && c.abs() < 1.0).then_some(a * a + c * c)
            };
            let best = self.movers.iter().enumerate().filter_map(|(i, m)| near(m).map(|q| (q, i))).min_by(|a, b| a.0.total_cmp(&b.0));
            let Some((_, i)) = best else {
                self.movers.push(Mover { id: self.next_id, pos: p.pos, away: p.away, range: p.range, az: p.az, sigma: p.sigma, snr_db: p.snr_db, last: t, n: 1, trail: VecDeque::new() });
                self.next_id += 1;
                continue;
            };
            let m = &mut self.movers[i];
            let dt = t - m.last;
            let u = (p.az.sin(), p.az.cos());
            let was = (m.pos.0 + m.away * u.0 * dt, m.pos.1 + m.away * u.1 * dt);
            // The better measurement has more weight. The speed across is not known: forget slowly.
            let old = m.sigma.hypot(4.0 * dt);
            let k = old * old / (old * old + p.sigma * p.sigma);
            m.pos = (was.0 + k * (p.pos.0 - was.0), was.1 + k * (p.pos.1 - was.1));
            m.away += k.max(0.3) * (p.away - m.away);
            m.sigma = (1.0 - k).sqrt() * old;
            (m.range, m.az, m.snr_db) = (p.range, p.az, p.snr_db);
            // Two beams see an object in the same sweep: that is one look.
            if dt > 0.5 * again {
                m.n += 1;
                m.trail.push_front(m.pos);
                m.trail.truncate(8);
            }
            m.last = t;
        }
        self.movers.retain(|m| t - m.last < if m.n < 2 { 2.5 * again } else { keep });
    }

    pub fn found(&self, t: f64) -> Arc<Found> {
        let movers = self.movers.iter().filter(|m| m.n >= 2).cloned().collect();
        Arc::new(Found { movers, truth: self.truth.values().flatten().copied().collect(), time: t })
    }
}
