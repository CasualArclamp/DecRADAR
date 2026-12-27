//! Who is the target? Noncooperative target recognition (NCTR) and ISAR images in a lock.
//!
//! Each target is one of the aircraft of the 3D models. Its parts that reflect are points on the
//! model. In a lock, the radar puts two kinds of pulses between the pulses of the track:
//!
//! - Wideband pulses. They give the echo along the aircraft (range profile). When the target
//!   turns, as the radar sees it, many profiles together give an image (inverse SAR).
//! - A burst with a high PRF. Compressor blades, propellers and rotors make lines beside the body
//!   line. Their distance is the blade rate, and it is different for each engine.
//!
//! The program compares the two with the values of all types. It uses the samples, not the type.
//! Short cut: the movement of the middle of the target is removed exactly, and the turn is known.
//! A real radar measures the two from the same echoes (autofocus).

use crate::dsp::{C32, Rng, db, wrap};
use crate::models;
use crate::world::{Hardware, Look, Target};
use rustfft::FftPlanner;
use std::collections::VecDeque;
use std::f64::consts::TAU;
use std::sync::{Arc, LazyLock};

/// What makes the lines beside the body line.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Power {
    /// Compressor or fan: seen only near the nose or the tail.
    Jet,
    Propeller,
    Rotor,
}

pub struct Type {
    pub name: &'static str,
    pub model: usize,
    /// Radar cross section near the nose, square metres.
    pub rcs: f64,
    /// Usual speed at height, knots.
    pub speed: f64,
    /// Sideways acceleration in a turn, g.
    pub turn: f64,
    pub power: Power,
    /// Blades of the first stage, and turns of the shaft per second.
    pub blades: f64,
    pub shaft: f64,
}

impl Type {
    /// Blades that pass per second, Hz.
    pub fn blade_rate(&self) -> f64 {
        self.blades * self.shaft
    }
}

#[allow(clippy::too_many_arguments)]
const fn t(name: &'static str, model: usize, rcs: f64, speed: f64, turn: f64, power: Power, blades: f64, shaft: f64) -> Type {
    Type { name, model, rcs, speed, turn, power, blades, shaft }
}

/// The types. The engine values are approximate: from the number of blades and the usual speed.
pub static TYPES: [Type; 14] = [
    t("F-16", models::F16, 4.0, 520.0, 4.0, Power::Jet, 32.0, 140.0),
    t("F-15", models::F15, 8.0, 520.0, 4.0, Power::Jet, 38.0, 165.0),
    t("A-10", models::A10, 10.0, 320.0, 3.0, Power::Jet, 28.0, 117.0),
    t("B-52", models::B52, 80.0, 450.0, 1.0, Power::Jet, 35.0, 108.0),
    t("KC-135", models::KC135, 35.0, 460.0, 1.0, Power::Jet, 44.0, 84.0),
    t("C-130", models::C130, 40.0, 300.0, 1.0, Power::Propeller, 4.0, 17.0),
    t("747", models::B747, 60.0, 490.0, 1.0, Power::Jet, 38.0, 55.0),
    t("757", models::B757, 30.0, 460.0, 1.0, Power::Jet, 22.0, 75.0),
    t("737", models::B737, 25.0, 450.0, 1.0, Power::Jet, 24.0, 86.0),
    t("ATR-72", models::ATR72, 18.0, 270.0, 1.0, Power::Propeller, 6.0, 20.0),
    t("UH-60", models::UH60, 10.0, 140.0, 1.5, Power::Rotor, 4.0, 4.3),
    // A Cessna 172: two blades at 2400 turns per minute.
    t("Cessna", models::CESSNA, 2.5, 110.0, 0.5, Power::Propeller, 2.0, 40.0),
    // Two RD-33 engines, and two AL-31F engines. The blade numbers and the shaft speeds are estimates.
    t("MiG-29", models::MIG29, 5.0, 520.0, 4.0, Power::Jet, 29.0, 173.0),
    t("Su-33", models::SU33, 12.0, 520.0, 4.0, Power::Jet, 23.0, 170.0),
];

pub const F16: usize = 0;
pub const F15: usize = 1;
pub const A10: usize = 2;
pub const B52: usize = 3;
pub const KC135: usize = 4;
pub const C130: usize = 5;
pub const B747: usize = 6;
pub const B757: usize = 7;
pub const B737: usize = 8;
pub const ATR72: usize = 9;
pub const CESSNA: usize = 11;
pub const MIG29: usize = 12;
pub const SU33: usize = 13;
/// The first types: all that fly at height with the scenarios.
pub const HIGH: usize = 11;

/// A part that reflects: metres to the nose, to the right wing and up, and its share of the echo.
#[derive(Clone, Copy)]
struct Part {
    pos: [f64; 3],
    share: f64,
}

/// The parts of a type, with the heights from the mean height.
struct Body {
    parts: Vec<Part>,
    /// The parts from here on are on the lower side.
    under: usize,
    /// Mean height, metres.
    up: f64,
}

/// The upper and the lower side of each type.
static PARTS: LazyLock<Vec<Body>> = LazyLock::new(|| {
    TYPES
        .iter()
        .map(|t| {
            let m = &models::ALL[t.model];
            let (len, wide) = m.size();
            let step = (len / 55.0).clamp(0.35, 1.2);
            let n = 4;
            let (rows, cols) = ((len / step).ceil() as i32, (wide / step).ceil() as i32);
            let mut out = vec![];
            let mut under = 0;
            for side in 0..2 {
                under = out.len();
                for i in 0..rows {
                    for j in 0..cols {
                        // The strongest place in each square.
                        let mut best: Option<Part> = None;
                        for k in 0..n * n {
                            let at = |a: i32, b: i32, l: f64| (f64::from(a) + (f64::from(b) + 0.5) / f64::from(n)) * step - l / 2.0;
                            let (u, v) = (at(i, k / n, len), at(j, k % n, wide));
                            if let Some((h, rough)) = if side == 0 { m.at(u, v) } else { m.under(u, v) } {
                                let share = 0.02 + f64::from(rough).powi(2);
                                if best.is_none_or(|b| share > b.share) {
                                    best = Some(Part { pos: [-u, v, f64::from(h)], share });
                                }
                            }
                        }
                        out.extend(best);
                    }
                }
            }
            let up = out.iter().map(|p| p.pos[2]).sum::<f64>() / out.len() as f64;
            out.iter_mut().for_each(|p| p.pos[2] -= up);
            Body { parts: out, under, up }
        })
        .collect()
});

/// Unit vector of the line of sight (away from the radar) in the axes of the target: to the nose,
/// to the right, up. `phi`: the angle of the line of sight from the nose direction.
fn sight(phi: f64, el: f64) -> [f64; 3] {
    [phi.cos() * el.cos(), phi.sin() * el.cos(), el.sin()]
}

fn along(p: &[f64; 3], l: &[f64; 3]) -> f64 {
    p[0] * l[0] + p[1] * l[1] + p[2] * l[2]
}

/// The parts of a type that the radar sees from one direction. `el`: the elevation of the target, so
/// with a positive value the radar sees the lower side. The body hides parts behind it.
fn seen(kind: usize, phi: f64, el: f64) -> Vec<Part> {
    let m = &models::ALL[TYPES[kind].model];
    let body = &PARTS[kind];
    // To the radar, in the axes of the model. The line goes down when the radar is lower.
    let (du, dv, fall) = (phi.cos(), -phi.sin(), el.tan());
    let mut out: Vec<Part> = body
        .parts
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let (u, v, h) = (-p.pos[0], p.pos[1], p.pos[2] + body.up);
            // A thin part, as a wing, has a side that turns away from the radar. Its edges show a little.
            let away = if i < body.under { el } else { -el };
            let thin = m.solid(u, v).is_none_or(|s| s.1 - s.0 < 1.5);
            let turned = if thin && away > 0.0 { (1.0 - away / 0.14).max(0.06) } else { 1.0 };
            // The first metre is the part itself. The line can go through a thin wing between two
            // steps, so also look if it goes from one side of the body to the other.
            let over = i < body.under;
            let hidden = (3..130).any(|i| {
                let d = f64::from(i) * 0.4;
                let z = (h - d * fall) as f32;
                m.solid(u + du * d, v + dv * d).is_some_and(|s| z > s.0 + 0.4 && z < s.1 - 0.4 || if over { z < s.0 } else { z > s.1 })
            });
            Part { share: p.share * if hidden { 0.06 } else { turned }, ..*p }
        })
        .collect();
    // The radar cross-section of the type is that of what the radar sees.
    let sum: f64 = out.iter().map(|p| p.share).sum();
    out.iter_mut().for_each(|p| p.share /= sum);
    out
}

/// Range cells of the profiles.
#[derive(Clone, Copy, PartialEq, Debug)]
struct Cells {
    /// Resolution, cell size and number of cells.
    res: f64,
    dr: f64,
    n: usize,
}

impl Cells {
    fn new(lambda: f64, small: bool) -> Self {
        // The band is a tenth of the carrier at most.
        let limit = 1.3 * lambda / 0.2;
        let res = limit.max(if small { 0.3 } else { 0.5 });
        let dr = 0.6 * res;
        Self { res, dr, n: ((if small { 48.0 } else { 92.0 }) / dr) as usize }
    }
    fn width(&self) -> f64 {
        self.n as f64 * self.dr
    }
    /// Add an echo at a distance from the middle.
    fn add<T: std::ops::AddAssign + std::ops::Mul<f32, Output = T> + Copy>(&self, out: &mut [T], d: f64, v: T, power: bool) {
        let x = d / self.dr + self.n as f64 / 2.0 - 0.5;
        let c = x.round() as i64;
        for i in c - 3..=c + 3 {
            if i >= 0 && i < self.n as i64 {
                // The pulse after compression, with low sidelobes.
                let e = (i as f64 - x) * self.dr / self.res;
                let w = (-2.77 * e * e).exp() as f32;
                out[i as usize] += v * if power { w * w } else { w };
            }
        }
    }
}

const BURST: usize = 2048;
/// PRF of the burst for the engine lines, Hz.
pub const BURST_PRF: f64 = 20_480.0;

/// Lines of a type: frequency from the body line, and level relative to the body, dB.
fn lines(t: &Type, pace: f64) -> Vec<(f64, f64)> {
    let f = t.shaft * pace;
    let mut out = vec![];
    match t.power {
        Power::Jet => {
            for m in 1..=2 {
                for s in -2i32..=2 {
                    out.push((f * (f64::from(m) * t.blades + f64::from(s)), -19.0 - 7.0 * f64::from(m - 1) - 5.0 * f64::from(s.abs())));
                }
            }
        }
        Power::Propeller | Power::Rotor => {
            for m in 1..=10 {
                out.push((f * f64::from(m) * t.blades, -13.0 - 1.8 * f64::from(m)));
            }
        }
    }
    out
}

/// The engine lines in the echo of each pulse, for the radar that searches and tracks: frequency from the
/// body line with its sign (Hz), level relative to the body, and phase at the time 0. They are the lines
/// of the burst for the type, with the same view of the blades and the same engine speed. For a jet, they
/// are the blade rate and two times the blade rate, without the shaft lines beside them.
pub fn echo_lines(kind: usize, id: u32, aspect: f64) -> Vec<(f64, f32, f32)> {
    let Some(ty) = TYPES.get(kind) else { return vec![] };
    let look = blades(ty, aspect);
    if look <= 0.0 {
        return vec![];
    }
    let mut out = vec![];
    for (k, (f, level)) in lines(ty, pace(id)).into_iter().enumerate() {
        // A jet has five lines in each group, one shaft speed from each other. The filters of a search or a
        // track cannot separate them, and a lock on the group loses the target. Only the middle line is here.
        if ty.power == Power::Jet && k % 5 != 2 {
            continue;
        }
        for (j, side) in [-1.0, 1.0].into_iter().enumerate() {
            let a = look * 10f64.powf((level - if side < 0.0 { 2.0 } else { 0.0 }) / 20.0);
            // Each line has its own phase, and the phase stays the same for all time.
            let phase = (f64::from(id) * 0.754_877 + (2 * k + j) as f64 * 0.569_840).fract() * TAU;
            out.push((side * f, a as f32, phase as f32));
        }
    }
    out
}

/// A group of engine lines of the decided type: its place in the burst spectrum, Hz.
#[derive(Clone, Copy, Debug)]
pub struct Band {
    pub lo: f64,
    pub hi: f64,
    /// Multiple of the blade rate. 0: all lines of a propeller or a rotor.
    pub order: u8,
    /// The spectrum has a line in the group.
    pub found: bool,
    /// The group is farther than half the burst PRF, so it shows at a wrong place.
    pub folded: bool,
}

/// The groups of lines of a type at an engine speed, the part to show large, and its lines.
type Marks = (Vec<Band>, Option<(f64, f64)>, Vec<f64>);
fn bands(t: &Type, pace: f64, peaks: &[(f64, f32)]) -> Marks {
    let bin = BURST_PRF / BURST as f64;
    let (f, half) = (t.shaft * pace, BURST_PRF / 2.0);
    let fold = |v: f64| (v + half).rem_euclid(BURST_PRF) - half;
    let inside = |lo: f64, hi: f64| peaks.iter().filter(|p| p.0 > lo && p.0 < hi).count();
    let mut out = vec![];
    if t.power == Power::Jet {
        let w = 2.0 * f + 3.0 * bin;
        for m in 1..=2u8 {
            for side in [1.0, -1.0] {
                let real = side * f * f64::from(m) * t.blades;
                let c = fold(real);
                out.push(Band { lo: c - w, hi: c + w, order: m, found: inside(c - w, c + w) > 0, folded: real.abs() > half });
            }
        }
        let Some(b) = out.iter().find(|b| b.found && b.order == 1) else { return (out, None, vec![]) };
        let c = (b.lo + b.hi) / 2.0;
        (out.clone(), Some((b.lo - 0.5 * w, b.hi + 0.5 * w)), (-2..=2).map(|s| c + f64::from(s) * f).collect())
    } else {
        let rate = f * t.blades;
        for side in [1.0, -1.0] {
            let (a, b) = (rate - 3.0 * bin, (10.0 * rate + 3.0 * bin).min(half));
            let (lo, hi) = if side > 0.0 { (a, b) } else { (-b, -a) };
            out.push(Band { lo, hi, order: 0, found: inside(lo, hi) >= 3, folded: false });
        }
        let zoom = out[0].found.then(|| ((out[0].lo - rate).max(-half), (out[0].hi + rate).min(half)));
        (out, zoom, (1..=10).map(|m| f64::from(m) * rate).filter(|v| *v < half).collect())
    }
}

/// Each pilot uses a different engine speed.
fn pace(id: u32) -> f64 {
    0.97 + 0.06 * (f64::from(id) * 0.618).fract()
}

/// How well the radar sees the blades: 0 to 1.
fn blades(t: &Type, aspect: f64) -> f64 {
    if t.power == Power::Jet { ((aspect.cos().abs() - 0.35) / 0.55).clamp(0.0, 1.0) } else { 1.0 }
}

/// An ISAR image: columns across the line of sight, rows away from the radar, dB from the peak.
#[derive(Clone, Debug)]
pub struct Image {
    pub n: usize,
    pub px: f64,
    pub db: Vec<f32>,
    /// Resolution across the line of sight, and along it, metres.
    pub across: f64,
    pub res: f64,
    /// Direction of the nose in the image: to the right, and away from the radar.
    pub nose: (f64, f64),
}

/// What the window shows about the locked target.
#[derive(Clone, Debug, Default)]
pub struct Id {
    /// All types with their probability, the best first. Empty: no decision yet.
    pub guesses: Vec<(&'static str, f32)>,
    /// Measured range profile and the one of the best type, dB from the peak.
    pub profile: Vec<f32>,
    pub library: Vec<f32>,
    /// Length of the profile window, metres.
    pub window: f64,
    /// Spectrum of the engine burst, dB above its floor, from -PRF/2 to PRF/2. Empty: none.
    pub lines: Vec<f32>,
    /// The engine lines have a value for the decision.
    pub engine: bool,
    pub blade_rate: Option<f64>,
    /// The groups of lines of the first type, for the display.
    pub bands: Vec<Band>,
    /// The part of the spectrum to show large, Hz, and the lines that the type must have there.
    pub zoom: Option<(f64, f64)>,
    pub marks: Vec<f64>,
    /// The last image, and the time at which the radar made it.
    pub image: Option<Arc<Image>>,
    pub image_time: f64,
    /// Time of this result.
    pub now: f64,
    /// Angle that the target has turned in the image, degrees, and the angle that it needs.
    pub turned: f64,
    pub need: f64,
    pub aspect: f64,
    pub length: f64,
    pub time: f64,
    /// No Doppler in the mode: only the range profile works.
    pub simple: bool,
}

impl Id {
    /// The type, when the decision is safe.
    pub fn name(&self) -> Option<&'static str> {
        self.guesses.first().filter(|g| g.1 > 0.7).map(|g| g.0)
    }
}

struct Pulse {
    phi: f64,
    el: f64,
    time: f64,
    cells: Vec<C32>,
}

/// The state for one locked target.
/// The oldest pulse in an ISAR image, seconds. A target far away needs a long time to show another side.
const IMAGE_TIME: f64 = 45.0;

pub struct Ident {
    target: Option<u32>,
    lambda: f64,
    cells: Cells,
    pulses: VecDeque<Pulse>,
    /// Angle and time of the last pulse of the image, and the time of the last CPI.
    phi: f64,
    told: f64,
    seen: f64,
    /// Error of the aspect that the track gives.
    error: f64,
    visible: (f64, usize, Vec<Part>, f64),
    mean: Vec<f32>,
    weight: f32,
    spectrum: Vec<f32>,
    bursts: u32,
    /// The sideband sound: body level and engine view of the last burst, phases of the lines,
    /// filter, level, and the part of a pulse that is left.
    heard: (f64, f64),
    turns: Vec<C32>,
    filter: crate::sound::BandPass,
    loud: f32,
    left: f64,
    next: [f64; 3],
    score: Vec<f64>,
    looks: f64,
    began: f64,
    /// The time of the image that gave `shape`, and how much the image is like each type.
    shape: (f64, Vec<f64>),
    pub id: Option<Arc<Id>>,
    /// The longest time with no look that does not start the image again, seconds. A lock looks
    /// all the time. The beams to a track of a scan come some times each second, and some get no echo.
    pub gap: f64,
    planner: FftPlanner<f32>,
    rng: Rng,
}

impl Ident {
    pub fn new(seed: u64) -> Self {
        Self {
            target: None,
            lambda: 0.0,
            cells: Cells { res: 0.5, dr: 0.3, n: 300 },
            pulses: VecDeque::new(),
            phi: 0.0,
            told: 0.0,
            seen: 0.0,
            error: 0.0,
            visible: (9.0, 0, vec![], 0.0),
            mean: vec![],
            weight: 0.0,
            spectrum: vec![],
            bursts: 0,
            heard: (0.0, 0.0),
            turns: vec![],
            filter: Default::default(),
            loud: 0.0,
            left: 0.0,
            next: [0.0; 3],
            score: vec![],
            looks: 0.0,
            began: 0.0,
            shape: (0.0, vec![]),
            id: None,
            gap: 0.5,
            planner: FftPlanner::new(),
            rng: Rng::new(seed ^ 0x1d),
        }
    }

    pub fn stop(&mut self) {
        self.target = None;
        self.id = None;
    }

    fn start(&mut self, now: f64, id: u32, hw: &Hardware, phi: f64) {
        self.target = Some(id);
        self.lambda = hw.lambda;
        self.cells = Cells::new(hw.lambda, false);
        self.pulses.clear();
        (self.phi, self.told, self.seen) = (phi, now, now);
        self.error = f64::from(self.rng.cn().re) * 0.03;
        self.visible = (9.0, 0, vec![], 0.0);
        self.mean = vec![0.0; self.cells.n];
        self.weight = 0.0;
        self.spectrum = vec![];
        self.bursts = 0;
        self.turns.clear();
        self.loud = 0.0;
        self.next = [now + 0.3, now, now + 0.4];
        self.score = vec![0.0; TYPES.len()];
        self.looks = 0.0;
        self.began = now;
        self.shape = (0.0, vec![]);
        self.id = None;
    }

    #[allow(clippy::too_many_arguments)]
    /// The last `dt` seconds of a lock. `coherent`: the mode measures Doppler.
    pub fn step(&mut self, now: f64, dt: f64, t: &Target, l: &Look, hw: &Hardware, air: f64, coherent: bool) {
        // Angle of the line of sight, away from the radar, from the nose.
        let phi = wrap(l.az - t.heading);
        if self.target != Some(t.id) || self.lambda != hw.lambda {
            self.start(now, t.id, hw, phi);
        }
        let ty = &TYPES[t.kind];
        if self.visible.1 != t.kind || wrap(self.visible.0 - phi).abs() > 0.05 || (self.visible.3 - l.el).abs() > 0.02 {
            self.visible = (phi, t.kind, seen(t.kind, phi, l.el), l.el);
        }
        // An echo of one square metre has this strength for a time `s` on the target.
        const DUTY: f64 = 0.05;
        let unit = |s: f64| hw.snr1(DUTY * s) * air / l.range.powi(4);
        let rcs = t.rcs * (1.0 + 4.0 * l.aspect.sin().powi(8));
        let cells = self.cells;
        let profile = |rng: &mut Rng, parts: &[Part], phi: f64, lambda: f64, s: f64| {
            let sight = sight(phi, l.el);
            let mut out = vec![C32::default(); cells.n];
            for p in parts {
                let d = along(&p.pos, &sight);
                let a = (p.share * rcs).sqrt();
                cells.add(&mut out, d, C32::from_polar(a as f32, (-2.0 * TAU * d / lambda % TAU) as f32), false);
            }
            let noise = (1.0 / unit(s)).sqrt() as f32;
            out.iter_mut().for_each(|v| *v += rng.cn() * noise);
            out
        };
        // Range profile: the carrier changes from pulse to pulse, so the parts add as power.
        for _ in 0..4 {
            let lambda = hw.lambda * (1.0 + 0.06 * (f64::from(self.rng.f32()) - 0.5));
            let p = profile(&mut self.rng, &self.visible.2, phi, lambda, dt / 4.0);
            let k = (dt / 4.0 / 0.8) as f32;
            self.weight = (self.weight + k).min(1.0);
            let k = (k / self.weight).min(1.0);
            self.mean.iter_mut().zip(&p).for_each(|(m, v)| *m += (v.norm_sqr() - *m) * k);
        }
        // ISAR: one pulse for each small step of the angle.
        if coherent {
            let step = hw.lambda / (2.0 * cells.width());
            // After a break, the radar does not know how the target turned.
            if now - self.seen > self.gap {
                self.pulses.clear();
                (self.phi, self.told) = (phi, now);
            }
            // From the last pulse of the image, not from the last CPI: a slow turn also adds up.
            let last = self.phi;
            let go = wrap(phi - last);
            if self.pulses.len() > 1 && go * wrap(last - self.pulses[0].phi) < 0.0 {
                // The target turns back: start again.
                self.pulses.clear();
            }
            let n = ((go.abs() / step) as usize).min(300);
            for i in 1..=n {
                let a = last + go.signum() * step * i as f64;
                // The radar adds all echoes since the last pulse of the image.
                let c = profile(&mut self.rng, &self.visible.2, a, hw.lambda, (now - self.told).max(dt) / n as f64);
                self.pulses.push_back(Pulse { phi: a, el: l.el, time: now, cells: c });
            }
            if n > 0 {
                (self.phi, self.told) = (wrap(last + go.signum() * step * n as f64), now);
            }
            let most = (self.need() / step) as usize;
            while self.pulses.len() > most || self.pulses.front().is_some_and(|p| now - p.time > IMAGE_TIME) {
                self.pulses.pop_front();
            }
            if now >= self.next[1] {
                self.next[1] = now + 0.5;
                self.burst(ty, t, l.aspect, rcs * unit(0.5));
            }
        } else {
            self.pulses.clear();
            (self.phi, self.told) = (phi, now);
            self.spectrum.clear();
        }
        self.seen = now;
        if now >= self.next[0] {
            self.next[0] = now + 0.3;
            self.decide(now, phi, l, coherent);
        }
    }

    /// Angle for an image that is as fine across as it is along the line of sight.
    fn need(&self) -> f64 {
        1.3 * self.lambda / (2.0 * self.cells.res)
    }

    /// The samples of one burst, and their spectrum. `snr`: energy of the body in the burst.
    fn burst(&mut self, ty: &Type, t: &Target, aspect: f64, snr: f64) {
        let look = blades(ty, aspect);
        let pace = pace(t.id);
        let mut x: Vec<C32> = (0..BURST).map(|_| self.rng.cn()).collect();
        let body = (snr / BURST as f64).sqrt();
        self.heard = (body, look);
        x.iter_mut().for_each(|v| *v += C32::new(body as f32, 0.0));
        for (f, level) in lines(ty, pace) {
            for side in [-1.0, 1.0] {
                // The two sides are not the same.
                let a = body * look * 10f64.powf((level - if side < 0.0 { 2.0 } else { 0.0 }) / 20.0);
                let turn = C32::from_polar(1.0, (TAU * side * f / BURST_PRF % TAU) as f32);
                let mut z = self.rng.cn();
                z *= a as f32 / z.norm().max(1e-6);
                for v in &mut x {
                    *v += z;
                    z *= turn;
                }
            }
        }
        for (v, w) in x.iter_mut().zip(crate::dsp::window(BURST)) {
            *v *= w;
        }
        self.planner.plan_fft_forward(BURST).process(&mut x);
        let p: Vec<f32> = (0..BURST).map(|i| x[(i + BURST / 2) % BURST].norm_sqr()).collect();
        if self.spectrum.len() == BURST {
            self.spectrum.iter_mut().zip(&p).for_each(|(a, b)| *a += (b - *a) * 0.25);
        } else {
            self.spectrum = p;
        }
        self.bursts += 1;
    }

    /// The sound of the marked sideband: the samples of a continuous burst with the same engine
    /// lines and noise as in `burst`, and a filter that keeps only the sideband. A notch removes the
    /// body line, so it is not made here. None: no lines found.
    pub fn sideband(&mut self, dt: f64, kind: usize, id: u32) -> Option<crate::sound::Echo> {
        let (lo, hi) = self.id.as_ref()?.zoom.filter(|_| !self.spectrum.is_empty())?;
        let want = dt * BURST_PRF + self.left;
        let n = want as usize;
        self.left = want - n as f64;
        if n == 0 {
            return None;
        }
        let (body, look) = self.heard;
        let mut x: Vec<C32> = (0..n).map(|_| self.rng.cn()).collect();
        let list = lines(&TYPES[kind], pace(id));
        if self.turns.len() != 2 * list.len() {
            self.turns = (0..2 * list.len()).map(|_| C32::from_polar(1.0, self.rng.f32() * TAU as f32)).collect();
        }
        for (i, z) in self.turns.iter_mut().enumerate() {
            let (f, level) = list[i / 2];
            let side = if i % 2 == 0 { -1.0 } else { 1.0 };
            let a = (body * look * 10f64.powf((level - if side < 0.0 { 2.0 } else { 0.0 }) / 20.0)) as f32;
            let turn = C32::from_polar(1.0, (TAU * side * f / BURST_PRF % TAU) as f32);
            for v in &mut x {
                *v += *z * a;
                *z *= turn;
            }
            *z /= z.norm();
        }
        let half = (hi - lo) / 2.0;
        self.filter.run(&mut x, (lo + hi) / 2.0 / BURST_PRF, half / BURST_PRF);
        // A steady level: the sideband is much weaker than the body echo.
        let p = x.iter().map(|v| v.norm_sqr()).sum::<f32>() / n as f32;
        self.loud = if self.loud == 0.0 { p } else { self.loud + (p - self.loud) * (dt / 0.3).min(1.0) as f32 };
        let k = 1.5 / self.loud.max(1e-12).sqrt();
        x.iter_mut().for_each(|v| *v *= k);
        Some(crate::sound::Echo { iq: x, prf: BURST_PRF, shift: Some(0.0), pitch: 250.0 + half, level: false })
    }

    /// The expected power in each cell for a type.
    fn library(&self, kind: usize, phi: f64, el: f64) -> Vec<f32> {
        let sight = sight(phi, el);
        let mut out = vec![0f32; self.cells.n];
        for p in seen(kind, phi, el) {
            self.cells.add(&mut out, along(&p.pos, &sight), p.share as f32, true);
        }
        out
    }

    fn decide(&mut self, now: f64, phi: f64, l: &Look, coherent: bool) {
        // Remove the noise from the profile.
        let floor = {
            let mut v = self.mean.clone();
            v.sort_by(f32::total_cmp);
            v[v.len() / 5]
        };
        let clean: Vec<f32> = self.mean.iter().map(|v| (v - 1.3 * floor).max(0.0)).collect();
        let top = clean.iter().copied().fold(0.0, f32::max);
        // Length: from the first to the last cell with an echo.
        let on: Vec<usize> = (0..clean.len()).filter(|i| clean[*i] > (0.004 * top).max(1.2 * floor)).collect();
        let extent = on.last().zip(on.first()).map_or(0.0, |(a, b)| (a - b) as f64 * self.cells.dr);
        if extent > 0.0 && extent < 24.0 && self.cells.n as f64 * self.cells.dr > 60.0 && now > self.began + 0.8 {
            // A small target: finer cells.
            let small = Cells::new(self.lambda, true);
            self.cells = small;
            self.mean = vec![0.0; small.n];
            self.weight = 0.0;
            self.pulses.clear();
            return;
        }
        let believed = phi + self.error;
        let root = |v: &[f32]| v.iter().map(|v| v.max(0.0).sqrt()).collect::<Vec<f32>>();
        let got = root(&clean);
        let own: f32 = got.iter().map(|v| v * v).sum::<f32>().sqrt().max(1e-20);
        let library: Vec<Vec<f32>> = (0..TYPES.len()).map(|k| self.library(k, believed, l.el)).collect();
        // The middle of the target is not known well, so shift the profile.
        let reach = (4.0 / self.cells.dr) as i64;
        let alike: Vec<f64> = library
            .iter()
            .map(|p| {
                let p = root(p);
                let e = p.iter().map(|v| v * v).sum::<f32>().sqrt().max(1e-20);
                (-reach..=reach)
                    .map(|s| got.iter().enumerate().filter_map(|(i, v)| p.get((i as i64 + s) as usize).map(|q| q * v)).sum::<f32>() / e / own)
                    .fold(0.0, f32::max)
                    .into()
            })
            .collect();
        let (excess, peaks) = self.peaks();
        let engine = coherent && peaks.len() >= 3;
        let fits: Vec<(f64, f64)> = TYPES.iter().map(|t| if engine { Self::fit(t, &peaks) } else { (0.0, 1.0) }).collect();
        // A sharp image shows the shape of the aircraft: compare it with the shape of each type.
        let had = self.id.as_ref().and_then(|i| i.image.clone().map(|m| (m, i.image_time)));
        match &had {
            Some((m, t)) if m.across < 3.0 && now - t < 20.0 => {
                if self.shape.0 != *t || self.shape.1.is_empty() {
                    self.shape = (*t, self.shapes(m, l.el));
                }
            }
            _ => self.shape.1.clear(),
        }
        // Evidence grows with the time, up to a limit: the errors are not independent.
        let strong = top > 4.0 * floor;
        if strong || engine {
            self.looks = (self.looks + 1.0).min(8.0);
            for (i, s) in self.score.iter_mut().enumerate() {
                let v = if strong { 45.0 * alike[i] } else { 0.0 } + 14.0 * fits[i].0 + 60.0 * self.shape.1.get(i).copied().unwrap_or(0.0);
                *s += (v - *s) / self.looks;
            }
        }
        let sure = (self.looks / 5.0).min(1.0);
        let best = self.score.iter().copied().fold(f64::MIN, f64::max);
        let e: Vec<f64> = self.score.iter().map(|s| ((s - best) * sure).exp()).collect();
        let sum: f64 = e.iter().sum();
        let mut guesses: Vec<(usize, f32)> = e.iter().enumerate().map(|(i, v)| (i, (v / sum) as f32)).collect();
        guesses.sort_by(|a, b| b.1.total_cmp(&a.1));
        let first = guesses[0].0;
        let level = |v: &[f32]| {
            let m = v.iter().copied().fold(1e-20, f32::max);
            v.iter().map(|x| db(x / m).max(-40.0)).collect::<Vec<f32>>()
        };
        let turned = self.pulses.back().zip(self.pulses.front()).map_or(0.0, |(a, b)| wrap(a.phi - b.phi).abs());
        let image = if now >= self.next[2] && self.pulses.len() >= 24 && now - self.told < self.gap.max(2.0) {
            self.next[2] = now + 0.45;
            // A short turn after a good image does not replace it.
            let new = self.image();
            match had {
                Some((old, t)) if new.across > 1.5 * old.across && now - t < 15.0 => Some((old, t)),
                _ => Some((Arc::new(new), now)),
            }
        } else {
            had
        };
        let (bands, zoom, marks) = if engine { bands(&TYPES[first], fits[first].1, &peaks) } else { (vec![], None, vec![]) };
        self.id = Some(Arc::new(Id {
            bands,
            zoom,
            marks,
            guesses: if self.looks > 1.0 { guesses.iter().map(|g| (TYPES[g.0].name, g.1)).collect() } else { vec![] },
            profile: level(&clean),
            library: level(&library[first]),
            window: self.cells.width(),
            lines: excess,
            engine,
            blade_rate: engine.then(|| TYPES[first].blade_rate() * fits[first].1),
            image_time: image.as_ref().map_or(now, |i| i.1),
            image: image.map(|i| i.0),
            now,
            turned: turned.to_degrees(),
            need: self.need().to_degrees(),
            aspect: l.aspect.to_degrees(),
            // From the side, the wings add to the profile.
            length: if l.aspect.cos().abs() > 0.8 { extent / l.aspect.cos().abs() } else { 0.0 },
            time: now - self.began,
            simple: !coherent,
        }));
    }

    /// How much an image is like each type, 0 to 1: the image in cells of 2 m, against the parts of the
    /// type in the same view. The radar does not know the middle of the target well, so it tries shifts.
    fn shapes(&self, m: &Image, el: f64) -> Vec<f64> {
        const Q: f64 = 2.0;
        let wide = m.n as f64 * m.px;
        let n = (wide / Q).ceil() as usize;
        let mut got = vec![0f32; n * n];
        for (i, v) in m.db.iter().enumerate() {
            let (x, y) = (((i % m.n) as f64 + 0.5) * m.px / Q, ((i / m.n) as f64 + 0.5) * m.px / Q);
            got[(y as usize).min(n - 1) * n + (x as usize).min(n - 1)] += 10f32.powf(v / 10.0);
        }
        // Remove the noise and the sidelobes.
        let mut sorted = got.clone();
        sorted.sort_by(f32::total_cmp);
        let floor = 2.0 * sorted[sorted.len() / 2];
        let root = |v: &mut Vec<f32>| {
            v.iter_mut().for_each(|x| *x = x.max(0.0).sqrt());
            let e = v.iter().map(|x| x * x).sum::<f32>().sqrt().max(1e-20);
            v.iter_mut().for_each(|x| *x /= e);
        };
        got.iter_mut().for_each(|v| *v -= floor);
        root(&mut got);
        // The angle of the line of sight in the image, with the error of the track.
        let phi = (-m.nose.0).atan2(m.nose.1) + self.error;
        let (c, s) = (phi.cos(), phi.sin());
        (0..TYPES.len())
            .map(|k| {
                let mut lib = vec![0f32; n * n];
                for p in seen(k, phi, el) {
                    // Across to the right, and away from the radar. The first row is far.
                    let x = (-p.pos[0] * s + p.pos[1] * c + wide / 2.0) / Q - 0.5;
                    let y = (wide / 2.0 - (p.pos[0] * c + p.pos[1] * s + p.pos[2] * el.tan())) / Q - 0.5;
                    let (i, j) = (y.floor(), x.floor());
                    for (di, dj) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
                        let (a, b) = (i as i64 + di, j as i64 + dj);
                        if a >= 0 && b >= 0 && (a as usize) < n && (b as usize) < n {
                            let w = (1.0 - (y - a as f64).abs()) * (1.0 - (x - b as f64).abs());
                            lib[a as usize * n + b as usize] += (p.share * w) as f32;
                        }
                    }
                }
                root(&mut lib);
                let mut best = 0f32;
                for dy in -3i64..=3 {
                    for dx in -3i64..=3 {
                        let mut sum = 0.0;
                        for a in dy.max(0)..(n as i64 + dy.min(0)) {
                            for b in dx.max(0)..(n as i64 + dx.min(0)) {
                                sum += got[(a * n as i64 + b) as usize] * lib[((a - dy) * n as i64 + b - dx) as usize];
                            }
                        }
                        best = best.max(sum);
                    }
                }
                f64::from(best)
            })
            .collect()
    }

    /// The burst spectrum above its floor, dB, and its lines: frequency and strength.
    fn peaks(&self) -> (Vec<f32>, Vec<(f64, f32)>) {
        if self.spectrum.is_empty() {
            return (vec![], vec![]);
        }
        let mut v = self.spectrum.clone();
        v.sort_by(f32::total_cmp);
        let floor = v[v.len() / 2];
        let e: Vec<f32> = self.spectrum.iter().map(|p| db(p / floor)).collect();
        // Few bursts give a rough floor, so the limit is higher.
        let limit = 6.5 + 6.0 / self.bursts.max(1) as f32;
        let half = BURST as i64 / 2;
        let list = (3..BURST - 3)
            .filter(|i| (*i as i64 - half).abs() > 2 && e[*i] > limit && (1..=2).all(|d| e[*i] >= e[i - d] && e[*i] > e[i + d]))
            .map(|i| ((i as i64 - half) as f64 * BURST_PRF / BURST as f64, e[i] - limit + 3.0))
            .collect();
        (e, list)
    }

    /// How well the lines of a type agree with the peaks: 0 to 1, and the engine speed.
    fn fit(t: &Type, peaks: &[(f64, f32)]) -> (f64, f64) {
        let bin = BURST_PRF / BURST as f64;
        let all: f32 = peaks.iter().map(|p| p.1).sum();
        let main = if t.power == Power::Jet { 3 } else { 6 };
        let mut best = (0.0, 1.0);
        for i in -20..=20 {
            let pace = 1.0 + f64::from(i) * 0.002;
            let mut want = lines(t, pace);
            want.sort_by(|a, b| b.1.total_cmp(&a.1));
            want.retain(|l| l.0 > 2.5 * bin);
            let near = |f: f64| peaks.iter().filter(|p| (p.0.abs() - f).abs() < 1.1 * bin).map(|p| p.1).sum::<f32>();
            let hit: f32 = peaks.iter().filter(|p| want.iter().any(|l| (p.0.abs() - l.0).abs() < 1.1 * bin)).map(|p| p.1).sum();
            let found = want.iter().take(main).filter(|l| near(l.0) > 0.0).count();
            let (a, b) = (f64::from(hit / all), found as f64 / main as f64);
            let q = 2.0 * a * b / (a + b).max(1e-9);
            if q > best.0 {
                best = (q, pace);
            }
        }
        best
    }

    /// Image from the pulses: add each pulse at each pixel with the correct phase.
    fn image(&self) -> Image {
        let c = self.cells;
        let px = 0.8 * c.res;
        let n = (c.width() / px) as usize;
        let mid = self.pulses[self.pulses.len() / 2].phi;
        let (first, last) = (self.pulses[0].phi, self.pulses[self.pulses.len() - 1].phi);
        let k = 2.0 * TAU / self.lambda;
        let w = crate::dsp::window(self.pulses.len());
        // The pulses in the axes of the image: across to the right, and away.
        let looks: Vec<(f64, f64)> = self.pulses.iter().map(|p| (p.el.cos() * wrap(p.phi - mid).sin(), p.el.cos() * wrap(p.phi - mid).cos())).collect();
        let mut power = vec![0f32; n * n];
        crate::sar::share(&mut power, n, |a, part| {
            for (i, row) in part.chunks_mut(n).enumerate() {
                // The first row is far from the radar.
                let y = (n as f64 / 2.0 - 0.5 - (a + i) as f64) * px;
                let mut sum = vec![C32::default(); n];
                for ((p, l), w) in self.pulses.iter().zip(&looks).zip(&w) {
                    let d0 = y * l.1 - (n as f64 / 2.0 - 0.5) * px * l.0;
                    let mut z = C32::from_polar(*w, (k * d0 % TAU) as f32);
                    let turn = C32::from_polar(1.0, (k * px * l.0 % TAU) as f32);
                    let (mut x, dx) = (d0 / c.dr + c.n as f64 / 2.0 - 0.5, px * l.0 / c.dr);
                    for o in &mut sum {
                        if x >= 0.0 && x < (c.n - 1) as f64 {
                            let (j, f) = (x as usize, x.fract() as f32);
                            *o += (p.cells[j] * (1.0 - f) + p.cells[j + 1] * f) * z;
                        }
                        z *= turn;
                        x += dx;
                    }
                }
                row.iter_mut().zip(&sum).for_each(|(o, s)| *o = s.norm_sqr());
            }
        });
        let top = power.iter().copied().fold(1e-20, f32::max);
        let across = 1.3 * self.lambda / (2.0 * wrap(last - first).abs().max(1e-6));
        // The nose is at the angle -phi from the line of sight.
        Image { n, px, db: power.iter().map(|v| db(v / top)).collect(), across, res: c.res, nose: (-mid.sin(), mid.cos()) }
    }
}

/// The type with this name.
pub fn find(name: &str) -> Option<usize> {
    TYPES.iter().position(|t| t.name.eq_ignore_ascii_case(name))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A radar below the aircraft sees the engines below the wings. From above, the wing hides them.
    #[test]
    fn engines_show_from_below() {
        for (name, engine) in [("757", 6.6), ("737", 4.9), ("KC-135", 8.3)] {
            let k = find(name).unwrap();
            let m = &models::ALL[TYPES[k].model];
            // Lower parts of an engine where the top is the wing: as high as the wing beside it.
            let below = |p: &Part| {
                let (u, v) = (-p.pos[0], p.pos[1].abs());
                let wing = |v: f64| m.solid(u, v).map_or(-9.0, |s| s.1);
                (v - engine).abs() < 1.0 && (wing(engine + 1.8) - wing(v)).abs() < 0.6 && m.solid(u, v).is_some_and(|s| s.1 - s.0 > 1.2 && f64::from(s.0) > p.pos[2] + PARTS[k].up - 0.3)
            };
            // The line of sight goes to the left side of the aircraft, so that the engine at the right (positive) is far.
            let part = |el: f64, side: f64| seen(k, 1.0, el).iter().filter(|p| below(p) && p.pos[1] * side > 0.0).map(|p| p.share).sum::<f64>() * 100.0;
            let v = [-0.5, 0.04, 0.5].map(|el| [part(el, -1.0), part(el, 1.0)]);
            println!("{name}: near and far engine below the wing, percent of the echo: from above {:.2?}, almost level {:.2?}, from below {:.2?}", v[0], v[1], v[2]);
            assert!(v[2][0] > 0.1 && v[2][1] > 0.1);
            assert!(v[0][0] < 0.35 * v[2][0] && v[0][1] < 0.35 * v[2][1]);
            assert!(v[1][0] > 0.5 * v[2][0]);
        }
    }
}
