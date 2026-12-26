//! The sounds: the echo of the tracked gate, the PRF tone of a warning receiver, and the
//! steps of the dish motors.
//! The echo sound is the real I/Q signal of one range gate, moved into the audio band. In a scan, it
//! has only the echoes that the radar detects.

use crate::dsp::C32;
use crate::servo::Click;
use std::f64::consts::TAU;

/// The samples of one range gate in one CPI.
pub struct Echo {
    pub iq: Vec<C32>,
    pub prf: f64,
    /// Doppler frequency to move to the pitch. None: amplitude only (pulse mode).
    pub shift: Option<f64>,
    pub pitch: f64,
    /// The loudness follows the power of the samples: the noise in one Doppler filter has a power of 1.
    /// If not, a level control makes all echoes almost the same.
    pub level: bool,
}

/// What the warning receiver hears in one CPI.
#[derive(Clone, Copy)]
pub struct Tone {
    pub hz: f64,
    pub level: f32,
}

/// Low-pass filter, second order (bilinear, Butterworth).
#[derive(Clone, Copy, Default)]
struct Low {
    z1: C32,
    z2: C32,
}

impl Low {
    fn run(&mut self, x: C32, k: [f32; 3]) -> C32 {
        let [b, a1, a2] = k;
        let y = x * b + self.z1;
        self.z1 = x * (2.0 * b) - y * a1 + self.z2;
        self.z2 = x * b - y * a2;
        y
    }
    fn design(fc: f64, fs: f64) -> [f32; 3] {
        let t = (std::f64::consts::PI * (fc / fs).min(0.45)).tan();
        let d = 1.0 + std::f64::consts::SQRT_2 * t + t * t;
        [(t * t / d) as f32, (2.0 * (t * t - 1.0) / d) as f32, ((1.0 - std::f64::consts::SQRT_2 * t + t * t) / d) as f32]
    }
}

/// Keeps one band of a signal and moves its centre to 0 Hz.
#[derive(Default)]
pub struct BandPass {
    phase: f64,
    lp: [Low; 3],
}

impl BandPass {
    /// `centre` and `half` (half width) are relative to the sample rate.
    pub fn run(&mut self, x: &mut [C32], centre: f64, half: f64) {
        let k = Low::design(half, 1.0);
        for v in x {
            *v *= C32::from_polar(1.0, -self.phase as f32);
            self.phase = (self.phase + TAU * centre).rem_euclid(TAU);
            for l in &mut self.lp {
                *v = l.run(*v, k);
            }
        }
    }
}

pub struct Synth {
    rate: f64,
    /// Output samples owed by the CPIs so far.
    owed: f64,
    shift_phase: f64,
    pitch_phase: f64,
    pitch: f64,
    lp: [Low; 2],
    out_lp: [Low; 2],
    last: C32,
    level: f32,
    buzz: f64,
    buzz_level: f32,
    /// Resonances of the motor body and the pedestal.
    body: [[f32; 2]; 3],
    hit: f32,
}

impl Synth {
    pub fn new(rate: f64) -> Self {
        Self {
            rate,
            owed: 0.0,
            shift_phase: 0.0,
            pitch_phase: 0.0,
            pitch: 500.0,
            lp: Default::default(),
            out_lp: Default::default(),
            last: C32::default(),
            level: 1.0,
            buzz: 0.0,
            buzz_level: 0.0,
            body: [[0.0; 2]; 3],
            hit: 0.0,
        }
    }

    /// Append the sound of one CPI: (echo, tone, motors) samples.
    pub fn render(&mut self, e: &Echo, t: &Tone, clicks: &[Click], out: &mut Vec<[f32; 3]>) {
        let n = e.iq.len();
        // Move the line to 0 Hz and filter at the pulse rate.
        let k = Low::design(3500.0, e.prf);
        let wide = e.prf < 9000.0;
        let step = TAU * e.shift.unwrap_or(0.0) / e.prf;
        let mut base = Vec::with_capacity(n + 1);
        base.push(self.last);
        for v in &e.iq {
            let mut x = match e.shift {
                Some(_) => v * C32::from_polar(1.0, -self.shift_phase as f32),
                None => C32::new(v.norm(), 0.0),
            };
            self.shift_phase = (self.shift_phase + step).rem_euclid(TAU);
            if !wide {
                for l in &mut self.lp {
                    x = l.run(x, k);
                }
            }
            base.push(x);
        }
        self.last = base[n];
        let want = n as f64 / e.prf * self.rate + self.owed;
        let count = want as usize;
        self.owed = want - count as f64;
        let ko = Low::design(5000.0, self.rate);
        let harmonics = (7000.0 / t.hz).floor().max(1.0);
        let mut knock = vec![0f32; count];
        for c in clicks {
            let i = (c.t * self.rate) as usize;
            if i < count {
                knock[i] += c.level;
            }
        }
        // Frequency, decay time and level of each resonance.
        let body = [(310.0, 0.012, 0.10), (1150.0, 0.004, 0.10), (2700.0, 0.0015, 0.08)].map(|(f, t, g): (f64, f64, f32)| {
            let r = (-1.0 / (t * self.rate)).exp();
            let w = TAU * f / self.rate;
            ((2.0 * r * w.cos()) as f32, (-r * r) as f32, g)
        });
        for (i, hit) in knock.iter().enumerate() {
            let mut m = 0.0;
            // The difference: a step gives a force and no constant push.
            let kick = hit - self.hit;
            self.hit = *hit;
            for (z, (a, b, g)) in self.body.iter_mut().zip(body) {
                let y = kick + a * z[0] + b * z[1];
                *z = [y, z[0]];
                m += y * g;
            }
            let x = (i as f64 / count as f64) * n as f64;
            let (a, f) = (x as usize, x.fract() as f32);
            let mut v = base[a] + (base[a + 1] - base[a]) * f;
            // Level control: a strong echo is louder, but only a little.
            let p = v.norm_sqr();
            let c = if p > self.level { 0.004 } else { 0.0002 };
            self.level += c * (p - self.level);
            // 10 dB more echo is 7 dB more sound, up to an echo of 45 dB.
            v *= if e.level { 0.016 * self.level.max(0.3).powf(-0.15) * (3e4 / self.level.max(3e4)).powf(0.35) } else { 0.16 * self.level.max(1e-3).powf(-0.40) };
            if e.level && (e.pitch - self.pitch).abs() > 150.0 {
                self.pitch = e.pitch;
            }
            self.pitch += 0.0005 * (e.pitch - self.pitch);
            self.pitch_phase = (self.pitch_phase + TAU * self.pitch / self.rate).rem_euclid(TAU);
            // Pulse mode: the boxcar video at the pulse rate. The other modes: a shifted line.
            let y = match e.shift {
                Some(_) => (v * C32::from_polar(1.0, self.pitch_phase as f32)).re,
                None => {
                    let s = (x.fract() < 0.25) as u8 as f32;
                    v.re * (s - 0.25) * 1.5
                }
            };
            let mut y = C32::new(if e.level { y.tanh() } else { y }, 0.0);
            y = self.out_lp[0].run(y, ko);
            // Band-limited pulse train.
            self.buzz = (self.buzz + t.hz / self.rate).fract();
            let th = std::f64::consts::PI * self.buzz;
            let b = if th.sin().abs() < 1e-6 {
                1.0
            } else {
                (((2.0 * harmonics + 1.0) * th).sin() / th.sin() - 1.0) / (2.0 * harmonics)
            };
            self.buzz_level += 0.002 * (t.level * t.level - self.buzz_level);
            let z = self.out_lp[1].run(C32::new(b as f32 * self.buzz_level * 0.5, 0.0), ko);
            out.push([y.re.clamp(-1.0, 1.0), z.re, m.clamp(-1.0, 1.0)]);
        }
    }
}
