//! Small signal processing helpers: random numbers, windows, FFT plans, resampling.

use rustfft::{Fft, FftPlanner, num_complex::Complex32};
use std::collections::HashMap;
use std::sync::Arc;

pub type C32 = Complex32;

/// xorshift64* generator with a Box-Muller normal output.
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    pub fn u64(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    /// Uniform, 0 to 1 (never 0).
    pub fn f32(&mut self) -> f32 {
        ((self.u64() >> 41) as f32 + 0.5) / (1u64 << 23) as f32
    }
    /// Circular complex normal value with a mean power of 1.
    pub fn cn(&mut self) -> C32 {
        let r = (-self.f32().ln()).sqrt();
        let (s, c) = (std::f32::consts::TAU * self.f32()).sin_cos();
        C32::new(r * c, r * s)
    }
}

/// Four-term Blackman-Harris window (sidelobes at -92 dB), scaled so that white noise
/// with a power of 1 for each sample gives a power of 1 in each FFT bin.
pub fn window(n: usize) -> Vec<f32> {
    let w: Vec<f32> = (0..n)
        .map(|i| {
            let x = std::f32::consts::TAU * (i as f32 + 0.5) / n as f32;
            0.35875 - 0.48829 * x.cos() + 0.14128 * (2.0 * x).cos() - 0.01168 * (3.0 * x).cos()
        })
        .collect();
    let e = w.iter().map(|v| v * v).sum::<f32>().sqrt();
    w.iter().map(|v| v / e).collect()
}

#[derive(Default)]
pub struct Plans {
    fwd: HashMap<usize, Arc<dyn Fft<f32>>>,
    inv: HashMap<usize, Arc<dyn Fft<f32>>>,
    win: HashMap<usize, Arc<Vec<f32>>>,
    scratch: Vec<C32>,
}

impl Plans {
    pub fn fwd(&mut self, buf: &mut [C32], n: usize) {
        let f = self.fwd.entry(n).or_insert_with(|| FftPlanner::new().plan_fft_forward(n)).clone();
        self.scratch.resize(f.get_inplace_scratch_len(), C32::default());
        f.process_with_scratch(buf, &mut self.scratch);
    }
    pub fn inv(&mut self, buf: &mut [C32], n: usize) {
        let f = self.inv.entry(n).or_insert_with(|| FftPlanner::new().plan_fft_inverse(n)).clone();
        self.scratch.resize(f.get_inplace_scratch_len(), C32::default());
        f.process_with_scratch(buf, &mut self.scratch);
    }
    pub fn window(&mut self, n: usize) -> Arc<Vec<f32>> {
        self.win.entry(n).or_insert_with(|| Arc::new(window(n))).clone()
    }
}

/// Resample a row to `n` pixels. Many inputs in one pixel: the strongest one wins, so
/// that a narrow line does not alias away. Few inputs: linear interpolation.
pub fn resample(src: &[f32], n: usize) -> Vec<f32> {
    let m = src.len();
    if m == 0 || n == 0 {
        return vec![0.0; n];
    }
    let k = m as f32 / n as f32;
    (0..n)
        .map(|i| {
            if k > 1.0 {
                let a = (i as f32 * k) as usize;
                let b = (((i + 1) as f32 * k).ceil() as usize).clamp(a + 1, m);
                src[a.min(m - 1)..b].iter().copied().fold(f32::MIN, f32::max)
            } else {
                let x = ((i as f32 + 0.5) * k - 0.5).clamp(0.0, (m - 1) as f32);
                let a = x as usize;
                let b = (a + 1).min(m - 1);
                src[a] + (src[b] - src[a]) * (x - a as f32)
            }
        })
        .collect()
}

pub fn db(p: f32) -> f32 {
    10.0 * p.max(1e-12).log10()
}

/// Wrap to -pi..pi.
pub fn wrap(a: f64) -> f64 {
    (a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
}

/// Shortest signed distance on a circle with circumference `m`.
pub fn circ(d: f64, m: f64) -> f64 {
    (d + m / 2.0).rem_euclid(m) - m / 2.0
}

/// Angles from the beam axis to a direction, in azimuth (across) and elevation. High up, one
/// degree of azimuth is much less than one degree across the beam.
pub fn off_beam(beam: (f64, f64), az: f64, el: f64) -> (f64, f64) {
    let (sd, cd) = wrap(az - beam.0).sin_cos();
    let ((se, ce), (sb, cb)) = (el.sin_cos(), beam.1.sin_cos());
    let (x, y, z) = (ce * sd, se * cb - ce * sb * cd, se * sb + ce * cb * cd);
    let h = x.hypot(y);
    let k = if h < 1e-12 { 1.0 } else { h.atan2(z) / h };
    (x * k, y * k)
}

/// The opposite of `off_beam`: azimuth and elevation of a direction near the beam axis.
pub fn on_beam(beam: (f64, f64), across: f64, up: f64) -> (f64, f64) {
    let h = across.hypot(up);
    let k = if h < 1e-12 { 1.0 } else { h.sin() / h };
    let (x, y, z) = (across * k, up * k, h.cos());
    let (sb, cb) = beam.1.sin_cos();
    (wrap(beam.0 + x.atan2(z * cb - y * sb)), (y * cb + z * sb).clamp(-1.0, 1.0).asin())
}

/// Azimuth that an angle across the beam covers at this elevation.
pub fn spread(across: f64, el: f64) -> f64 {
    (across / el.cos().max(0.03)).min(std::f64::consts::PI)
}
