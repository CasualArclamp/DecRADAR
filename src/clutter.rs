//! Ground clutter. The ground is a set of patches (range rings times azimuth steps).
//! Each patch has a delay, a Doppler shift and a power from the radar equation. The sum
//! of many patches is a complex normal process, so its slow-time samples come from a
//! folded power spectrum: this is exact in its statistics and it needs no sample for
//! each patch and pulse.
//!
//! The ground radar does not move, so its ground echo is steady: each patch keeps the
//! amplitude and phase of its place, and only a tenth of the power moves with the wind.
//! Some patches also have a building or a mast. The radar can lock on such echoes.

use crate::dsp::{C32, Plans, Rng, wrap};
use crate::wave::Wave;
use crate::world::{C, Hardware, Platform, RE, World};
use std::f64::consts::TAU;

#[derive(Clone, Copy)]
pub struct Patch {
    range: f64,
    /// Doppler shift relative to the main-lobe clutter, Hz.
    fd: f64,
    /// Doppler width of the patch, Hz.
    width: f64,
    /// Signal to noise ratio for one second of transmitted pulse.
    power: f64,
    /// Steady amplitude (root of the same unit). Zero: the full power fluctuates.
    fixed: C32,
    /// Difference divided by sum, azimuth and elevation.
    daz: f32,
    del: f32,
    /// Guard channel divided by sum.
    guard: f32,
}

pub fn hash(x: i64, y: i64) -> f64 {
    let mut h = (x as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ (y as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F);
    h ^= h >> 29;
    h = h.wrapping_mul(0xBF58_476D_1CE4_E5B9);
    h ^= h >> 32;
    (h & 0xFFFF_FFFF) as f64 / 4_294_967_296.0
}

/// The part of the steady ground echo that moves with the wind.
const WIND: f64 = 0.1;

/// Complex normal value that belongs to a place.
fn fixed_cn(x: i64, y: i64) -> C32 {
    let (u, v) = (hash(x, y).max(1e-9), hash(x + 7919, y - 104_729));
    C32::from_polar((-u.ln()).sqrt() as f32, (TAU * v) as f32)
}

/// Smooth noise, 0 to 1.
pub fn noise(x: f64, y: f64) -> f64 {
    let (ix, iy) = (x.floor(), y.floor());
    let s = |t: f64| t * t * (3.0 - 2.0 * t);
    let (fx, fy) = (s(x - ix), s(y - iy));
    let (i, j) = (ix as i64, iy as i64);
    let a = hash(i, j) * (1.0 - fx) + hash(i + 1, j) * fx;
    let b = hash(i, j + 1) * (1.0 - fx) + hash(i + 1, j + 1) * fx;
    a * (1.0 - fy) + b * fy
}

/// Reflectivity factor of the terrain, about 0.1 to 10 (fields, woods, towns).
fn texture(x: f64, y: f64) -> f64 {
    let n = 0.6 * noise(x / 5200.0, y / 5200.0) + 0.4 * noise(x / 1300.0 + 91.0, y / 1300.0);
    (8.0 * (n - 0.5)).exp()
}

/// Hill height for the ground site, metres.
pub fn hill(x: f64, y: f64) -> f64 {
    let n = 0.7 * noise(x / 14_000.0 + 7.3, y / 14_000.0 + 2.1) + 0.3 * noise(x / 3500.0, y / 3500.0 + 40.0);
    900.0 * ((n - 0.58) * 2.5).max(0.0)
}

/// Ground speed component that the main-lobe clutter has, m/s.
pub fn main_lobe_speed(w: &World, az: f64, el: f64) -> f64 {
    w.own_speed * az.cos() * el.cos()
}

pub fn patches(w: &World, hw: &Hardware, az: f64, el: f64, rng: &mut Rng, out: &mut Vec<Patch>) {
    out.clear();
    const DR: f64 = 150.0;
    let h = w.own[2];
    let vm = main_lobe_speed(w, az, el);
    let max = if w.platform == Platform::Airborne { 200e3 } else { 150e3f64 };
    let snr1 = hw.snr1(1.0);
    // `cell`: the ring and the azimuth step of a steady patch.
    let mut patch = |r: f64, a: f64, da: f64, cell: Option<(i64, i64)>, rng: &mut Rng| {
        let jitter = cell.map_or_else(|| f64::from(rng.f32()), |(i, j)| hash(i + 31, j + 17));
        let a = a + (jitter - 0.5) * da;
        let mut sin_g = h / r - r / (2.0 * RE);
        let rg = (r * r - h * h).max(0.0).sqrt();
        let (x, y) = (w.own[0] + rg * a.sin(), w.own[1] + rg * a.cos());
        let mut depress = (h / r + r / (2.0 * RE)).min(1.0).asin();
        if w.platform == Platform::Ground {
            let top = hill(x, y);
            // A hill top above the horizon line reflects from its slope.
            if top > (r - (2.0 * RE * h).sqrt()).max(0.0).powi(2) / (2.0 * RE) && top > 0.0 {
                sin_g = sin_g.max(0.0) + 0.08;
                depress = ((h - top) / r + r / (2.0 * RE)).asin();
            }
        }
        if sin_g <= 0.0 {
            return;
        }
        // Constant-gamma model (-10 dB) plus the mirror return straight down.
        let down = (90f64.to_radians() - sin_g.min(1.0).asin()) / 0.12;
        let sigma0 = 0.1 * sin_g * texture(x, y) + 8.0 * (-down * down).exp();
        let daz = wrap(a - az) * depress.cos();
        let del = -depress - el;
        let g = 10f64.powf(2.0 * hw.pattern_db(daz, del) / 10.0);
        // Leaves and grass move a little.
        let wind = f64::from(rng.cn().re) * 0.25;
        let v = w.own_speed * a.cos() * depress.cos() - vm + wind;
        let k = snr1 * g * hw.air(h, 0.0, r);
        let power = k * sigma0 * DR * da / (r * r * r);
        let fixed = cell.map_or(C32::default(), |(i, j)| {
            let mut v = fixed_cn(i, j) * (power * (1.0 - WIND)).sqrt() as f32;
            // Buildings and masts: 300 to 30 000 square metres, more of them in towns.
            let km2 = DR * da * r / 1e6;
            if hash(i - 53, j + 977) < 0.12 * km2 * texture(x, y).min(4.0) {
                let rcs = 10f64.powf(2.5 + 2.0 * hash(i + 211, j));
                v += C32::from_polar((k * rcs / r.powi(4)).sqrt() as f32, (TAU * hash(i, j + 331)) as f32);
            }
            v
        });
        out.push(Patch {
            range: r,
            fd: 2.0 * v / hw.lambda,
            width: (2.0 * w.own_speed / hw.lambda * a.sin() * depress.cos() * da).abs(),
            power,
            fixed,
            daz: hw.ratio(daz, hw.bw_az) as f32,
            del: hw.ratio(del, hw.bw_el) as f32,
            guard: hw.guard(daz, del) as f32,
        });
    };
    let mut r = h.max(150.0) + 1.0;
    let main = 3.0 * hw.bw_az;
    while r < max {
        if w.platform == Platform::Ground {
            // A fixed grid on the ground, a quarter of a beam wide.
            let n = (TAU / (hw.bw_az / 4.0)).ceil();
            let da = TAU / n;
            let first = ((az - main / 2.0) / da).floor() as i64;
            for j in first..=first + 12 {
                patch(r, (j as f64 + 0.5) * da, da, Some(((r / DR) as i64, j.rem_euclid(n as i64))), rng);
            }
        }
        for i in (0..12).take_while(|_| w.platform == Platform::Airborne) {
            let da = main / 12.0;
            patch(r, az - main / 2.0 + (f64::from(i) + 0.5) * da, da, None, rng);
        }
        // Sidelobes: far rings add nothing that the receiver can see.
        if r < 30e3 {
            let n = 24;
            let da = (TAU - main) / f64::from(n);
            for i in 0..n {
                patch(r, az + main / 2.0 + (f64::from(i) + 0.5) * da, da, None, rng);
            }
        }
        r += DR;
    }
}

/// Add clutter to the sum and difference channels of one CPI.
pub fn add(patches: &[Patch], wave: &Wave, ch: &mut [Vec<C32>; 4], plans: &mut Plans, rng: &mut Rng) {
    let (ng, n) = (wave.gates, wave.pulses);
    // Twice the length, then cut: the CPI is a piece of a longer process and not periodic.
    let nf = 2 * n;
    // Each patch covers a band of Doppler bins: write its start and its end, and add up later.
    let mut s = vec![[0f64; 4]; ng * nf];
    let mut used = vec![false; ng];
    // Steady echoes, one value for all pulses of the CPI.
    let mut dc = vec![[C32::default(); 4]; ng];
    let prf = wave.prf();
    let len = wave.tx as f64 * wave.tg;
    for p in patches {
        let g = wave.fold(p.range);
        let c = wave.clear(g);
        if c <= 0.0 {
            continue;
        }
        let f = p.fd + wave.ramp * 2.0 * p.range / C;
        let (at, frac) = (g, g.fract() as f32);
        let g = g as usize % ng;
        used[g] = true;
        // With an FM slope each patch has its own frequency: use the spectrum for all of it.
        let still = p.fixed != C32::default() && wave.ramp == 0.0;
        if still {
            let a = p.fixed * (len.sqrt() * c) as f32;
            for (g, k) in [(at as usize % ng, 1.0 - frac), ((at as usize + 1) % ng, frac)] {
                for (o, w) in dc[g].iter_mut().zip([1.0, p.daz, p.del, p.guard]) {
                    *o += a * (k * w);
                }
            }
        }
        let bins = ((p.width / prf * nf as f64) as usize + 1).min(nf);
        let first = (((f / prf).rem_euclid(1.0) * nf as f64) as usize + nf - bins / 2) % nf;
        let e = p.power * if still { WIND } else { 1.0 } * len * c * c / bins as f64;
        let row = &mut s[g * nf..(g + 1) * nf];
        // Mean ratios for the angles, and the power for the guard channel.
        let e = [e, e * f64::from(p.daz), e * f64::from(p.del), e * f64::from(p.guard).powi(2)];
        let last = first + bins;
        for i in 0..4 {
            row[first][i] += e[i];
            if last < nf {
                row[last][i] -= e[i];
            } else if last > nf {
                row[0][i] += e[i];
                row[last - nf][i] -= e[i];
            }
        }
    }
    let mut buf = vec![C32::default(); nf];
    for g in 0..ng {
        for (out, d) in ch.iter_mut().zip(dc[g]) {
            if d != C32::default() {
                out[g * n..(g + 1) * n].iter_mut().for_each(|v| *v += d);
            }
        }
        if !used[g] {
            continue;
        }
        let mut sum = [0f64; 4];
        let row: Vec<[f32; 4]> = s[g * nf..(g + 1) * nf]
            .iter()
            .map(|d| {
                (0..4).for_each(|i| sum[i] += d[i]);
                if sum[0] > 1e-9 { sum.map(|v| v as f32) } else { [0.0; 4] }
            })
            .collect();
        let x: Vec<C32> = row.iter().map(|c| if c[0] > 0.0 { rng.cn() * c[0].sqrt() } else { C32::default() }).collect();
        for (i, out) in ch.iter_mut().enumerate() {
            for ((b, x), c) in buf.iter_mut().zip(&x).zip(&row) {
                *b = match i {
                    _ if i == 0 || c[0] == 0.0 => *x,
                    3 => x * (c[3].max(0.0) / c[0]).sqrt(),
                    _ => x * (c[i] / c[0]),
                };
            }
            plans.inv(&mut buf, nf);
            for (o, b) in out[g * n..(g + 1) * n].iter_mut().zip(&buf) {
                *o += b;
            }
        }
    }
}
