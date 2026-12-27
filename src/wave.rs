//! Waveforms: pulse repetition frequency, gates and coherent interval for each mode.

use crate::world::{C, NM};

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[derive(serde::Serialize, serde::Deserialize)]
pub enum Mode {
    /// Non-coherent pulse radar: amplitude only.
    Pulse,
    Hprf,
    Mprf,
    Lprf,
}

impl Mode {
    pub const ALL: [(Mode, &'static str); 4] =
        [(Mode::Pulse, "PULSE"), (Mode::Hprf, "PD HPRF"), (Mode::Mprf, "PD MPRF"), (Mode::Lprf, "PD LPRF")];
    pub fn name(self) -> &'static str {
        Self::ALL.iter().find(|m| m.0 == self).unwrap().1
    }
    /// The warning receiver tone is the PRF divided by this value.
    pub fn tone_div(self) -> f64 {
        match self {
            Mode::Hprf => 64.0,
            Mode::Mprf => 8.0,
            _ => 1.0,
        }
    }
}

/// One coherent processing interval (CPI).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wave {
    /// Range gates in one pulse interval.
    pub gates: usize,
    /// Gate length, seconds. It is also the length of the compressed pulse.
    pub tg: f64,
    /// Length of the transmitted pulse, gates. The receiver is off during these gates.
    pub tx: usize,
    pub pulses: usize,
    /// Linear FM slope for range measurement in HPRF, Hz/s.
    pub ramp: f64,
}

impl Wave {
    pub fn pri(&self) -> f64 {
        self.gates as f64 * self.tg
    }
    pub fn prf(&self) -> f64 {
        1.0 / self.pri()
    }
    pub fn duration(&self) -> f64 {
        self.pri() * self.pulses as f64
    }
    /// Unambiguous range, metres.
    pub fn ru(&self) -> f64 {
        C * self.pri() / 2.0
    }
    /// Metres in one gate.
    pub fn gate_m(&self) -> f64 {
        C * self.tg / 2.0
    }
    /// Gate position (with a fraction) of an echo from this range.
    pub fn fold(&self, range: f64) -> f64 {
        (range / self.gate_m()).rem_euclid(self.gates as f64)
    }
    /// The part of the pulse that the receiver gets (0: fully eclipsed).
    pub fn clear(&self, gate: f64) -> f64 {
        let tx = self.tx as f64;
        (gate / tx).min((self.gates as f64 - gate) / tx).clamp(0.0, 1.0)
    }
}

/// Slope for HPRF FM ranging.
pub const RAMP: f64 = 5e6;
/// PRF set for MPRF, given as gates in one pulse interval (16.4 kHz to 9.9 kHz). The
/// values have no common factor, so that folded ranges agree only at the true range.
pub const MPRF_GATES: [usize; 8] = [61, 67, 71, 79, 83, 89, 97, 101];
/// Detections that must agree, out of eight.
pub const MPRF_NEED: usize = 3;

/// The CPIs of one search dwell. `turn` changes from dwell to dwell.
pub fn dwell(mode: Mode, scale_nm: f64, turn: usize) -> Vec<Wave> {
    // Low PRF: the pulse interval covers the range scale, 2 kHz maximum.
    let low = |tx: usize, pulses: usize| {
        let us = (2.0 * scale_nm * NM * 1.08 / C * 1e6).max(500.0) as usize;
        let gates = us + [0, us / 9][turn % 2];
        vec![Wave { gates, tg: 1e-6, tx, pulses, ramp: 0.0 }]
    };
    match mode {
        Mode::Pulse => {
            // Two PRFs. Ground beyond the range scale folds into the first one, but the pulse
            // interval of the second one is longer than the range of all ground echoes.
            let gates = (2.0 * scale_nm * NM * 1.08 / C * 1e6).max(500.0) as usize;
            let (a, b) = if scale_nm > 80.0 { (8, 6) } else if scale_nm > 40.0 { (16, 12) } else { (12, 8) };
            let wave = |gates, pulses| Wave { gates, tg: 1e-6, tx: 4, pulses, ramp: 0.0 };
            vec![wave(gates, a), wave((gates * 4 / 3).max(1500), b)]
        }
        Mode::Lprf => low(10, if scale_nm > 80.0 { 32 } else { 64 }),
        Mode::Mprf => MPRF_GATES.iter().map(|&gates| Wave { gates, tg: 1e-6, tx: 7, pulses: 64, ramp: 0.0 }).collect(),
        Mode::Hprf => {
            // Small changes of the PRF move the eclipsed ranges.
            let tg = [1.0e-6, 0.93e-6, 1.07e-6][turn % 3];
            [0.0, RAMP, 2.0 * RAMP].iter().map(|&ramp| Wave { gates: 5, tg, tx: 1, pulses: 2048, ramp }).collect()
        }
    }
}

/// The CPI for a track on one target: select the PRF that keeps the echo clear of the
/// transmitter pulse and of the clutter line.
pub fn track(mode: Mode, scale_nm: f64, range: f64, fd: f64, notch: f64, down: Option<(f64, f64, f64)>, now: Option<Wave>) -> Wave {
    let good = |w: &Wave| {
        let g = w.fold(range);
        let f = crate::dsp::circ(fd, w.prf()).abs();
        let guard = 4.5 * w.prf() / w.pulses as f64 + notch;
        let range = (g - w.tx as f64 - 1.0).min(w.gates as f64 - g - 2.0);
        // An echo in the notch can be visible when the ground is weak. An echo in the transmitter pulse is not.
        let clear = if range < 1.0 { range - 100.0 } else { range.min((f - guard) / w.prf() * w.gates as f64) };
        // The strong ground return from straight down, in the same gates and filters.
        if let Some((r, fa, width)) = down
            && crate::dsp::circ(fd - fa, w.prf()).abs() < width
            && crate::dsp::circ(g - w.fold(r) - 3.0, w.gates as f64).abs() < 9.0
            && w.gates > 40
        {
            // The worst place, also for an echo that is in the notch with each PRF.
            return clear.min(0.0) - 1.0;
        }
        // Just after that echo, the steep ground around it has many Doppler values.
        if let Some((r, ..)) = down
            && w.gates > 40
            && crate::dsp::circ(g - w.fold(r) - 1.5, w.gates as f64).abs() < 4.5
        {
            return clear.min(0.0);
        }
        clear
    };
    match mode {
        Mode::Pulse | Mode::Lprf => {
            // The last PRF of a Pulse dwell has no folded ground.
            let mut w = *dwell(mode, scale_nm, 0).last().unwrap();
            w.pulses = 32;
            if mode == Mode::Lprf {
                // More pulses make narrow lines and a narrow notch.
                w.pulses = if scale_nm > 80.0 { 32 } else { 64 };
                let mut alt = w;
                alt.gates = w.gates + w.gates / 9;
                let cur = now.filter(|n| n.gates == alt.gates || n.gates == w.gates).unwrap_or(w);
                if good(&cur) > 1.0 {
                    return cur;
                }
                return if good(&alt) > good(&w) { alt } else { w };
            }
            w
        }
        Mode::Mprf => {
            let make = |gates| Wave { gates, tg: 1e-6, tx: 7, pulses: 128, ramp: 0.0 };
            if let Some(n) = now.filter(|n| MPRF_GATES.contains(&n.gates) && n.pulses == 128)
                && good(&n) > 1.0
            {
                return n;
            }
            MPRF_GATES.iter().map(|&g| make(g)).max_by(|a, b| good(a).total_cmp(&good(b))).unwrap()
        }
        Mode::Hprf => {
            if let Some(n) = now.filter(|n| n.gates == 5 && (1.9..3.6).contains(&n.fold(range))) {
                return Wave { ramp: 0.0, ..n };
            }
            // Put the echo late in the receive time: a closing target moves to the start.
            let tau = 2.0 * range / C;
            let k = ((tau / 1e-6 - 3.3) / 5.0).round().max(1.0);
            Wave { gates: 5, tg: tau / (5.0 * k + 3.3), tx: 1, pulses: 2048, ramp: 0.0 }
        }
    }
}
