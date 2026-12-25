//! The air picture: the radar platform, the targets and their geometry.

use crate::dsp::{C32, Rng, wrap};
use std::f64::consts::FRAC_PI_2;

pub const C: f64 = 299_792_458.0;
pub const NM: f64 = 1852.0;
pub const KT: f64 = 0.514_444;
pub const FT: f64 = 0.3048;
/// Earth radius times 4/3: the usual correction for refraction in the atmosphere.
pub const RE: f64 = 8.495e6;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Platform {
    Airborne,
    Ground,
}

/// The fixed hardware values of a radar.
#[derive(Clone, Copy, Debug)]
pub struct Hardware {
    pub lambda: f64,
    /// Beam widths at -3 dB (one way), radians.
    pub bw_az: f64,
    pub bw_el: f64,
    pub gain_db: f64,
    /// Sidelobe level near the beam and far from it, dB, one way.
    pub lobes_db: [f64; 2],
    pub peak_w: f64,
    /// Noise figure plus system losses.
    pub loss_db: f64,
}

impl Platform {
    pub fn hardware(self) -> Hardware {
        let d = std::f64::consts::PI / 180.0;
        match self {
            Platform::Airborne => {
                Hardware { lambda: 0.030, bw_az: 3.3 * d, bw_el: 3.3 * d, gain_db: 34.5, lobes_db: [-35.0, -48.0], peak_w: 20e3, loss_db: 6.0 }
            }
            Platform::Ground => {
                Hardware { lambda: 0.0535, bw_az: 1.5 * d, bw_el: 8.0 * d, gain_db: 34.0, lobes_db: [-30.0, -40.0], peak_w: 60e3, loss_db: 8.0 }
            }
        }
    }
}

impl Hardware {
    /// One-way antenna pattern relative to the peak, dB: a Gaussian main lobe on a
    /// sidelobe floor.
    pub fn pattern_db(&self, daz: f64, del: f64) -> f64 {
        let q = (daz / self.bw_az).powi(2) + (del / self.bw_el).powi(2);
        let off = (daz * daz + del * del).sqrt();
        let [near, far] = self.lobes_db;
        (-12.0 * q).max(near + (far - near) * (off / 0.5).min(1.0))
    }
    /// Signal to noise ratio for one pulse, one square metre and 1 m of range, at the
    /// beam peak, for a pulse of `t` seconds (radar equation).
    pub fn snr1(&self, t: f64) -> f64 {
        let g = 10f64.powf(self.gain_db / 10.0);
        let kt = 1.380_649e-23 * 290.0 * 10f64.powf(self.loss_db / 10.0);
        self.peak_w * t * g * g * self.lambda * self.lambda / ((4.0 * std::f64::consts::PI).powi(3) * kt)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Turn {
    Hot,
    Beam,
    Cold,
}

#[derive(Clone, Debug)]
pub struct Target {
    pub id: u32,
    /// East, north, up; metres.
    pub pos: [f64; 3],
    pub speed: f64,
    pub heading: f64,
    /// The target steers to this aspect relative to the radar.
    pub turn: Turn,
    /// Change between hot and beam with this period, seconds (0: off).
    pub cycle: f64,
    pub rcs: f64,
    /// Engine compressor blade rate, Hz.
    pub jem: f64,
    /// Slow complex fading (Swerling) state.
    pub fade: C32,
}

/// What the radar sees of a point.
#[derive(Clone, Copy, Debug, Default)]
pub struct Look {
    pub range: f64,
    /// Closing speed, positive when the range decreases, m/s.
    pub closure: f64,
    /// Relative to the nose (airborne) or to north (ground).
    pub az: f64,
    pub el: f64,
    /// Aspect: 0 when the target points at the radar.
    pub aspect: f64,
    pub visible: bool,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Scenario {
    Pair,
    LookDown,
    Beam,
    Chase,
    Raid,
}

impl Scenario {
    pub const ALL: [(Scenario, &'static str); 5] = [
        (Scenario::Pair, "Head-on pair"),
        (Scenario::LookDown, "Low intruder"),
        (Scenario::Beam, "Beam turns"),
        (Scenario::Chase, "Tail chase"),
        (Scenario::Raid, "Raid of eight"),
    ];
}

pub struct World {
    pub platform: Platform,
    pub own: [f64; 3],
    pub own_speed: f64,
    pub alt: f64,
    pub time: f64,
    pub targets: Vec<Target>,
    pub scenario: Scenario,
    next_id: u32,
}

impl World {
    pub fn new(platform: Platform, scenario: Scenario) -> Self {
        let (alt, spd) = match platform {
            Platform::Airborne => (20_000.0 * FT, 480.0 * KT),
            Platform::Ground => (20.0, 0.0),
        };
        let mut w =
            Self { platform, own: [0.0, 0.0, alt], own_speed: spd, alt, time: 0.0, targets: vec![], scenario, next_id: 1 };
        w.load(scenario);
        w
    }

    pub fn load(&mut self, s: Scenario) {
        self.scenario = s;
        self.targets.clear();
        // range nm, azimuth deg, altitude ft, speed kt, aspect, cycle s, RCS m2
        let list: &[(f64, f64, f64, f64, Turn, f64, f64)] = match s {
            Scenario::Pair => &[(45.0, -8.0, 24e3, 480.0, Turn::Hot, 0.0, 4.0), (46.5, -5.5, 25e3, 480.0, Turn::Hot, 0.0, 4.0)],
            Scenario::LookDown => &[(30.0, 12.0, 1500.0, 450.0, Turn::Hot, 0.0, 5.0)],
            Scenario::Beam => &[(30.0, 10.0, 18e3, 460.0, Turn::Hot, 25.0, 5.0)],
            Scenario::Chase => &[(12.0, 3.0, 19e3, 430.0, Turn::Cold, 0.0, 6.0)],
            Scenario::Raid => &[
                (38.0, -40.0, 26e3, 480.0, Turn::Hot, 0.0, 4.0),
                (40.0, -30.0, 22e3, 500.0, Turn::Hot, 0.0, 4.0),
                (52.0, -12.0, 30e3, 520.0, Turn::Hot, 0.0, 8.0),
                (33.0, 0.0, 12e3, 440.0, Turn::Hot, 30.0, 5.0),
                (27.0, 14.0, 20e3, 400.0, Turn::Beam, 0.0, 10.0),
                (36.0, 26.0, 3e3, 460.0, Turn::Hot, 0.0, 5.0),
                (60.0, 34.0, 33e3, 470.0, Turn::Hot, 0.0, 40.0),
                (22.0, 45.0, 17e3, 420.0, Turn::Cold, 0.0, 8.0),
            ],
        };
        for &(r, az, alt, spd, turn, cycle, rcs) in list {
            self.spawn(r * NM, az.to_radians(), alt * FT, spd * KT, turn, cycle, rcs);
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn spawn(&mut self, r: f64, az: f64, alt: f64, speed: f64, turn: Turn, cycle: f64, rcs: f64) -> u32 {
        let id = self.next_id;
        self.next_id += 1;
        let mut t = Target {
            id,
            pos: [self.own[0] + r * az.sin(), self.own[1] + r * az.cos(), alt],
            speed,
            heading: 0.0,
            turn,
            cycle,
            rcs,
            jem: 2600.0 + 370.0 * f64::from(id % 5),
            fade: C32::new(0.6, 0.0),
        };
        t.heading = self.steer(&t);
        self.targets.push(t);
        id
    }

    /// Heading that gives the ordered aspect.
    fn steer(&self, t: &Target) -> f64 {
        let to_radar = (self.own[0] - t.pos[0]).atan2(self.own[1] - t.pos[1]);
        let turn = if t.cycle > 0.0 && (self.time / t.cycle) as u64 % 2 == 1 { Turn::Beam } else { t.turn };
        match turn {
            Turn::Hot => to_radar,
            // Beam to the radar line: the shorter way round.
            Turn::Beam => {
                let (a, b) = (to_radar + FRAC_PI_2, to_radar - FRAC_PI_2);
                if wrap(a - t.heading).abs() < wrap(b - t.heading).abs() { a } else { b }
            }
            Turn::Cold => to_radar + std::f64::consts::PI,
        }
    }

    pub fn step(&mut self, dt: f64, rng: &mut Rng) {
        self.time += dt;
        self.own[1] += self.own_speed * dt;
        self.own[2] = self.alt;
        let k = (-dt / 0.15).exp() as f32;
        for i in 0..self.targets.len() {
            let want = self.steer(&self.targets[i]);
            let t = &mut self.targets[i];
            // A turn of 4 g.
            let rate = 4.0 * 9.81 / t.speed.max(50.0);
            t.heading += wrap(want - t.heading).clamp(-rate * dt, rate * dt);
            t.pos[0] += t.speed * t.heading.sin() * dt;
            t.pos[1] += t.speed * t.heading.cos() * dt;
            t.fade = t.fade * k + rng.cn() * (1.0 - k * k).sqrt();
        }
        // A target that is past the radar or far away starts again in front.
        for i in 0..self.targets.len() {
            let l = self.look(&self.targets[i]);
            let past = l.range < 1.5 * NM || l.range > 150.0 * NM || (self.platform == Platform::Airborne && l.az.abs() > 1.9);
            if past {
                let (alt, id) = (self.targets[i].pos[2], self.next_id);
                self.next_id += 1;
                let az = (f64::from(rng.f32()) - 0.5) * 1.2;
                let r = if self.targets[i].turn == Turn::Cold { 10.0 } else { 45.0 } * NM;
                let own = self.own;
                let t = &mut self.targets[i];
                t.id = id;
                t.pos = [own[0] + r * az.sin(), own[1] + r * az.cos(), alt];
                let h = self.steer(&self.targets[i]);
                self.targets[i].heading = h;
            }
        }
    }

    pub fn look(&self, t: &Target) -> Look {
        let v = [t.speed * t.heading.sin(), t.speed * t.heading.cos(), 0.0];
        let mut l = self.look_at(t.pos, v);
        let to_radar = (self.own[0] - t.pos[0]).atan2(self.own[1] - t.pos[1]);
        l.aspect = wrap(t.heading - to_radar).abs();
        l
    }

    pub fn look_at(&self, pos: [f64; 3], vel: [f64; 3]) -> Look {
        let d = [pos[0] - self.own[0], pos[1] - self.own[1], pos[2] - self.own[2]];
        let rg2 = d[0] * d[0] + d[1] * d[1];
        let range = (rg2 + d[2] * d[2]).sqrt().max(1.0);
        let v = [vel[0], vel[1] - self.own_speed, vel[2]];
        let closure = -(d[0] * v[0] + d[1] * v[1] + d[2] * v[2]) / range;
        let drop = rg2 / (2.0 * RE);
        let horizon = (2.0 * RE * self.own[2].max(1.0)).sqrt() + (2.0 * RE * pos[2].max(1.0)).sqrt();
        Look {
            range,
            closure,
            az: d[0].atan2(d[1]),
            el: ((d[2] - drop) / range).clamp(-1.0, 1.0).asin(),
            aspect: 0.0,
            visible: rg2.sqrt() < horizon,
        }
    }

    /// Position from a radar measurement (the inverse of `look_at`).
    pub fn place(&self, range: f64, az: f64, el: f64) -> [f64; 3] {
        let g = range * el.cos();
        [self.own[0] + g * az.sin(), self.own[1] + g * az.cos(), self.own[2] + range * el.sin() + g * g / (2.0 * RE)]
    }
}
