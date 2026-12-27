//! The air picture: the radar platform, the targets and their geometry.

use crate::airways::{Leg, Net};
use crate::ident::{A10, ATR72, B52, B737, B747, B757, CESSNA, F16, HIGH, KC135, MIG29, SU33, TYPES};
use crate::dsp::{C32, Rng, wrap};
use std::f64::consts::FRAC_PI_2;

pub const C: f64 = 299_792_458.0;
pub const NM: f64 = 1852.0;
pub const KT: f64 = 0.514_444;
pub const FT: f64 = 0.3048;
/// Earth radius times 4/3: the usual correction for refraction in the atmosphere.
pub const RE: f64 = 8.495e6;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[derive(serde::Serialize, serde::Deserialize)]
pub enum Platform {
    Airborne,
    Ground,
}

/// The radar bands, with a typical wavelength for each.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[derive(serde::Serialize, serde::Deserialize)]
pub enum Band {
    L,
    S,
    C,
    X,
    Ku,
    Ka,
}

impl Band {
    pub const ALL: [(Band, &'static str); 6] =
        [(Band::L, "L"), (Band::S, "S"), (Band::C, "C"), (Band::X, "X"), (Band::Ku, "Ku"), (Band::Ka, "Ka")];
    pub fn name(self) -> &'static str {
        Self::ALL.iter().find(|b| b.0 == self).unwrap().1
    }
    /// Transmitter peak power (W) and loss in air at sea level (dB/km, one way).
    fn values(self) -> (f64, f64) {
        match self {
            Band::L => (100e3, 0.005),
            Band::S => (80e3, 0.006),
            Band::C => (60e3, 0.008),
            Band::X => (40e3, 0.012),
            Band::Ku => (20e3, 0.025),
            Band::Ka => (8e3, 0.09),
        }
    }
    /// Carrier frequency: lowest, usual and highest, GHz.
    pub fn ghz(self) -> [f64; 3] {
        match self {
            Band::L => [1.0, 1.3, 2.0],
            Band::S => [2.0, 3.0, 4.0],
            Band::C => [4.0, 5.6, 8.0],
            Band::X => [8.0, 10.0, 12.0],
            Band::Ku => [12.0, 16.0, 18.0],
            Band::Ka => [26.0, 35.0, 40.0],
        }
    }
}

/// The type of an antenna.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[derive(serde::Serialize, serde::Deserialize)]
pub enum Kind {
    /// A parabolic dish with the feed in front of it.
    Dish,
    /// A dish with a second small reflector. It lights the dish more evenly.
    Cassegrain,
    /// A flat plate with slots. It has low sidelobes.
    Flat,
    /// A fixed plate of many small antennas. It moves its beam with the phase of each one, with no motors.
    Array,
}

impl Kind {
    pub const ALL: [(Kind, &'static str); 4] = [(Kind::Dish, "Dish"), (Kind::Cassegrain, "Cassegrain"), (Kind::Flat, "Flat"), (Kind::Array, "Array")];
    /// A flat plate, not a reflector.
    pub fn plate(self) -> bool {
        matches!(self, Kind::Flat | Kind::Array)
    }
    pub fn name(self) -> &'static str {
        Self::ALL.iter().find(|k| k.0 == self).unwrap().1
    }
    /// Beam factor (degrees), aperture efficiency, and sidelobes near and far (dB, one way).
    fn values(self) -> (f64, f64, [f64; 2]) {
        match self {
            Kind::Dish => (70.0, 0.60, [-30.0, -40.0]),
            Kind::Cassegrain => (65.0, 0.66, [-26.0, -38.0]),
            Kind::Flat | Kind::Array => (70.0, 0.61, [-35.0, -48.0]),
        }
    }
}

/// The feed that the ground dish uses for search. A track always uses the pencil beam.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[derive(serde::Serialize, serde::Deserialize)]
pub enum Feed {
    /// A second feed lights one fifth of the dish height, so the beam is five times as high.
    Wide,
    Pencil,
}

/// The antenna that the user selects.
#[derive(Clone, Copy, PartialEq, Debug)]
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Antenna {
    pub band: Band,
    /// Carrier frequency, GHz.
    pub ghz: f64,
    pub kind: Kind,
    /// Diameter, metres.
    pub size: f64,
    pub feed: Feed,
    /// Transmit power, relative to the usual power of the band.
    pub power: f64,
    /// More loss than the usual receiver and processor, dB.
    pub loss_db: f64,
    /// Array: the angle that a mount can turn the plate to each side, degrees. 0: the plate is fixed.
    pub turn: f64,
}

impl Antenna {
    pub fn of(p: Platform) -> Self {
        match p {
            Platform::Airborne => Self::new(p, Band::X, 0.65),
            Platform::Ground => Self::new(p, Band::C, 2.5),
        }
    }
    /// An antenna with the usual frequency, type and feed.
    pub fn new(p: Platform, band: Band, size: f64) -> Self {
        let (kind, feed) = if p == Platform::Ground { (Kind::Dish, Feed::Wide) } else { (Kind::Flat, Feed::Pencil) };
        Self { band, ghz: band.ghz()[1], kind, size, feed, power: 1.0, loss_db: 0.0, turn: 0.0 }
    }
    /// Lowest and highest power, relative to the usual power.
    pub const POWER: (f64, f64) = (0.001, 30.0);
    /// Usual peak power of the transmitter, watts.
    pub fn usual_w(&self, p: Platform) -> f64 {
        self.band.values().0 * if p == Platform::Airborne { 0.5 } else { 1.0 }
    }
    /// The same antenna with the usual power.
    pub fn usual(self) -> Self {
        Self { power: 1.0, ..self }
    }
    /// Wavelength of the carrier, metres.
    pub fn lambda(&self) -> f64 {
        C / (self.ghz * 1e9)
    }
    /// Beam width of the full dish at -3 dB, degrees.
    pub fn beam(&self) -> f64 {
        self.kind.values().0 * self.lambda() / self.size
    }
    /// Half of the scan width at the start, degrees. A narrow beam turns slowly, so it gets
    /// a sector.
    pub fn scan(&self, p: Platform) -> f64 {
        if p == Platform::Ground && self.beam() > 1.4 { 180.0 } else { 60.0 }
    }
    /// Smallest and largest diameter: the beam stays between 0.3 and 12 degrees.
    pub fn limits(&self, p: Platform) -> (f64, f64) {
        let l = self.kind.values().0 * self.lambda();
        let max = if p == Platform::Ground { 9.0 } else { 1.5 };
        let round = |v: f64| (v * 20.0).ceil() / 20.0;
        (round((l / 12.0).max(0.3)), round(l / 0.3).min(max))
    }
    pub fn fit(mut self, p: Platform) -> Self {
        let [lo, _, hi] = self.band.ghz();
        self.ghz = self.ghz.clamp(lo, hi);
        // The array is fixed in the nose of an aircraft. A ground antenna turns on its mount.
        if p == Platform::Ground && self.kind == Kind::Array {
            self.kind = Kind::Flat;
        }
        let (a, b) = self.limits(p);
        self.size = self.size.clamp(a, b);
        self.power = self.power.clamp(Self::POWER.0, Self::POWER.1);
        self
    }
}

/// The hardware values of a radar.
#[derive(Clone, Copy, PartialEq, Debug)]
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
    /// Loss in air at sea level, dB/km, one way.
    pub air_db: f64,
    /// A fixed array: the beam moves with no motors.
    pub array: bool,
    /// Gain that the array loses because its beam points away from its axis, dB, one way.
    pub scan_db: f64,
}

/// Largest angle between the beam of an array and its axis, degrees.
pub const ARRAY_SCAN: f64 = 60.0;

/// The value at which the difference is equal to the sum, in beam widths: 1 / (2 a q). The field of a
/// beam is exp(-a x x) with -3 dB at half a width (a = 0.6 ln 10), and the two beams are at +q and -q
/// with q = 0.5.
pub const BEND: f64 = 0.723_8;

impl Hardware {
    /// The values for an antenna. `track`: the pencil beam of a dish with a wide search feed.
    pub fn new(p: Platform, a: &Antenna, track: bool) -> Self {
        let air_db = a.band.values().1;
        let (_, eff, lobes_db) = a.kind.values();
        let lambda = a.lambda();
        let bw = a.beam().to_radians();
        let loss_db = a.loss_db + if p == Platform::Airborne { 6.0 } else { 8.0 };
        let peak_w = a.usual_w(p) * a.power;
        let gain = 10.0 * (eff * (std::f64::consts::PI * a.size / lambda).powi(2)).log10();
        let wide = p == Platform::Ground && a.feed == Feed::Wide && !track;
        let bw_el = if wide { (5.0 * bw).min(30f64.to_radians()) } else { bw };
        Self { lambda, bw_az: bw, bw_el, gain_db: gain - 10.0 * (bw_el / bw).log10(), lobes_db, peak_w, loss_db, air_db, array: a.kind == Kind::Array, scan_db: 0.0 }
    }
    /// The beam of an array that points `az` and `el` away from the axis of the array. From there, the array
    /// looks smaller by the cosine of the angle: the beam becomes wider in that direction, and the gain
    /// decreases. Each small antenna also has less gain to the side. Together: cosine to the power 1.5.
    pub fn steered(self, az: f64, el: f64) -> Self {
        if !self.array {
            return self;
        }
        let least = (ARRAY_SCAN + 10.0).to_radians().cos();
        let (ca, ce) = (az.cos().max(least), el.cos().max(least));
        let scan_db = 15.0 * (ca * ce).log10();
        Self { bw_az: self.bw_az / ca, bw_el: self.bw_el / ce, gain_db: self.gain_db + scan_db, scan_db, ..self }
    }
    /// Loss in the air on the way out and back, as a power factor. The air gets thin with
    /// height (`h1` to `h2`, metres), and the loss with it.
    pub fn air(&self, h1: f64, h2: f64, range: f64) -> f64 {
        const H: f64 = 3500.0;
        let (a, b) = ((-h1.max(0.0) / H).exp(), (-h2.max(0.0) / H).exp());
        let d = h2.max(0.0) - h1.max(0.0);
        let mean = if d.abs() < 50.0 { (a + b) / 2.0 } else { H * (a - b) / d };
        10f64.powf(-2.0 * self.air_db * range / 1000.0 * mean / 10.0)
    }
    /// Detection range in clear air, metres: 5 square metres, 64 pulses of 10 us, 13 dB.
    pub fn reach(&self) -> f64 {
        let free = (self.snr1(10e-6) * 64.0 * 5.0 / 20.0).powf(0.25);
        (0..12).fold(free, |r, _| 0.5 * (r + free * self.air(20.0, 5000.0, r).powf(0.25)))
    }
    /// One-way antenna pattern relative to the peak, dB: a Gaussian main lobe on a
    /// sidelobe floor.
    pub fn pattern_db(&self, daz: f64, del: f64) -> f64 {
        let q = (daz / self.bw_az).powi(2) + (del / self.bw_el).powi(2);
        (-12.0 * q).max(self.floor_db(daz, del))
    }
    /// Difference pattern divided by the sum pattern, for an angle `x` from the axis. The antenna
    /// compares two Gaussian beams that point half a beam width to each side. Their difference
    /// divided by their sum is a `tanh` curve. The unit is an angle: near the axis, the value is `x`.
    pub fn difference(x: f64, bw: f64) -> f64 {
        BEND * bw * (x / (BEND * bw)).tanh()
    }
    /// The same ratio for all directions, also in the sidelobes. There, the ratio goes through zero in
    /// each lobe and has the opposite sign at the two ends of the lobe, as in an antenna with two halves.
    pub fn ratio(&self, x: f64, bw: f64) -> f64 {
        let u = x.abs() / bw - (-self.lobes_db[0] / 12.0).sqrt();
        if u < 0.0 {
            return Self::difference(x, bw);
        }
        // The difference has the same level as the sum there.
        -BEND * bw * x.signum() * (std::f64::consts::PI * u.fract()).cos()
    }
    /// Amplitude in the guard channel divided by the amplitude in the sum channel. The guard antenna is
    /// a small horn. It has more gain than the sidelobes, and much less gain than the main lobe.
    pub fn guard(&self, daz: f64, del: f64) -> f64 {
        10f64.powf((self.floor_db(daz, del) + 4.0 - self.pattern_db(daz, del)) / 20.0)
    }
    fn floor_db(&self, daz: f64, del: f64) -> f64 {
        let [near, far] = self.lobes_db;
        near + (far - near) * (daz.hypot(del) / 0.5).min(1.0)
    }
    /// The calibration curve of the receiver: the opposite of `difference`, to one beam width.
    pub fn angle(ratio: f64, bw: f64) -> f64 {
        ((ratio / (BEND * bw)).clamp(-0.99, 0.99).atanh() * BEND * bw).clamp(-bw, bw)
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
    /// A constant compass course, rad from north.
    Course(f64),
    /// To the place where it meets the radar: its azimuth stays the same.
    Collide,
}

/// What a military aircraft does when a radar locks it.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[derive(serde::Serialize, serde::Deserialize)]
pub enum React {
    #[default]
    On,
    Away,
    Beam,
}

/// Fighters, bombers, tankers, transports and helicopters of an air force.
pub fn military(kind: usize) -> bool {
    kind < 6 || kind == 10 || kind == MIG29 || kind == SU33
}

/// A pilot starts the turn this long after the warning, seconds.
pub const REACT_TIME: f64 = 2.0;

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
    /// The aircraft, a place in `ident::TYPES`.
    pub kind: usize,
    /// Engine compressor blade rate, Hz.
    pub jem: f64,
    /// Slow complex fading (Swerling) state.
    pub fade: C32,
    /// Civil traffic: the part of the route that it flies now.
    pub leg: Option<Leg>,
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
#[derive(serde::Serialize, serde::Deserialize)]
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

/// Civil traffic: the number of airliners and light aircraft, and how far away they fly, nautical miles.
pub const AIRLINERS: usize = 8;
pub const LIGHT: usize = 4;
const AIRWAYS: f64 = 90.0;
const LOW_REACH: f64 = 32.0;

pub struct World {
    pub platform: Platform,
    pub own: [f64; 3],
    pub own_speed: f64,
    pub alt: f64,
    pub time: f64,
    /// Time at which the scenario started.
    start: f64,
    pub targets: Vec<Target>,
    pub scenario: Scenario,
    /// Scale of the scenario distances: a small dish gets nearer targets.
    near: f64,
    next_id: u32,
    /// Keep airliners on the airways and some light aircraft at low altitude.
    pub traffic: bool,
    /// What a locked military aircraft does.
    pub react: React,
    /// The aircraft that the radar locks, and the time of its first warning.
    pub warned: Option<(u32, f64)>,
}

impl World {
    /// `time`: the simulator clock. It never goes back, because the displays use it.
    pub fn new(platform: Platform, scenario: Scenario, reach: f64, time: f64) -> Self {
        let (alt, spd) = match platform {
            Platform::Airborne => (20_000.0 * FT, 480.0 * KT),
            Platform::Ground => (20.0, 0.0),
        };
        let mut w =
            Self { near: Self::near(platform, reach), platform, own: [0.0, 0.0, alt], own_speed: spd, alt, time, start: time, targets: vec![], scenario, next_id: 1, traffic: false, react: React::On, warned: None };
        w.load(scenario);
        w
    }

    /// Scale of the scenario distances for a radar with this detection range.
    pub fn near(p: Platform, reach: f64) -> f64 {
        // The dish turns through 360 degrees and sees each target less often.
        let full = if p == Platform::Ground { 115.0 } else { 75.0 };
        (reach / (full * NM)).clamp(0.12, 1.0)
    }

    pub fn load(&mut self, s: Scenario) {
        self.scenario = s;
        self.start = self.time;
        self.targets.retain(|t| t.leg.is_some());
        // range nm, azimuth deg, altitude ft, speed kt, aspect, cycle s, aircraft
        let list: &[(f64, f64, f64, f64, Turn, f64, usize)] = match s {
            Scenario::Pair => &[(45.0, -8.0, 24e3, 480.0, Turn::Hot, 0.0, MIG29), (46.5, -5.5, 25e3, 480.0, Turn::Hot, 0.0, SU33)],
            Scenario::LookDown => &[(30.0, 12.0, 1500.0, 450.0, Turn::Hot, 0.0, F16)],
            Scenario::Beam => &[(30.0, 10.0, 18e3, 460.0, Turn::Hot, 25.0, SU33)],
            Scenario::Chase => &[(12.0, 3.0, 19e3, 430.0, Turn::Cold, 0.0, MIG29)],
            Scenario::Raid => &[
                (38.0, -40.0, 26e3, 480.0, Turn::Hot, 0.0, F16),
                (40.0, -30.0, 22e3, 500.0, Turn::Hot, 0.0, SU33),
                (52.0, -12.0, 30e3, 450.0, Turn::Hot, 0.0, B52),
                (33.0, 0.0, 12e3, 440.0, Turn::Hot, 30.0, F16),
                (27.0, 14.0, 20e3, 440.0, Turn::Beam, 0.0, B757),
                (36.0, 26.0, 3e3, 320.0, Turn::Hot, 0.0, A10),
                (60.0, 34.0, 33e3, 470.0, Turn::Hot, 0.0, B747),
                (22.0, 45.0, 17e3, 420.0, Turn::Cold, 0.0, KC135),
            ],
        };
        for &(r, az, alt, spd, turn, cycle, kind) in list {
            self.spawn(r * NM * self.near, az.to_radians(), alt * FT * self.near, spd * KT, turn, cycle, kind);
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn spawn(&mut self, r: f64, az: f64, alt: f64, speed: f64, turn: Turn, cycle: f64, kind: usize) -> u32 {
        let id = self.next_id;
        self.next_id += 1;
        let mut t = Target {
            id,
            pos: [self.own[0] + r * az.sin(), self.own[1] + r * az.cos(), alt],
            speed,
            heading: 0.0,
            turn,
            cycle,
            rcs: TYPES[kind].rcs,
            kind,
            jem: TYPES[kind].blade_rate(),
            fade: C32::new(0.6, 0.0),
            leg: None,
        };
        t.heading = self.steer(&t);
        self.targets.push(t);
        id
    }

    /// Heading that gives the ordered aspect.
    fn steer(&self, t: &Target) -> f64 {
        if let Some(l) = &t.leg {
            let p = l.net.place(l.to);
            return (p.0 - t.pos[0]).atan2(p.1 - t.pos[1]);
        }
        let to_radar = (self.own[0] - t.pos[0]).atan2(self.own[1] - t.pos[1]);
        let turn = if t.cycle > 0.0 && ((self.time - self.start) / t.cycle) as u64 % 2 == 1 { Turn::Beam } else { t.turn };
        // The warning receiver hears the lock. Civil aircraft have none.
        let warned = self.warned.is_some_and(|(id, t0)| id == t.id && self.time - t0 >= REACT_TIME) && military(t.kind);
        let turn = match self.react {
            React::Away if warned => Turn::Cold,
            React::Beam if warned => Turn::Beam,
            _ => turn,
        };
        match turn {
            Turn::Hot => to_radar,
            // Beam to the radar line: the shorter way round.
            Turn::Beam => {
                let (a, b) = (to_radar + FRAC_PI_2, to_radar - FRAC_PI_2);
                if wrap(a - t.heading).abs() < wrap(b - t.heading).abs() { a } else { b }
            }
            Turn::Cold => to_radar + std::f64::consts::PI,
            Turn::Course(c) => c,
            Turn::Collide => {
                // The two speeds across the line of sight must be the same. A slow aircraft does its best.
                let across = self.own_speed * to_radar.sin() / t.speed.max(1.0);
                to_radar - across.clamp(-1.0, 1.0).asin()
            }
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
            let rate = TYPES[t.kind].turn * 9.81 / t.speed.max(50.0);
            t.heading += wrap(want - t.heading).clamp(-rate * dt, rate * dt);
            t.pos[0] += t.speed * t.heading.sin() * dt;
            t.pos[1] += t.speed * t.heading.cos() * dt;
            t.fade = t.fade * k + rng.cn() * (1.0 - k * k).sqrt();
        }
        self.civil(rng);
        // A target that is past the radar or far away starts again in front.
        for i in 0..self.targets.len() {
            if self.targets[i].leg.is_some() {
                continue;
            }
            let l = self.look(&self.targets[i]);
            let past = l.range < 1.5 * NM || l.range > 150.0 * NM || (self.platform == Platform::Airborne && l.az.abs() > 1.9);
            if past {
                let (alt, id) = (self.targets[i].pos[2], self.next_id);
                self.next_id += 1;
                let az = (f64::from(rng.f32()) - 0.5) * 1.2;
                let r = if self.targets[i].turn == Turn::Cold { 10.0 } else { 45.0 } * NM * self.near;
                let own = self.own;
                let t = &mut self.targets[i];
                // Another aircraft, of any type.
                t.id = id;
                t.kind = (rng.u64() % HIGH as u64) as usize;
                let ty = &TYPES[t.kind];
                (t.rcs, t.jem, t.speed) = (ty.rcs, ty.blade_rate(), ty.speed * KT);
                t.pos = [own[0] + r * az.sin(), own[1] + r * az.cos(), alt];
                let h = self.steer(&self.targets[i]);
                self.targets[i].heading = h;
            }
        }
    }

    /// The airways near the radar: both ends of each one.
    pub fn airways(&self) -> Vec<[(f64, f64); 2]> {
        if self.traffic { Net::high(self.near).near(self.own[0], self.own[1], AIRWAYS * NM * self.near.max(0.3)) } else { vec![] }
    }

    /// Civil traffic: next waypoints, and new aircraft for those that are far away.
    fn civil(&mut self, rng: &mut Rng) {
        if !self.traffic {
            self.targets.retain(|t| t.leg.is_none());
            return;
        }
        let far = |low: bool, near: f64| if low { LOW_REACH * near.max(0.4) } else { AIRWAYS * near.max(0.3) } * NM;
        let (own, near, air) = (self.own, self.near, self.platform == Platform::Airborne);
        self.targets.retain_mut(|t| {
            let Some(l) = &mut t.leg else { return true };
            let p = l.net.place(l.to);
            // Start the turn before the waypoint, for a round corner.
            if (p.0 - t.pos[0]).hypot(p.1 - t.pos[1]) < 12.0 * t.speed {
                *l = l.next();
            }
            let (x, y) = (t.pos[0] - own[0], t.pos[1] - own[1]);
            let r = x.hypot(y);
            r < 1.1 * far(l.net.low, near) && !(air && x.atan2(y).abs() > 1.9 && r > 12.0 * NM)
        });
        for (low, most) in [(false, AIRLINERS), (true, LIGHT)] {
            let have = |w: &Self| w.targets.iter().filter(|t| t.leg.is_some_and(|l| l.net.low == low)).count();
            // At the start they are in all places. Later, a new one comes from the edge.
            let first = have(self) == 0;
            let mut tries = 0;
            while have(self) < most && tries < 60 {
                tries += 1;
                self.airliner(low, far(low, near), first, rng);
            }
        }
    }

    fn airliner(&mut self, low: bool, far: f64, first: bool, rng: &mut Rng) {
        let net = if low { Net::low(self.near) } else { Net::high(self.near) };
        let mut f = || f64::from(rng.f32());
        let (x, y) = (self.own[0] + (2.0 * f() - 1.0) * far, self.own[1] + (2.0 * f() - 1.0) * far);
        let from = net.node(x, y);
        let links: Vec<_> = net.links(from).collect();
        let leg = Leg { net, from, to: links[((f() * links.len() as f64) as usize).min(links.len() - 1)] };
        let (a, b, k) = (net.place(leg.from), net.place(leg.to), 0.8 * f());
        let at = (a.0 + (b.0 - a.0) * k, a.1 + (b.1 - a.1) * k);
        let (x, y) = (at.0 - self.own[0], at.1 - self.own[1]);
        let r = x.hypot(y);
        if r > far || r < if first { 0.12 } else { 0.7 } * far || (self.platform == Platform::Airborne && x.atan2(y).abs() > 1.6) {
            return;
        }
        // Aircraft on one airway do not start near each other.
        if self.targets.iter().any(|t| (t.pos[0] - at.0).hypot(t.pos[1] - at.1) < 0.06 * far) {
            return;
        }
        let (kind, alt) = if low {
            // Above the hills, 2000 to 4600 ft.
            (CESSNA, 600.0 + 800.0 * f())
        } else {
            let kind = [B737, B737, B737, B757, B747, ATR72][((f() * 6.0) as usize).min(5)];
            // Eastbound flights use the odd levels, and westbound flights use the even ones.
            let level = (f() * 5.0).floor() * 2.0 + if kind == ATR72 { 15.0 } else { 29.0 } + f64::from(u8::from(leg.course().sin() < 0.0));
            (kind, level * 1000.0 * FT * self.near.max(0.35))
        };
        self.spawn(r, x.atan2(y), alt, TYPES[kind].speed * KT, Turn::Hot, 0.0, kind);
        if let Some(t) = self.targets.last_mut() {
            t.leg = Some(leg);
            t.heading = leg.course();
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
