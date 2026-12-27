//! The radar: antenna scan, echo samples, Doppler processing, detection, range and
//! velocity resolution, track-while-scan and single target track (STT).
//!
//! Short cut: the engine does not make the transmitted waveform. It calculates each echo
//! at the output of the matched filter, one complex value for each gate and pulse. The
//! receiver is linear, so the values are the same, and all that comes after is real.

use crate::clutter::{self, Patch};
use crate::dsp::{C32, Plans, Rng, circ, db, off_beam, on_beam, resample, spread, wrap};
use crate::ident::{self, Id, Ident};
use crate::sar::{self, Sar};
use crate::radars::{RADARS, Radar};
use crate::servo::{Axis, Click, Drive};
use crate::sound::{Echo, Tone};
use crate::wave::{self, MPRF_NEED, Mode, Wave};
use crate::world::{Antenna, BEND, C, Hardware, KT, Look, NM, Platform, RE, Scenario, Target, Turn, World};
use std::collections::VecDeque;
use std::f64::consts::TAU;
use std::sync::Arc;

pub const VIDEO_AZ: usize = 240;
pub const VIDEO_R: usize = 512;
pub const ROW: usize = 1024;
pub const ROWS_PER_S: f64 = 60.0;

#[derive(Clone, Copy, PartialEq, Debug)]
#[derive(serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct Controls {
    pub mode: Mode,
    pub platform: Platform,
    pub antenna: Antenna,
    /// A real radar of a fighter, from `RADARS`. It has only its own modes.
    pub radar: Option<usize>,
    /// A modern digital processor behind the old antenna: all modes, and maps of the ground.
    pub modern: bool,
    /// The antenna for a lock, on the same mount. None: the search antenna, with its pencil beam.
    pub track: Option<Antenna>,
    pub scenario: Scenario,
    /// Civil traffic: airliners on airways, and light aircraft at low altitude.
    pub traffic: bool,
    /// Range scale, nautical miles.
    pub scale: f64,
    /// Half of the scan width, degrees. 180 is a full rotation.
    pub scan: f64,
    /// Middle of a scan that is not a full turn, degrees from boresight.
    pub centre: f64,
    pub bars: usize,
    /// Elevation of the scan centre, degrees.
    pub tilt: f64,
    /// Manual steering: azimuth and elevation of the beam in search, degrees. None: the beam scans.
    pub steer: Option<(f64, f64)>,
    /// HPRF velocity search: no FM ranging, the B-scope shows velocity.
    pub velocity: bool,
    /// After the lock, select HPRF, MPRF or LPRF for the target.
    pub auto_prf: bool,
    /// In a lock, the sound is the engine sideband of the target.
    pub hear: bool,
    /// Array: the track beams find the type of each track during the scan.
    pub nctr: bool,
    /// Track while scan: a track with no echo for this time goes off the display, seconds. 0 is the
    /// automatic rule.
    pub timeout: f64,
    /// Pulse mode: subtract the last scan from the video of the B-scope.
    pub mti: bool,
    /// Platform altitude (ft) and speed (kt), airborne only.
    pub alt: f64,
    pub speed: f64,
    pub clutter: bool,
    /// Remove echoes that are stronger in the guard channel.
    pub guard: bool,
    /// What a military aircraft does when the radar locks it.
    pub react: crate::world::React,
    /// The ground map modes, airborne radar only.
    pub sar: sar::Setup,
    /// Stepper drives of the dish, ground radar only.
    pub drive: Drive,
    pub paused: bool,
}

impl Controls {
    /// The radar makes a map of the ground, and does not look for aircraft.
    pub fn mapping(&self) -> bool {
        self.sar.on && self.platform == Platform::Airborne
    }
    /// The hardware in search and in a lock.
    pub fn beams(&self) -> [Hardware; 2] {
        let track = self.track.unwrap_or(self.antenna);
        [Hardware::new(self.platform, &self.antenna, false), Hardware::new(self.platform, &track, true)]
    }
    /// Detection range with the usual power: it sets the distances of the scenario.
    fn scene(&self) -> f64 {
        Hardware::new(self.platform, &self.antenna.usual(), false).reach()
    }
    /// The largest antenna sets the inertia of the mount.
    pub fn mass_size(&self) -> f64 {
        self.track.map_or(0.0, |t| t.size).max(self.antenna.size)
    }
}

/// The mean level in the filters of the notch at which an LPRF gate has ground, relative to the noise.
const GROUND: f32 = 1.25;

/// The largest angle between the airborne antenna and the nose, degrees. A real radar can have less.
pub const GIMBAL: f64 = 100.0;

impl Controls {
    /// The real radar in use, without a modern processor.
    fn original(&self) -> Option<&'static Radar> {
        self.radar.filter(|_| self.platform == Platform::Airborne && !self.modern).map(|i| &RADARS[i])
    }
    pub fn allows(&self, m: Mode) -> bool {
        self.original().is_none_or(|r| r.modes.contains(&m))
    }
    /// The radar can make maps of the ground.
    pub fn maps(&self) -> bool {
        self.original().is_none_or(|r| r.maps)
    }
    /// The radar has MTI and finds the type of a target.
    pub fn digital(&self) -> bool {
        self.original().is_none_or(|r| r.digital)
    }
    /// Auto PRF needs two modes.
    pub fn can_change_prf(&self) -> bool {
        [Mode::Hprf, Mode::Mprf, Mode::Lprf].into_iter().filter(|&m| self.allows(m)).count() > 1
    }
    /// Largest angle between the airborne antenna and the nose, degrees.
    pub fn gimbal(&self) -> f64 {
        let own = if self.antenna.kind == crate::world::Kind::Array { crate::world::ARRAY_SCAN } else { GIMBAL };
        self.radar.map_or(own, |i| RADARS[i].gimbal)
    }

    /// True if the airborne antenna cannot turn to this direction (radians).
    pub fn past_gimbal(&self, az: f64, el: f64) -> bool {
        self.platform == Platform::Airborne && (az.cos() * el.cos()).acos() > self.gimbal().to_radians()
    }

    /// Keep the settings in the limits of the radar.
    pub fn fit(mut self) -> Self {
        if self.platform == Platform::Airborne {
            self.scan = self.scan.min(self.gimbal());
        } else {
            self.radar = None;
        }
        if let Some(r) = self.original().filter(|r| !r.modes.contains(&self.mode)) {
            self.mode = *r.modes.last().unwrap();
        }
        self.auto_prf &= self.can_change_prf();
        self.mti &= self.digital();
        self.hear &= self.digital();
        self.nctr &= self.digital() && self.platform == Platform::Airborne && self.antenna.kind == crate::world::Kind::Array;
        self.sar.on &= self.maps();
        self.sar.gimbal = self.gimbal();
        // A strip map needs an antenna that looks to the side.
        if self.sar.gimbal < 90.0 && self.sar.kind == sar::Type::Strip {
            (self.sar.kind, self.sar.res) = (sar::Type::Spot, 1.0);
        }
        self
    }

    /// How far the middle of the scan can move, degrees. An airborne antenna turns to `gimbal`.
    pub fn centre_limit(&self) -> f64 {
        if self.scan >= 180.0 {
            0.0
        } else if self.platform == Platform::Airborne {
            (self.gimbal() - self.scan).max(0.0)
        } else {
            180.0
        }
    }

    /// Middle of the scan, degrees.
    pub fn middle(&self) -> f64 {
        self.centre.clamp(-self.centre_limit(), self.centre_limit())
    }

    /// An azimuth relative to the middle of the scan, radians.
    pub fn from_middle(&self, az: f64) -> f64 {
        wrap(az - self.middle().to_radians())
    }
}

impl Default for Controls {
    fn default() -> Self {
        Self {
            mode: Mode::Mprf,
            platform: Platform::Airborne,
            antenna: Antenna::of(Platform::Airborne),
            radar: None,
            modern: false,
            track: None,
            scenario: Scenario::Pair,
            traffic: false,
            scale: 80.0,
            scan: 60.0,
            centre: 0.0,
            bars: 2,
            tilt: 0.0,
            steer: None,
            velocity: false,
            auto_prf: false,
            mti: false,
            hear: false,
            nctr: false,
            timeout: 0.0,
            alt: 20_000.0,
            speed: 480.0,
            clutter: true,
            guard: true,
            react: crate::world::React::On,
            sar: sar::Setup::default(),
            drive: Drive::default(),
            paused: false,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub enum Cmd {
    /// Lock the target nearest to this place on the B-scope (azimuth, range). In Pulse mode:
    /// the strongest echo at this place, also when it is the ground.
    Lock(f64, f64),
    /// Select the track nearest to this place, with no lock.
    Select(f64, f64),
    /// Point the antenna and the range gate at this place, and stay there.
    Hold(f64, f64),
    /// Lock the best track.
    LockBest,
    /// Lock the target nearest to the middle of the beam.
    LockBeam,
    /// Move the lock to the strongest echo in a box on the range-Doppler map or the A-scope.
    Pick(Box2),
    Unlock,
    Cursor(f64, f64),
    /// Order the locked target (or all targets) to turn.
    Turn(Turn),
    AddTarget,
    /// A fighter in the direction of the beam: altitude and distance over the ground, metres.
    Spawn(f64, f64, usize, Turn),
    /// Send the dish to its home switches: the step counts are correct again.
    Home,
    Reset,
}

/// A box on the range-Doppler map: folded gates and Doppler of one waveform.
#[derive(Clone, Copy, Debug)]
pub struct Box2 {
    pub wave: Wave,
    /// Azimuth of the beam when the map was made.
    pub az: f64,
    pub gates: (f64, f64),
    /// Hz, relative to the ground in the beam.
    pub doppler: (f64, f64),
}

/// A detection after range and velocity resolution.
#[derive(Clone, Copy, Debug)]
pub struct Plot {
    pub time: f64,
    pub range: Option<f64>,
    pub closure: Option<f64>,
    pub az: f64,
    pub el: f64,
    pub snr_db: f32,
    /// Width of the beam that made this plot, radians.
    pub bw: f64,
    /// A track beam of an array made this plot, not the search scan.
    pub beam: bool,
}

impl Plot {
    /// The time that the plot stays on the displays. A search plot stays for two scans. A track beam
    /// comes again after a short time, so its plot stays only until the next ones.
    pub fn life(&self, frame_s: f64) -> f64 {
        if self.beam { (2.2 * frame_s).min(TRAIL) } else { 2.2 * frame_s }
    }
}

/// The longest time on the displays for a plot from a track beam, seconds.
const TRAIL: f64 = 3.0;

#[derive(Clone, Debug)]
pub struct Track {
    pub id: u32,
    pub pos: [f64; 3],
    pub vel: [f64; 3],
    pub hits: u32,
    pub last: f64,
    /// Time of the last hit that counts: a beam that stays on a target gives one hit each second.
    seen: f64,
    pub snr_db: f32,
    /// Variances of the place and the speed on each axis, and between them.
    var: [f64; 3],
    /// Hits that confirm the track: two when the Doppler agrees also.
    need: u32,
    /// Time of the last beam that an array sent to this track.
    asked: f64,
    /// NCTR in the scan: the type and its probability, and the time of the last try.
    pub kind: Option<(&'static str, f32)>,
    tried: f64,
}

/// NCTR in the scan stops after this time on one track, and tries the track again later, seconds.
/// MPRF: the radar looks for the true range of an echo up to this distance, m.
const MPRF_FAR: f64 = 160.0 * NM;
/// Largest speed of the mount of an array, radians each second.
const PLATE_RATE: f64 = 60.0 * std::f64::consts::PI / 180.0;
const TYPE_TIME: f64 = 10.0;
const TYPE_AGAIN: f64 = 20.0;

/// An array with track beams loses a track that has no echo for this time, seconds.
const TIMEOUT: f64 = 8.0;
/// The image of a selected track continues through a time with no echo that is this long, seconds.
const TRACK_GAP: f64 = 6.0;

/// An array sends a beam to each track after this time, seconds.
const UPDATE: f64 = 1.0;

/// Speed noise of a target that turns with about 1.5 g, for the track filter.
const TURN: f64 = 15.0 * 15.0;

/// Angle accuracy (one sigma) of an echo: a strong echo gives a small part of the beam width.
pub fn accuracy(bw: f64, snr_db: f32) -> f64 {
    bw * (0.6 / 10f64.powf(f64::from(snr_db) / 20.0)).clamp(0.03, 0.4)
}

impl Track {
    pub fn firm(&self) -> bool {
        self.hits >= self.need
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Stt {
    pub range: f64,
    pub closure: f64,
    pub az: f64,
    pub el: f64,
    az_rate: f64,
    el_rate: f64,
    pub snr_db: f32,
    /// Seconds since the last good measurement.
    pub coast: f64,
    pub since: f64,
    /// The predicted Doppler is in the clutter notch.
    pub notched: bool,
    /// The echo went into the ground clutter: the lock runs on the last good path.
    pub memory: bool,
    /// Usual strength of the echo, dB, and the usual angle rates. The memory uses them.
    level: f64,
    usual: (f64, f64),
    /// An echo that can end the memory: closure, distance from the gate (m), and how often.
    again: (f64, f64, u32),
    /// Not a track: the antenna stays at one place.
    pub hold: bool,
    /// The pencil beam is on.
    pub narrow: bool,
    good: u32,
    /// Good measurements since the last change of the mode.
    fresh: u32,
    wave: Option<Wave>,
    /// HPRF: CPIs since the last FM ranging, and its last range errors.
    turns: u32,
    fm: ([f64; 9], usize),
    /// After HPRF, which measures range poorly: search for the true range.
    find: Option<Find>,
    /// MPRF: sum and number of the last range errors.
    lag: (f64, u32, f64),
    /// Closure minus the rate of the measured range, m/s. It is not zero on a wrong line.
    slip: f64,
    /// Move the lock to the echo in this box. The number counts the CPIs without an echo.
    pick: Option<(Box2, u32)>,
    /// LPRF: the speed comes from the Doppler. Before that, it comes from the range.
    doppler: bool,
    /// LPRF: the Doppler was not at the expected place in this number of CPIs.
    off: u32,
    fit: Fit,
    /// LPRF: do not change the PRF before this time.
    keep: f64,
    /// How far the target can be from the start range, m. An old LPRF plot has no speed.
    blur: f64,
    /// The speed comes from Pulse mode, so the first Doppler gate is wide.
    late: bool,
    /// CPIs that show a stronger line of the same target at the correct speed.
    votes: u32,
    /// The closure of the last second, m/s: in a turn it is different from the closure now.
    slow: f64,
}

/// LPRF: a straight line through the measured ranges, relative to the range from the Doppler speed.
/// Its slope shows if the Doppler is in the wrong fold.
#[derive(Clone, Copy, Debug, Default)]
struct Fit {
    /// Range from the Doppler speed only, relative to the start, m.
    range: f64,
    time: f64,
    start: f64,
    /// Sums of 1, t, y, t*t, t*y, y*y.
    sum: [f64; 6],
}

impl Fit {
    fn add(&mut self, measured: f64) {
        if self.sum[0] == 0.0 {
            (self.start, self.range, self.time) = (measured, 0.0, 0.0);
        }
        let (t, y) = (self.time, measured - self.start - self.range);
        for (s, v) in self.sum.iter_mut().zip([1.0, t, y, t * t, t * y, y * y]) {
            *s += v;
        }
    }

    /// Slope and its standard error, m/s.
    fn slope(&self) -> (f64, f64) {
        let [n, t, y, tt, ty, yy] = self.sum;
        let (vt, vy, c) = (tt - t * t / n, yy - y * y / n, ty - t * y / n);
        (c / vt, ((vy - c * c / vt).max(0.0) / (n - 2.0) / vt).sqrt())
    }
}

/// Range errors in some CPIs, in gates. Each PRF folds them in a different way.
#[derive(Clone, Copy, Debug, Default)]
struct Find {
    seen: [Option<(f64, f64)>; 8],
    n: usize,
    tries: u32,
}

impl Find {
    /// The range error (gates) at which most of the CPIs agree.
    fn result(&self) -> Option<f64> {
        let mut best: Option<(usize, f64, f64)> = None;
        for i in -120..=120 {
            let x = f64::from(i) * 0.5;
            let d = || self.seen.iter().flatten().map(|(off, gates)| circ(off - x, *gates)).filter(|d| d.abs() < 1.0);
            let count = d().count();
            let miss = d().map(f64::abs).sum::<f64>();
            if count >= 4 && best.is_none_or(|b| count > b.0 || count == b.0 && miss < b.2) {
                best = Some((count, x + d().sum::<f64>() / count as f64, miss));
            }
        }
        best.map(|b| b.1)
    }
}

impl Stt {
    /// Move the angles on by `dt`. High up, the angle rates change fast in a straight flight, so
    /// the flight is a straight line in space.
    fn glide(&mut self, dt: f64) {
        if self.el < 0.8 {
            self.az = wrap(self.az + self.az_rate * dt);
            self.el += self.el_rate * dt;
            return;
        }
        let ((sa, ca), (se, ce)) = (self.az.sin_cos(), self.el.sin_cos());
        // Across, up and away from the radar, in a frame of one metre range.
        let (vx, vy, vr) = (self.az_rate * ce, self.el_rate, -self.closure / self.range);
        let v = [vx * ca - vy * se * sa + vr * ce * sa, -vx * sa - vy * se * ca + vr * ce * ca, vy * ce + vr * se];
        let p = [ce * sa + v[0] * dt, ce * ca + v[1] * dt, se + v[2] * dt];
        let flat = p[0].hypot(p[1]).max(1e-4);
        let r = flat.hypot(p[2]);
        (self.az, self.el) = (p[0].atan2(p[1]), p[2].atan2(flat));
        self.az_rate = (v[0] * p[1] - v[1] * p[0]) / (flat * flat);
        self.el_rate = (v[2] * flat - p[2] * (p[0] * v[0] + p[1] * v[1]) / flat) / (r * r);
        // The closure is zero overhead, and then the target goes away. A new lock has noisy
        // rates, and with an echo the radar measures the closure.
        if self.coast > 0.1 && self.good > 40 {
            self.closure = -(v[0] * p[0] + v[1] * p[1] + v[2] * p[2]) / r * self.range;
        }
    }

    /// The same track after a change of the mode.
    fn changed(self, from: Mode, to: Mode) -> Self {
        let find = (from == Mode::Hprf && matches!(to, Mode::Mprf | Mode::Lprf) && self.locked()).then(Find::default);
        // HPRF and MPRF measure the speed well, and LPRF continues with it.
        let doppler = matches!(from, Mode::Hprf | Mode::Mprf) && self.locked();
        Self { doppler, off: 0, fit: Fit::default(), wave: None, turns: 0, fresh: 0, fm: ([0.0; 9], 0), find, lag: (0.0, 0, f64::NAN), slip: 0.0, pick: None, votes: 0, slow: self.closure, ..self }
    }
    pub fn locked(&self) -> bool {
        self.good >= 5
    }
}

/// One detection in one CPI, still ambiguous.
#[derive(Clone, Copy, Debug)]
struct Det {
    g: f64,
    f: f64,
    p: f32,
    daz: f64,
    del: f64,
    /// The guard channel is stronger: the echo came through a sidelobe.
    side: bool,
}

pub struct RdMap {
    pub gates: usize,
    pub bins: usize,
    /// dB above the noise, gate rows, Doppler from -PRF/2 to PRF/2.
    pub db: Vec<f32>,
    pub wave: Wave,
}

#[derive(Clone)]
pub struct WfRow {
    pub doppler: Arc<Vec<f32>>,
    pub range: Arc<Vec<f32>>,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Truth {
    pub id: u32,
    pub look: Look,
    pub clutter_rel: f64,
    /// The type of a civil aircraft.
    pub civil: Option<&'static str>,
}

impl Truth {
    /// Name for the hints: `T4`, or `747 9` for a civil aircraft.
    pub fn name(&self) -> String {
        self.civil.map_or_else(|| format!("T{}", self.id), |c| format!("{c} {}", self.id))
    }
}

/// All that the window needs.
#[derive(Clone)]
pub struct View {
    pub time: f64,
    pub az: f64,
    pub el: f64,
    pub bar: usize,
    /// Array: the azimuth of its plate, radians.
    pub plate: f64,
    /// Array: this beam goes to a track.
    pub visit: bool,
    /// Array: the track that NCTR examines now, and a scan that continues during the lock.
    pub typing: Option<u32>,
    /// The track that the user selected.
    pub picked: Option<u32>,
    pub shared: bool,
    /// The mode in use: Auto PRF can change it in a lock.
    pub mode: Mode,
    pub wave: Wave,
    pub vm: f64,
    pub notch: f64,
    /// Range gates in which the notch is in use, first and end.
    pub notch_gates: Vec<(usize, usize)>,
    pub hw: Hardware,
    pub rd: Option<Arc<RdMap>>,
    pub profile: Arc<Vec<f32>>,
    pub plots: Vec<Plot>,
    pub tracks: Vec<Track>,
    pub truth: Vec<Truth>,
    pub stt: Option<Stt>,
    /// What the radar knows about the type of the locked target.
    pub id: Option<Arc<Id>>,
    pub frame_s: f64,
    pub cursor: (f64, f64),
    /// Ground map: direction of the antenna, and the part of the aperture that is complete.
    pub sar: Option<(f64, f32)>,
    pub message: String,
    pub dets: usize,
    pub load: f32,
    pub wf_span: f64,
    pub own: [f64; 3],
    pub own_vel: [f64; 3],
    /// Both ends of each airway near the radar, metres east and north.
    pub airways: Vec<[(f64, f64); 2]>,
    /// Dish axes: azimuth and elevation.
    pub dish: (Axis, Axis),
    /// True pointing error on the locked target, degrees, for the last seconds.
    pub errors: Vec<[f32; 2]>,
}

/// One cell of the clutter map: the echo level in this scan and in the scan before.
#[derive(Clone, Copy, Default)]
struct Cell {
    now: (f64, f32),
    old: (f64, f32),
}

/// Clutter map of the pulse mode. An echo that was there in the last scan is the ground.
#[derive(Default)]
struct Map {
    cells: Vec<Cell>,
    az: usize,
    /// Range cell, metres.
    dr: f64,
}

impl Map {
    const RANGE: usize = 1024;
    /// Each bar looks at other ground, so it has its own map.
    const BARS: usize = 4;

    fn index(&self, bar: usize, az: f64, r: f64) -> Option<usize> {
        let j = (az / TAU).rem_euclid(1.0) * self.az as f64;
        (r >= 0.0 && r < self.dr * Self::RANGE as f64).then(|| (bar * self.az + j as usize % self.az) * Self::RANGE + (r / self.dr) as usize)
    }

    /// The highest level near this place in the last scan. None: no scan in the last `age`
    /// seconds.
    /// `v` is the closing speed of the ground: its echoes were farther away.
    #[allow(clippy::too_many_arguments)]
    fn before(&self, bar: usize, az: f64, r: f64, v: f64, now: f64, frame: f64, age: f64) -> Option<f32> {
        let da = TAU / self.az as f64;
        let mut top: Option<f32> = None;
        for i in -2..=2 {
            let cell = |r: f64| self.index(bar, az + f64::from(i) * da, r).map(|k| self.cells[k]);
            let pick = |c: Cell| if now - c.now.0 > 0.4 * frame { c.now } else { c.old };
            let Some(t) = cell(r).map(|c| pick(c).0).filter(|t| *t > 0.0 && now - t < age) else { continue };
            for k in -1i32..=1 {
                if let Some(c) = cell(r + v * (now - t) + f64::from(k) * self.dr) {
                    top = Some(top.unwrap_or(0.0).max(pick(c).1));
                }
            }
        }
        top
    }

    /// Write the levels of one beam position.
    #[allow(clippy::too_many_arguments)]
    fn write(&mut self, bar: usize, az: f64, bw: f64, power: &[f32], gate: f64, now: f64, frame: f64) {
        let da = TAU / self.az as f64;
        let half = (0.35 * bw / da).ceil() as i64;
        for i in -half..=half {
            for (g, p) in power.iter().enumerate() {
                let Some(k) = self.index(bar, az + i as f64 * da, (g as f64 + 0.5) * gate) else { break };
                let c = &mut self.cells[k];
                if now - c.now.0 > 0.4 * frame {
                    c.old = c.now;
                    c.now = (now, *p);
                } else {
                    c.now = (now, p.max(c.now.1));
                }
            }
        }
    }
}

/// Join two CPIs with different PRFs. A true echo has the same range in the two. An echo from
/// beyond the PRF interval is in one of them only, and the lower level removes it.
fn join(a: &Cpi, b: &Cpi) -> (Cpi, Vec<f32>) {
    let (n, m) = (a.wave.pulses, b.wave.pulses);
    let ng = a.wave.gates.min(b.wave.gates);
    let ch = std::array::from_fn(|c| (0..ng).flat_map(|g| a.ch[c][g * n..(g + 1) * n].iter().chain(&b.ch[c][g * m..(g + 1) * m])).copied().collect());
    let level = |x: &[C32]| x.iter().map(|v| v.norm_sqr()).sum::<f32>() / x.len() as f32;
    let power = (0..ng)
        .map(|g| {
            let (p, q) = (level(&a.ch[0][g * n..(g + 1) * n]), level(&b.ch[0][g * m..(g + 1) * m]));
            if p.max(q) > 1.7 * p.min(q) { p.min(q) } else { (p + q) / 2.0 }
        })
        .collect();
    (Cpi { wave: Wave { gates: ng, pulses: n + m, ..a.wave }, ch, ..*b }, power)
}

struct Dwell {
    waves: Vec<Wave>,
    next: usize,
    dets: Vec<Vec<Det>>,
    /// Where the beam was in each CPI: a dish turns during the dwell.
    beams: Vec<(f64, f64)>,
    /// The samples of the sum channel and the speed of the ground in the beam, for the sound.
    heard: Vec<(Wave, Vec<C32>, f64)>,
}

/// Remove the steady echoes: the part of each gate that changes slowly from pulse to pulse.
/// Returns the mean power of the part that it removes at one gate.
fn cancel(cpi: &mut Cpi, curves: usize, gate: usize) -> f32 {
    let n = cpi.wave.pulses;
    // The slow curves (constant, line, parabola and more), orthogonal and with unit energy.
    let mut slow: Vec<Vec<f32>> = vec![];
    for order in 0..curves as i32 {
        let mut c: Vec<f32> = (0..n).map(|i| (2.0 * i as f32 / (n - 1) as f32 - 1.0).powi(order)).collect();
        for q in &slow {
            let k: f32 = c.iter().zip(q).map(|(a, b)| a * b).sum();
            c.iter_mut().zip(q).for_each(|(a, b)| *a -= k * b);
        }
        let e = c.iter().map(|x| x * x).sum::<f32>().sqrt();
        c.iter_mut().for_each(|x| *x /= e);
        slow.push(c);
    }
    // The mean noise stays the same.
    let gain = (n as f32 / (n - slow.len()) as f32).sqrt();
    let near = gate.saturating_sub(1).min(cpi.wave.gates - 1)..(gate + 2).min(cpi.wave.gates);
    let part = |line: &[C32]| slow.iter().map(|q| line.iter().zip(q).map(|(v, b)| *v * *b).sum::<C32>().norm_sqr()).sum::<f32>() / n as f32;
    let removed = near.map(|g| part(&cpi.ch[0][g * n..(g + 1) * n])).fold(0.0, f32::max);
    for ch in &mut cpi.ch {
        for line in ch.chunks_exact_mut(n) {
            for q in &slow {
                let k: C32 = line.iter().zip(q).map(|(v, b)| *v * *b).sum();
                line.iter_mut().zip(q).for_each(|(v, b)| *v -= k * *b);
            }
            line.iter_mut().for_each(|v| *v *= gain);
        }
    }
    removed
}

/// What the locked beam saw in a short time, for MTI in a lock. The locked echo is not in it.
struct Past {
    time: f64,
    beam: (f64, f64),
    count: f32,
    power: Vec<f32>,
}

pub struct Engine {
    pub ctl: Controls,
    pub world: World,
    /// The beam in use: `beams[0]` for search and `beams[1]` for a track.
    pub hw: Hardware,
    beams: [Hardware; 2],
    rng: Rng,
    plans: Plans,
    /// LPRF: the measured ground level in each gate, relative to the noise.
    ground: Vec<f32>,
    patches: Vec<Patch>,
    patch_time: f64,
    /// The beam for which the patches are correct: azimuth, elevation, pencil beam.
    patch_beam: (f64, f64, bool),
    /// Phase of the oscillator that puts main-lobe clutter at zero Doppler.
    nco: f64,
    az: f64,
    dir: f64,
    bar: usize,
    turn: usize,
    /// Complete scans of all bars, and the time of the last one that counts. Short scans count together.
    sweeps: usize,
    swept: f64,
    frame_start: f64,
    frame_s: f64,
    dwell: Option<Dwell>,
    /// Array: the direction of this dwell when it is a beam to a track, and not a part of the scan.
    visit: Option<(f64, f64)>,
    /// The last dwell was a beam to a track.
    visited: bool,
    /// Azimuth of the plate of an array on its mount, radians.
    plate: f64,
    /// The track of this beam.
    visit_for: Option<u32>,
    /// The track of the locked target. The lock moves it.
    carried: Option<u32>,
    /// NCTR in the scan: the track that the radar examines now, and the start time.
    job: Option<(u32, f64)>,
    /// A lock with an array: this CPI belongs to the scan, and its pictures and sounds are not used.
    quiet: bool,
    /// The selected track, and the time of its selection. `look` finds its type.
    chosen: Option<(u32, f64)>,
    look: Ident,
    side: bool,
    /// The ground levels of the scan during a lock.
    ground2: Vec<f32>,
    /// The first of the two CPIs of a Pulse scan.
    first: Option<Cpi>,
    pub stt: Option<Stt>,
    pub tracks: Vec<Track>,
    next_track: u32,
    pub plots: VecDeque<Plot>,
    map: Map,
    cursor: (f64, f64),
    /// Auto PRF: the mode of this lock, and the time of the last change.
    picked: Option<(Mode, f64)>,
    /// A mode that lost the echo, and the time until which it is not used.
    avoid: (Mode, f64),
    pub video: Vec<f32>,
    /// The echoes of the last seconds in a Pulse lock, the newest at the end.
    past: VecDeque<Past>,
    /// Time of the last paint of each video column.
    painted: Vec<f64>,
    pub rows: VecDeque<WfRow>,
    /// Mean power of the last CPIs in each gate, in a Pulse lock.
    joined: Vec<f32>,
    row: Option<WfRow>,
    row_time: f64,
    rd: Option<Arc<RdMap>>,
    profile: Arc<Vec<f32>>,
    message: (String, f64),
    dets: usize,
    last_wave: Wave,
    pub echo: Option<Echo>,
    /// The sound of the last dwell of a scan.
    playing: VecDeque<Echo>,
    /// Phase, amplitude and pitch of the echo in that sound.
    hum: (f64, C32, f64),
    pub tone: Option<Tone>,
    pub dish: (Axis, Axis),
    pub clicks: Vec<Click>,
    errors: VecDeque<[f32; 2]>,
    pub sar: Sar,
    pub ident: Ident,
}

struct Cpi {
    wave: Wave,
    /// Sum, azimuth difference, elevation difference and guard.
    ch: [Vec<C32>; 4],
    vm: f64,
}

impl Engine {
    pub fn new(ctl: Controls, seed: u64) -> Self {
        let ctl = ctl.fit();
        let beams = ctl.beams();
        let mut e = Self {
            ctl,
            world: World::new(ctl.platform, ctl.scenario, ctl.scene(), 0.0),
            hw: beams[0],
            beams,
            rng: Rng::new(seed),
            plans: Plans::default(),
            patches: vec![],
            patch_time: -1.0,
            patch_beam: (0.0, 0.0, false),
            nco: 0.0,
            az: 0.0,
            dir: 1.0,
            bar: ctl.bars - 1,
            turn: 0,
            sweeps: 0,
            swept: 0.0,
            frame_start: 0.0,
            frame_s: 5.0,
            dwell: None,
            visit: None,
            visited: false,
            plate: 0.0,
            visit_for: None,
            carried: None,
            job: None,
            quiet: false,
            chosen: None,
            look: {
                let mut look = Ident::new(seed ^ 0x5e1e);
                look.gap = TRACK_GAP;
                look
            },
            side: false,
            ground2: vec![],
            first: None,
            stt: None,
            tracks: vec![],
            next_track: 1,
            plots: VecDeque::new(),
            map: Map::default(),
            ground: vec![],
            cursor: (0.0, 20.0 * NM),
            picked: None,
            avoid: (Mode::Mprf, 0.0),
            video: vec![0.0; VIDEO_AZ * VIDEO_R],
            past: VecDeque::new(),
            painted: vec![-1.0; VIDEO_AZ],
            rows: VecDeque::new(),
            joined: vec![],
            row: None,
            row_time: 0.0,
            rd: None,
            profile: Arc::new(vec![0.0; ROW]),
            message: (String::new(), 0.0),
            dets: 0,
            last_wave: wave::dwell(ctl.mode, ctl.scale, 0)[0],
            echo: None,
            playing: VecDeque::new(),
            hum: (0.0, C32::default(), 600.0),
            tone: None,
            dish: Default::default(),
            clicks: vec![],
            errors: VecDeque::new(),
            sar: Sar::new(seed),
            ident: Ident::new(seed),
        };
        e.fly();
        e
    }

    fn fly(&mut self) {
        if self.ctl.platform == Platform::Airborne {
            self.world.alt = self.ctl.alt * crate::world::FT;
            self.world.own_speed = self.ctl.speed * crate::world::KT;
        }
    }

    /// The echo level that the track antenna will have, dB: the level now, and the difference of
    /// the two radars.
    fn track_snr(&self, s: &Stt) -> f64 {
        let high = self.world.own[2] + s.range * s.el.sin();
        let level = |h: &Hardware| 10.0 * (h.snr1(1e-6) * h.air(self.world.own[2], high, s.range)).log10();
        f64::from(s.snr_db) + level(&self.beams[1].steered(self.off_plate(s.az), s.el)) - level(&self.hw)
    }

    pub fn control(&mut self, c: Controls) {
        let c = c.fit();
        let old = std::mem::replace(&mut self.ctl, c);
        if old.platform != c.platform {
            self.dish = (Axis::at(self.az), Axis::at(0.0));
        }
        // Another power changes the echoes, but not the scene.
        if old.antenna.usual() == c.antenna.usual() && old.platform == c.platform && (old.antenna != c.antenna || old.track != c.track) {
            let before = self.beams;
            self.beams = c.beams();
            // The levels of the ground and of the locked echo change with the power.
            self.map = Map::default();
            self.past.clear();
            self.patch_time = -1.0;
            if let Some(s) = self.stt.as_mut().filter(|_| old.track.map(Antenna::usual) == c.track.map(Antenna::usual)) {
                let i = usize::from(s.narrow);
                let more = 10.0 * (self.beams[i].peak_w / before[i].peak_w).log10();
                s.level += more;
                s.snr_db += more as f32;
            }
        }
        if old.platform != c.platform || old.antenna.usual() != c.antenna.usual() {
            self.beams = c.beams();
            self.hw = self.beams[0];
            self.sar.stop();
            self.patch_time = -1.0;
            self.world = World::new(c.platform, c.scenario, c.scene(), self.world.time);
            self.clear();
        } else if old.scenario != c.scenario {
            self.world.load(c.scenario);
            self.clear();
        }
        if old.mapping() != c.mapping() {
            // A map needs all pulses: there is no search and no lock.
            self.sar.stop();
            self.stt = None;
            self.row = None;
            self.clear();
        }
        self.fly();
        if old.mode != c.mode && self.picked.is_none() {
            self.stt = self.stt.map(|s| s.changed(old.mode, c.mode));
        }
        if old.mode != c.mode || old.scale != c.scale || old.velocity != c.velocity {
            self.dwell = None;
            self.plots.clear();
            self.video.fill(0.0);
            if old.velocity != c.velocity {
                self.tracks.clear();
            }
        }
        if old.steer.is_some() != c.steer.is_some() {
            // The last scan does not agree with a beam that stays at one place.
            self.map = Map::default();
            self.dwell = None;
            self.frame_start = self.world.time;
            if c.steer.is_some() {
                self.frame_s = 3.0;
            }
        }
        if let Some((az, _)) = c.steer {
            self.cursor.0 = wrap(az.to_radians());
        }
        if old.scan != c.scan || old.bars != c.bars || old.middle() != c.middle() {
            self.video.fill(0.0);
            // Keep the cursor on the scope.
            if c.from_middle(self.cursor.0).abs() > c.scan.to_radians() {
                self.cursor.0 = c.middle().to_radians();
            }
            self.bar = self.bar.min(c.bars - 1);
        }
    }

    fn clear(&mut self) {
        self.stt = None;
        self.dwell = None;
        self.pick_track(None);
        self.tracks.clear();
        self.plots.clear();
        self.map = Map::default();
        self.video.fill(0.0);
    }

    fn pick_track(&mut self, id: Option<u32>) {
        if self.chosen.map(|p| p.0) != id {
            self.chosen = id.map(|id| (id, self.world.time));
            self.look.stop();
        }
    }

    fn say(&mut self, s: &str) {
        self.message = (s.to_string(), self.world.time);
    }

    pub fn command(&mut self, c: Cmd) {
        if self.ctl.mapping() && matches!(c, Cmd::Lock(..) | Cmd::Select(..) | Cmd::Hold(..) | Cmd::LockBest | Cmd::LockBeam | Cmd::Pick(_) | Cmd::Cursor(..)) {
            return;
        }
        match c {
            Cmd::Lock(az, range) => {
                self.cursor = (az, range);
                let pulse = self.mode() == Mode::Pulse;
                // Distance on the scope: one beam width is equal to one mile.
                let d = |a: f64, el: f64, r: f64| (wrap(a - az) * el.cos() / self.hw.bw_az).hypot((r - range) / NM);
                let mut best: Option<(f64, Stt)> = None;
                for t in self.tracks.iter().filter(|t| t.firm()) {
                    let s = self.stt_from_track(t);
                    let q = d(s.az, s.el, s.range) - 1.0;
                    if best.as_ref().is_none_or(|b| q < b.0) {
                        best = Some((q, s));
                    }
                }
                for p in &self.plots {
                    let (Some(r), true) = (p.range, self.world.time - p.time < 1.5 * self.frame_time()) else { continue };
                    let q = d(p.az, p.el, r);
                    if best.as_ref().is_none_or(|b| q < b.0) {
                        let (vc, age) = (p.closure.unwrap_or(0.0), self.world.time - p.time);
                        let blur = if p.closure.is_some() || pulse { 0.0 } else { 350.0 * age };
                        best = Some((q, Stt { blur, ..self.stt_new(r - vc * age, vc, p.az, p.el) }));
                    }
                }
                if pulse && best.as_ref().is_none_or(|b| b.0 > 1.0) {
                    // No plot here: open the gate at the click and take what is in it.
                    best = Some((0.0, self.stt_new(range, self.still(az), az, self.scan_el())));
                }
                match best {
                    Some((q, s)) if q < 4.0 => self.start_stt(s),
                    _ => self.say("NO TARGET AT CURSOR"),
                }
            }
            Cmd::Select(az, range) => {
                self.cursor = (az, range);
                let d = |t: &Track| {
                    let s = self.stt_from_track(t);
                    (wrap(s.az - az) * s.el.cos() / self.hw.bw_az).hypot((s.range - range) / NM)
                };
                let best = self.tracks.iter().filter(|t| t.firm()).map(|t| (d(t), t.id)).min_by(|a, b| a.0.total_cmp(&b.0)).filter(|b| b.0 < 4.0);
                self.pick_track(best.map(|b| b.1));
                if best.is_none() {
                    self.say("NO TRACK HERE · DOUBLE-CLICK LOCKS AN ECHO");
                }
            }
            Cmd::Hold(az, range) => {
                self.cursor = (az, range);
                let s = self.stt_new(range, self.still(az), az, self.scan_el());
                if !self.ctl.past_gimbal(s.az, s.el) {
                    self.start_stt(Stt { hold: true, ..s });
                    self.say("HOLD");
                } else {
                    self.say("GIMBAL LIMIT");
                }
            }
            Cmd::LockBest => {
                let own = self.world.own;
                // The pulse mode also makes tracks on the ground: take a target that moves.
                let moves = |t: &Track| {
                    let d: [f64; 3] = std::array::from_fn(|i| t.pos[i] - own[i]);
                    let r = d.iter().map(|v| v * v).sum::<f64>().sqrt();
                    self.mode() != Mode::Pulse || (0..3).map(|i| t.vel[i] * d[i] / r).sum::<f64>().abs() > 60.0
                };
                let best = self.tracks.iter().filter(|t| t.firm()).max_by(|a, b| {
                    let k = |t: &Track| (moves(t), t.hits.min(8), (t.snr_db * 10.0) as i64);
                    k(a).cmp(&k(b))
                });
                match best.map(|t| self.stt_from_track(t)) {
                    Some(s) => self.start_stt(s),
                    None => self.say("NO TRACK TO LOCK"),
                }
            }
            Cmd::LockBeam => {
                let beam = (self.az, self.scan_el());
                let q = |s: &Stt| {
                    let (a, e) = off_beam(beam, s.az, s.el);
                    (a / self.hw.bw_az).hypot(e / self.hw.bw_el)
                };
                let tracks = self.tracks.iter().filter(|t| t.firm()).map(|t| self.stt_from_track(t));
                let plots = self.plots.iter().filter_map(|p| {
                    let (r, vc, dt) = (p.range?, p.closure.unwrap_or(0.0), self.world.time - p.time);
                    let blur = if p.closure.is_some() || self.mode() == Mode::Pulse { 0.0 } else { 350.0 * dt };
                    (dt < 1.5).then(|| Stt { blur, ..self.stt_new(r - vc * dt, vc, p.az, p.el) })
                });
                // A track is better than one plot.
                let near = |s: &Stt| q(s) < 1.0;
                let best = tracks.filter(near).min_by(|a, b| q(a).total_cmp(&q(b))).or_else(|| plots.filter(near).min_by(|a, b| q(a).total_cmp(&q(b))));
                match best {
                    Some(s) => self.start_stt(s),
                    None => self.say("NO TARGET IN THE BEAM"),
                }
            }
            Cmd::Pick(b) => {
                if let Some(s) = self.stt.as_mut() {
                    s.pick = Some((b, 0));
                    s.find = None;
                    return;
                }
                let w = b.wave;
                if self.mode() == Mode::Pulse {
                    // The A-scope shows the true range.
                    self.command(Cmd::Lock(b.az, (b.gates.0 + b.gates.1) / 2.0 * w.gate_m()));
                    return;
                }
                // In a scan: a track or plot that folds into the box.
                let bin = w.prf() / w.pulses as f64;
                let inside = |s: &Stt| {
                    let vm = clutter::main_lobe_speed(&self.world, s.az, s.el);
                    let f = circ(2.0 * (s.closure - vm) / self.hw.lambda, w.prf());
                    let g = w.fold(s.range);
                    wrap(s.az - b.az).abs() * s.el.cos() < 2.0 * self.hw.bw_az && g > b.gates.0 - 2.0 && g < b.gates.1 + 2.0 && f > b.doppler.0 - 2.0 * bin && f < b.doppler.1 + 2.0 * bin
                };
                let tracks = self.tracks.iter().filter(|t| t.firm()).map(|t| (t.snr_db + 100.0, self.stt_from_track(t)));
                let plots = self.plots.iter().filter_map(|p| {
                    let (r, vc, dt) = (p.range?, p.closure?, self.world.time - p.time);
                    (dt < 1.5 * self.frame_time()).then(|| (p.snr_db, self.stt_new(r - vc * dt, vc, p.az, p.el)))
                });
                let best = tracks.chain(plots).filter(|(_, s)| inside(s)).max_by(|a, b| a.0.total_cmp(&b.0));
                match best {
                    Some((_, s)) => self.start_stt(s),
                    None => self.say("NO TARGET IN THE BOX"),
                }
            }
            Cmd::Unlock => {
                if self.stt.take().is_some() {
                    self.say("LOCK RELEASED");
                    self.dwell = None;
                } else {
                    self.pick_track(None);
                }
            }
            Cmd::Cursor(az, range) => {
                self.cursor = (az, range);
                // A held dish follows the cursor.
                let still = self.still(az);
                if let Some(s) = self.stt.as_mut().filter(|s| s.hold) {
                    (s.az, s.range, s.closure) = (az, range, still);
                }
            }
            Cmd::Turn(turn) => {
                let id = self.stt.and_then(|s| self.nearest(&s)).map(|t| t.id);
                for t in &mut self.world.targets {
                    // Civil aircraft stay on their routes.
                    if t.leg.is_none() && id.is_none_or(|i| i == t.id) {
                        t.turn = turn;
                        t.cycle = 0.0;
                    }
                }
            }
            Cmd::AddTarget => {
                let az = (f64::from(self.rng.f32()) - 0.5) * 1.4;
                let r = (15.0 + 40.0 * f64::from(self.rng.f32())) * NM;
                let alt = (3.0 + 30.0 * f64::from(self.rng.f32())) * 304.8;
                let kind = (self.rng.u64() % ident::HIGH as u64) as usize;
                self.world.spawn(r, az, alt, ident::TYPES[kind].speed * KT, Turn::Hot, 0.0, kind);
            }
            Cmd::Spawn(alt, distance, kind, turn) => {
                let az = self.stt.map_or(self.az, |s| s.az);
                self.world.spawn(distance, az, alt, ident::TYPES[kind].speed * KT, turn, 0.0, kind);
                let way = match turn {
                    Turn::Course(c) => format!("COURSE {:03.0}", c.to_degrees().rem_euclid(360.0)),
                    Turn::Cold => "OUTBOUND".into(),
                    Turn::Collide => "COLLISION COURSE".into(),
                    _ => "INBOUND".into(),
                };
                let name = ident::TYPES[kind].name;
                if turn == Turn::Collide && self.world.own_speed * az.sin().abs() > ident::TYPES[kind].speed * KT {
                    self.say(&format!("{name} IS TOO SLOW TO MEET YOU FROM THIS SIDE"));
                } else {
                    self.say(&format!("{name} IN THE BEAM DIRECTION, {way}"));
                }
            }
            Cmd::Home => {
                self.dish.0.home();
                self.dish.1.home();
                self.say("DISH HOMED");
            }
            Cmd::Reset => {
                self.world = World::new(self.ctl.platform, self.ctl.scenario, self.ctl.scene(), self.world.time);
                self.fly();
                self.clear();
            }
        }
    }

    /// The true target that the lock is on, if there is one near.
    pub fn nearest(&self, s: &Stt) -> Option<&Target> {
        let q = |t: &Target| {
            let l = self.world.look(t);
            (wrap(l.az - s.az) * s.el.cos() * s.range).hypot(l.range - s.range)
        };
        self.world.targets.iter().min_by(|a, b| q(a).total_cmp(&q(b))).filter(|t| q(t) < 3000.0)
    }

    /// Elevation of the present scan bar.
    fn scan_el(&self) -> f64 {
        if let Some((_, el)) = self.ctl.steer {
            return el.to_radians();
        }
        let c = (self.ctl.bars as f64 - 1.0) / 2.0;
        (self.ctl.tilt.to_radians() + (self.bar as f64 - c) * 0.7 * self.beams[0].bw_el).min(88f64.to_radians())
    }

    /// Closing speed of the ground in this direction.
    fn still(&self, az: f64) -> f64 {
        clutter::main_lobe_speed(&self.world, az, 0.0)
    }

    fn stt_new(&self, range: f64, closure: f64, az: f64, el: f64) -> Stt {
        Stt {
            range,
            closure,
            az,
            el,
            az_rate: 0.0,
            el_rate: 0.0,
            snr_db: 0.0,
            coast: 0.0,
            since: self.world.time,
            notched: false,
            memory: false,
            level: 0.0,
            usual: (0.0, 0.0),
            again: (0.0, 0.0, 0),
            hold: false,
            narrow: false,
            good: 0,
            fresh: 0,
            wave: None,
            turns: 0,
            fm: ([0.0; 9], 0),
            find: None,
            lag: (0.0, 0, f64::NAN),
            slip: 0.0,
            pick: None,
            votes: 0,
            slow: closure,
            doppler: false,
            off: 0,
            fit: Fit::default(),
            keep: 0.0,
            blur: 0.0,
            late: false,
        }
    }

    fn stt_from_track(&self, t: &Track) -> Stt {
        let dt = self.world.time - t.last;
        let pos = std::array::from_fn(|i| t.pos[i] + t.vel[i] * dt);
        let l = self.world.look_at(pos, t.vel);
        self.stt_new(l.range, l.closure, l.az, l.el)
    }

    /// Time of one scan of all bars. The present scan counts if it already takes longer than the last one.
    fn frame_time(&self) -> f64 {
        self.frame_s.max(self.world.time - self.frame_start)
    }

    fn start_stt(&mut self, s: Stt) {
        if self.ctl.past_gimbal(s.az, s.el) {
            return self.say("GIMBAL LIMIT");
        }
        self.stt = Some(s);
        self.errors.clear();
        self.dwell = None;
        if !matches!(self.ctl.mode, Mode::Pulse | Mode::Lprf) {
            // The video of an earlier lock.
            self.video.fill(0.0);
        }
        self.say("ACQUIRE");
    }

    /// Half width of the clutter notch, Hz.
    pub fn notch(&self, az: f64, w: &Wave) -> f64 {
        let spread = 2.0 * self.world.own_speed / self.hw.lambda * (az.sin().abs() * self.hw.bw_az * 0.85 + 0.002);
        let still = 2.0 * 0.6 / self.hw.lambda;
        spread + still + if self.mode() == Mode::Pulse { 0.0 } else { 4.0 * w.prf() / w.pulses as f64 }
    }

    /// True where the ground in the main beam can be stronger than the noise in one filter: only there
    /// the notch is necessary. The altitude, the beam and the power give this level. An LPRF gate has
    /// the ground of one range, and of the ranges beyond the pulse interval.
    fn ground_gate(&self, w: &Wave, (az, el): (f64, f64), g: f64) -> bool {
        if self.mode() != Mode::Lprf || self.ctl.platform == Platform::Ground {
            return true;
        }
        let h = self.world.own[2];
        let spread = 2.0 * self.world.own_speed / self.hw.lambda * az.sin().abs() * self.hw.bw_az;
        let filters = (spread * w.duration()).max(1.0);
        let snr = self.hw.snr1(w.tx as f64 * w.tg) * w.pulses as f64 / filters;
        (0..8).map(|m| (g.rem_euclid(w.gates as f64) + f64::from(m) * w.gates as f64 + 0.5) * w.gate_m()).any(|r| {
            let slope = h / r - r / (2.0 * RE);
            // Some gates of margin around the nearest ground, which is very strong.
            if r < h - 8.0 * w.gate_m() || slope <= 0.0 {
                return false;
            }
            if r < h + 12.0 * w.gate_m() {
                return true;
            }
            let down = (h / r + r / (2.0 * RE)).min(1.0).asin();
            let beam = 10f64.powf(2.0 * self.hw.pattern_db(0.0, down + el) / 10.0);
            // The strongest terrain: ten times the mean.
            snr * beam * slope * w.gate_m() * self.hw.bw_az / r.powi(3) > 0.5
        }) && self.ground.get(g.rem_euclid(w.gates as f64) as usize).is_none_or(|l| *l > GROUND)
    }

    /// A lock from the air with a beam that looks up: the main beam has no ground in it, and the notch
    /// hides an aircraft that flies across the line of sight. The radar measures the ground: the level
    /// in the filters of the notch, in the gates near the gate of the lock. None: not in this mode.
    fn weak_ground(&self, w: &Wave, power: &[f32], g: f64, notch: f64) -> Option<f32> {
        if matches!(self.mode(), Mode::Pulse | Mode::Lprf) || self.ctl.platform == Platform::Ground || notch <= 0.0 {
            return None;
        }
        let (ng, n) = (w.gates, w.pulses);
        let bin = w.prf() / n as f64;
        let mut tops: Vec<f32> = (w.tx..ng)
            .filter(|gi| (3.0..=12.0).contains(&circ(*gi as f64 - g, ng as f64).abs()) || ng < 40 && circ(*gi as f64 - g, ng as f64).abs() >= 1.0)
            .map(|gi| (0..n).filter(|k| circ(*k as f64 * bin, w.prf()).abs() < notch).map(|k| power[gi * n + k]).fold(0.0, f32::max))
            .collect();
        if tops.len() < 3 {
            return None;
        }
        tops.sort_by(f32::total_cmp);
        // Most of the gates are below this level. The largest of some tens of noise filters is near 8.
        Some(tops[tops.len() * 3 / 4].max(8.0))
    }

    /// Measure the ground in each LPRF gate: the mean level of the filters in the notch, in the gates
    /// before and after it. The gate itself does not count, because its echo can be an aircraft.
    fn measure_ground(&mut self, w: &Wave, power: &[f32], notch: f64) {
        if self.mode() != Mode::Lprf || self.ctl.platform == Platform::Ground {
            self.ground.clear();
            return;
        }
        let (ng, n) = (w.gates, w.pulses);
        let k = ((notch * n as f64 / w.prf()) as usize).clamp(1, n / 2 - 1);
        let level: Vec<f32> = power.chunks_exact(n).map(|r| (r[..=k].iter().sum::<f32>() + r[n - k..].iter().sum::<f32>()) / (2 * k + 1) as f32).collect();
        let middle = |a: usize, b: usize| {
            let b = b.min(ng);
            let mut v = level[a.max(w.tx).min(b)..b].to_vec();
            v.sort_by(f32::total_cmp);
            v.get(v.len() / 2).copied().unwrap_or(0.0)
        };
        let now = (0..ng).map(|g| middle(g.saturating_sub(15), g.saturating_sub(3)).max(middle(g + 4, g + 16)));
        // In a lock the beam is steady, so a mean over some CPIs is more exact.
        let part = if self.stt.is_some() && !self.ground.is_empty() { 0.3 } else { 1.0 };
        let old = std::mem::take(&mut self.ground);
        self.ground = now.enumerate().map(|(g, v)| old.get(g).map_or(v, |o| o + part * (v - o))).collect();
    }

    /// Make the samples of one CPI and move the world on by its duration.
    fn receive(&mut self, wave: Wave, az: f64, el: f64) -> Cpi {
        let vm = clutter::main_lobe_speed(&self.world, az, el);
        let (ng, n) = (wave.gates, wave.pulses);
        let dur = wave.duration();
        let mut ch: [Vec<C32>; 4] = std::array::from_fn(|_| (0..ng * n).map(|_| self.rng.cn()).collect());
        // The difference channels have the same receiver noise as the sum, here in units of angle.
        for (c, bw) in ch[1..].iter_mut().zip([self.hw.bw_az, self.hw.bw_el]) {
            let k = (BEND * bw) as f32;
            c.iter_mut().for_each(|v| *v *= k);
        }
        if self.ctl.clutter {
            clutter::add(&self.patches, &wave, &mut ch, &mut self.plans, &mut self.rng);
        }
        let before: Vec<(u32, Look, C32)> =
            self.world.targets.iter().map(|t| (t.id, self.world.look(t), t.fade)).collect();
        self.world.step(dur, &mut self.rng);
        let fm = 2.0 * vm / self.hw.lambda;
        let len = wave.tx as f64 * wave.tg;
        let snr1 = self.hw.snr1(len);
        for (id, l, fade0) in before {
            let Some(t) = self.world.targets.iter().find(|t| t.id == id) else { continue };
            if !l.visible {
                continue;
            }
            let (daz, del) = off_beam((az, el), l.az, l.el);
            let g2 = 10f64.powf(2.0 * self.hw.pattern_db(daz, del) / 10.0);
            let gate = wave.fold(l.range);
            let clear = wave.clear(gate);
            // The side of an aircraft reflects more than the nose.
            let rcs = t.rcs * (1.0 + 4.0 * l.aspect.sin().powi(8));
            let g2 = g2 * self.hw.air(self.world.own[2], t.pos[2], l.range);
            let amp = (snr1 * g2 * rcs / l.range.powi(4)).sqrt() * clear;
            if amp < 1e-3 {
                continue;
            }
            // Mean closing speed in this CPI: the phase then runs on with no step.
            let vc = (l.range - self.world.look(t).range) / dur;
            let ramp = wave.ramp * 2.0 * l.range / C;
            let step = TAU * (2.0 * vc / self.hw.lambda - fm + ramp) * wave.pri();
            let start = (-2.0 * TAU * l.range / self.hw.lambda - self.nco).rem_euclid(TAU);
            let rot = C32::from_polar(1.0, step.rem_euclid(TAU) as f32);
            let mut ph = C32::from_polar(1.0, start as f32);
            // Engine blades (JEM): lines on the two sides of the body line, nose and tail. Propellers and
            // rotors: their lines are near the body line. They are the lines that the ID burst measures.
            let t0 = self.world.time - dur;
            let mut jem: Vec<(C32, C32)> = crate::ident::echo_lines(t.kind, t.id, l.aspect)
                .into_iter()
                .map(|(f, a, p)| (C32::from_polar(a, ((TAU * f * t0).rem_euclid(TAU) + f64::from(p)) as f32), C32::from_polar(1.0, (TAU * f * wave.pri()).rem_euclid(TAU) as f32)))
                .collect();
            let mix = |f: C32| C32::new(0.55, 0.0) + f * 0.83;
            let (a0, a1) = (mix(fade0) * amp as f32, mix(t.fade) * amp as f32);
            // The compressed pulse is a triangle over two gates.
            let (g0, frac) = (gate as usize % ng, gate.fract() as f32);
            let cells = [(g0, 1.0 - frac), ((g0 + 1) % ng, frac)];
            let off = [1.0, self.hw.ratio(daz, self.hw.bw_az) as f32, self.hw.ratio(del, self.hw.bw_el) as f32, self.hw.guard(daz, del) as f32];
            for i in 0..n {
                let a = a0 + (a1 - a0) * (i as f32 / n as f32);
                let s = a * ph * (C32::new(1.0, 0.0) + jem.iter().map(|x| x.0).sum::<C32>());
                for (g, w) in cells {
                    for (c, o) in ch.iter_mut().zip(off) {
                        c[g * n + i] += s * (w * o);
                    }
                }
                ph *= rot;
                jem.iter_mut().for_each(|x| x.0 *= x.1);
                if i % 256 == 255 {
                    ph /= ph.norm();
                }
            }
        }
        // The receiver is off while the transmitter is on.
        for c in &mut ch {
            for v in &mut c[..wave.tx * n] {
                *v *= 0.03;
            }
        }
        self.nco = (self.nco + TAU * fm * dur).rem_euclid(TAU);
        self.last_wave = wave;
        Cpi { wave, ch, vm }
    }

    /// Doppler filter bank: power and spectra for the three channels.
    fn spectra(&mut self, cpi: &Cpi) -> [Vec<C32>; 4] {
        let n = cpi.wave.pulses;
        let win = self.plans.window(n);
        std::array::from_fn(|i| {
            let mut x = cpi.ch[i].clone();
            for row in x.chunks_exact_mut(n) {
                for (v, w) in row.iter_mut().zip(win.iter()) {
                    *v *= *w;
                }
            }
            self.plans.fwd(&mut x, n);
            x
        })
    }

    /// Range and Doppler of the ground return from straight down.
    /// Range, Doppler and half width (Hz) of the ground echo from straight down.
    fn altitude(&self, vm: f64) -> Option<(f64, f64, f64)> {
        let width = 600.0 + 1200.0 * (0.03 / self.hw.lambda).max(1.0);
        (self.ctl.platform == Platform::Airborne).then_some((self.world.own[2], -2.0 * vm / self.hw.lambda, width))
    }

    fn altitude_line(&self, w: &Wave, vm: f64, g: f64, f: f64) -> bool {
        if self.ctl.platform == Platform::Ground {
            return false;
        }
        let near = circ(f + 2.0 * vm / self.hw.lambda, w.prf()).abs() < 3.0 * w.prf() / w.pulses as f64 + 1200.0 * (0.03 / self.hw.lambda).max(1.0);
        near && (w.gates < 10 || circ(g - w.fold(self.world.own[2]) - 3.0, w.gates as f64).abs() < 6.0)
    }

    /// CFAR detection on the Doppler map (or on the mean power, for the pulse mode).
    fn detect(&self, cpi: &Cpi, sp: &[Vec<C32>; 4], power: &[f32], notch: f64, (az, el): (f64, f64)) -> Vec<Det> {
        let w = &cpi.wave;
        let (ng, n) = (w.gates, w.pulses);
        let mut out = vec![];
        if self.mode() == Mode::Pulse {
            let max = ((self.ctl.scale * NM / w.gate_m()) as usize).min(ng - 12);
            let (now, still) = (self.world.time, self.still(az));
            // Fewer pulses give a noise with higher peaks.
            let least = 1.0 + 4.2 / (n as f32).sqrt();
            let no_hills = self.ctl.platform == Platform::Airborne || self.scan_el() > self.hw.bw_el + 0.05;
            // An aircraft radar gets a strong echo from the ground straight down.
            let down = (self.ctl.platform == Platform::Airborne).then_some(self.world.own[2]);
            for g in w.tx + 1..max {
                let p = power[g];
                if p < least || p < power[g - 1] || p <= power[g + 1] {
                    continue;
                }
                let lag = (3..11).map(|k| power[g.saturating_sub(k).max(w.tx)]).sum::<f32>() / 8.0;
                let lead = (3..11).map(|k| power[g + k]).sum::<f32>() / 8.0;
                let r = (g as f64 + 0.5) * w.gate_m();
                if r < NM || down.is_some_and(|h| r > h - 300.0 && r < h + 1000.0) {
                    continue;
                }
                // The ground gives echoes at all times, so an aircraft must be stronger than the
                // last scan at this place. The mean noise is 1, and its peaks in the map are
                // about 1.5. Without a last scan, it must be much stronger than the gates around it.
                // The hills are strong for a ground radar: there, only noise can be around it.
                let new = match self.map.before(self.bar, az, r, still, now, self.frame_s, 3.0 * self.frame_s) {
                    Some(m) => p - 1.0 > 10.0 * (m - 1.35).max(0.15),
                    None => (down.is_some() || lag.max(lead) < 1.3) && p > 12.0 * (lag.max(lead) - 0.85),
                };
                // An aircraft with little motion between two scans looks like ground in the map. When
                // the beam has no hills in it, an echo far above the gates around it is an aircraft.
                let alone = no_hills && p > 15.0 * lag.max(lead).max(0.6);
                if (new || alone) && p > 1.8 * lag.max(lead) {
                    let (mut a, mut e, mut s) = (C32::default(), C32::default(), 0.0);
                    for i in g * n..(g + 1) * n {
                        let c = cpi.ch[0][i].conj();
                        a += cpi.ch[1][i] * c;
                        e += cpi.ch[2][i] * c;
                        s += c.norm_sqr();
                    }
                    let (l, r) = (power[g - 1] - 1.0, power[g + 1] - 1.0);
                    let c = f64::from((r - l) / (p + l.max(0.0) + r.max(0.0)));
                    out.push(Det { g: g as f64 + c, f: 0.0, p, daz: Hardware::angle(f64::from(a.re / s), self.hw.bw_az), del: Hardware::angle(f64::from(e.re / s), self.hw.bw_el), side: self.gate_side(cpi, g) });
                }
            }
            out.retain(|d| !d.side);
            return out;
        }
        let bin = w.prf() / n as f64;
        // FM ranging moves the clutter up in frequency by its delay. A closing target is
        // above the clutter and farther away, so it moves up more and stays clear.
        let reach = if self.ctl.platform == Platform::Ground { 45e3 } else { 90e3 };
        let shift = w.ramp * 2.0 * reach / C;
        let (low, high) = (-notch + shift.min(0.0), notch + shift.max(0.0));
        // Very strong ground near the radar leaks into all filters of its gate. The leak is 80 to
        // 115 dB below the ground, so an echo must be stronger. HPRF folds all ranges together.
        let leak: Vec<f32> = power.chunks_exact(n).map(|r| if ng < 40 { 0.0 } else { LEAK * r.iter().copied().fold(0.0, f32::max) }).collect();
        let ground: Vec<bool> = (0..ng).map(|g| self.ground_gate(w, (az, el), g as f64)).collect();
        for k in 0..n {
            let f = circ(k as f64 * bin, w.prf());
            let blind = f > low && f < high;
            let at = |g: usize, k: usize| power[(g % ng) * n + k % n];
            for g in w.tx..ng {
                let p = power[g * n + k];
                if blind && ground[g] {
                    continue;
                }
                if p < leak[g].max(12.0) || p < at(g, k + 1) || p <= at(g, k + n - 1) {
                    continue;
                }
                if (g > w.tx && p < at(g - 1, k)) || (g + 1 < ng && p <= at(g + 1, k)) {
                    continue;
                }
                let (mut a, mut b) = (0.0, 0.0);
                let factor = if ng < 40 {
                    for d in 7..23 {
                        a += at(g, k + d);
                        b += at(g, k + n - d);
                    }
                    a /= 16.0;
                    b /= 16.0;
                    18.0
                } else {
                    let clear = ng - w.tx;
                    for d in 3..11 {
                        a += at(w.tx + (g - w.tx + d) % clear, k);
                        b += at(w.tx + (g - w.tx + clear - d) % clear, k);
                    }
                    a /= 8.0;
                    b /= 8.0;
                    if self.mode() == Mode::Mprf { 11.5 } else { 26.0 }
                };
                if p < factor * a.max(b).max(0.8) || self.altitude_line(w, cpi.vm, g as f64, f) {
                    continue;
                }
                out.push(self.measure(w, sp, power, g, k));
            }
        }
        // Sidelobe blanking, and no echoes from the edge of the main lobe.
        out.retain(|d| self.in_main_lobe(d, 0.8));
        out.sort_by(|a, b| b.p.total_cmp(&a.p));
        out.truncate(24);
        out
    }

    /// Sidelobe blanking: an echo in the main lobe is much stronger in the sum channel than in the guard
    /// channel. The monopulse angle cannot show this, because it is small in the middle of each sidelobe.
    fn in_main_lobe(&self, d: &Det, limit: f64) -> bool {
        !d.side && (d.daz / self.hw.bw_az).hypot(d.del / self.hw.bw_el) < limit
    }

    /// The blanking test for all pulses of a gate, for Pulse mode.
    fn gate_side(&self, cpi: &Cpi, g: usize) -> bool {
        let n = cpi.wave.pulses;
        let level = |c: &[C32]| c[g * n..(g + 1) * n].iter().map(|v| v.norm_sqr()).sum::<f32>();
        self.ctl.guard && level(&cpi.ch[3]) > level(&cpi.ch[0])
    }

    /// Interpolated gate and frequency, and the monopulse angles, of a map cell.
    fn measure(&self, w: &Wave, sp: &[Vec<C32>; 4], power: &[f32], g: usize, k: usize) -> Det {
        let (ng, n) = (w.gates, w.pulses);
        let a = |g: usize, k: usize| f64::from(power[(g % ng) * n + k % n]).sqrt();
        let p = a(g, k);
        // The echo has the amplitudes (1-x, x) in two gates.
        let l = if g > w.tx { a(g - 1, k) } else { 0.0 };
        let r = if g + 1 < ng { a(g + 1, k) } else { 0.0 };
        let dg = if r > l { r / (p + r) } else { -l / (p + l) };
        // Parabola on the logarithm of the amplitude: exact for a Gaussian line.
        let (x, y, z) = (a(g, k + n - 1).max(1e-6).ln(), p.max(1e-6).ln(), a(g, k + 1).max(1e-6).ln());
        let dk = (0.5 * (x - z) / (x - 2.0 * y + z).min(-1e-6)).clamp(-0.5, 0.5);
        let i = g * n + k;
        let s = sp[0][i];
        let mono = |c: &Vec<C32>| f64::from((c[i] * s.conj()).re / s.norm_sqr());
        Det {
            g: g as f64 + if dg.abs() < 0.12 { 0.0 } else { dg },
            f: circ((k as f64 + dk) * w.prf() / n as f64, w.prf()),
            p: power[i],
            daz: Hardware::angle(mono(&sp[1]), self.hw.bw_az),
            del: Hardware::angle(mono(&sp[2]), self.hw.bw_el),
            side: self.ctl.guard && sp[3][i].norm_sqr() > s.norm_sqr(),
        }
    }

    /// The mode in use.
    pub fn mode(&self) -> Mode {
        self.picked.map_or(self.ctl.mode, |p| p.0)
    }

    /// Auto PRF: the best mode for a target. The limits have a dead zone, so that the mode does
    /// not change to and fro.
    /// True when the speed of the target is that of the ground, and Pulse mode can see its echo above the
    /// ground at the same range. The usual level of the echo in the lock gives its level in Pulse mode.
    fn pulse_is_better(&self, s: &Stt) -> bool {
        let now = self.mode();
        let blocked = self.avoid.0 == Mode::Pulse && self.world.time < self.avoid.1;
        if blocked || !self.ctl.allows(Mode::Pulse) || s.range > 0.95 * self.ctl.scale * NM {
            return false;
        }
        let vm = clutter::main_lobe_speed(&self.world, s.az, s.el);
        let doppler = wave::dwell(Mode::Mprf, self.ctl.scale, 0)[0];
        let spread = 2.0 * self.world.own_speed / self.hw.lambda * s.az.sin().abs() * self.hw.bw_az * 0.85;
        let slow = (spread + 4.0 * doppler.prf() / doppler.pulses as f64) * self.hw.lambda / 2.0 + 0.6;
        // Pulse mode measures the speed from the range, which is less exact: leave it with a margin.
        if (s.closure - vm).abs() > slow + if now == Mode::Pulse { 22.0 } else { 3.0 } {
            return false;
        }
        // LPRF has no notch in a gate without ground.
        if now == Mode::Lprf && s.wave.is_some_and(|w| !self.ground_gate(&w, (s.az, s.el), w.fold(s.range))) {
            return false;
        }
        let w = wave::dwell(Mode::Pulse, self.ctl.scale, 0)[0];
        let one = self.hw.snr1(w.tx as f64 * w.tg);
        let level = 10f64.powf(s.level / 10.0) / s.wave.map_or(1.0, |w| self.energy(&w)) * one;
        let r = s.range;
        let ground = if self.ctl.platform == Platform::Ground {
            // The hills are strong. The beam must be above them.
            if s.el > self.hw.bw_el + 0.05 { 0.0 } else { f64::INFINITY }
        } else {
            let h = self.world.own[2];
            // The strong echo from the ground straight down.
            if r > h - 600.0 && r < h + 1500.0 {
                return false;
            }
            let slope = h / r - r / (2.0 * RE);
            let down = (h / r + r / (2.0 * RE)).min(1.0).asin();
            let beam = 10f64.powf(2.0 * self.hw.pattern_db(0.0, down + s.el) / 10.0);
            if r < h || slope <= 0.0 { 0.0 } else { one * beam * slope * w.gate_m() * self.hw.bw_az / r.powi(3) }
        };
        // An echo in Pulse mode needs a margin above the noise and the ground. In the mode, less is sufficient.
        let k = if now == Mode::Pulse { 0.4 } else { 1.0 };
        level > k * 2.0 && level > k * 6.0 * ground
    }

    /// Energy of a target echo in one CPI, for a comparison between two waves.
    fn energy(&self, w: &Wave) -> f64 {
        self.hw.snr1(w.tx as f64 * w.tg) * w.pulses as f64
    }

    fn best_mode(&self, s: &Stt) -> Mode {
        let now = self.mode();
        let near = World::near(self.ctl.platform, self.beams[0].reach());
        let range = s.range / NM / near;
        // HPRF: far away, with a Doppler that is clear of the ground in the sidelobes.
        let clear = match self.ctl.platform {
            Platform::Airborne => s.closure - self.world.own_speed,
            Platform::Ground => s.closure.abs(),
        };
        // A target that turns away must change to MPRF before its echo comes near the clutter.
        let (r, v) = if now == Mode::Hprf { (18.0, 120.0) } else { (20.0, 150.0) };
        let hprf = range > r && clear > v;
        // LPRF: near, and the beam does not touch the ground.
        let (r, up) = if now == Mode::Lprf { (12.0, 0.6) } else { (10.0, 0.9) };
        let lprf = range < r && s.range < 0.95 * self.ctl.scale * NM && s.el > up * self.beams[1].bw_el;
        if self.pulse_is_better(s) {
            return Mode::Pulse;
        }
        let ok = |m: Mode| self.avoid.0 != m || self.world.time > self.avoid.1;
        let ok = |m: Mode| ok(m) && self.ctl.allows(m);
        if hprf && ok(Mode::Hprf) {
            Mode::Hprf
        } else if lprf && ok(Mode::Lprf) {
            Mode::Lprf
        } else {
            Mode::Mprf
        }
    }

    /// Auto PRF: change the mode of the lock when another one is better.
    fn pick(&mut self) {
        let Some(s) = self.stt.filter(|s| self.ctl.auto_prf && !s.hold && self.ctl.mode != Mode::Pulse) else {
            self.picked = None;
            return;
        };
        let t = self.world.time;
        if s.good < 30 || s.pick.is_some() || self.picked.is_some_and(|p| t - p.1 < 2.0) {
            return;
        }
        let now = self.mode();
        if s.coast > 0.8 && now != Mode::Mprf {
            self.avoid = (now, t + 15.0);
        }
        let best = self.best_mode(&s);
        if best != now {
            self.picked = Some((best, t));
            let mut to = s.changed(now, best);
            if let Some(w) = s.wave.filter(|_| now == Mode::Pulse || best == Mode::Pulse) {
                // The usual level of the echo is different in the other mode.
                let new = if best == Mode::Pulse { wave::track(best, self.ctl.scale, s.range, 0.0, 0.0, None, None) } else { wave::dwell(best, self.ctl.scale, 0)[0] };
                to.level += 10.0 * (self.energy(&new) / self.energy(&w)).log10();
                (to.memory, to.coast, to.late) = (false, to.coast.min(0.3), now == Mode::Pulse);
            }
            self.stt = Some(to);
            self.say(&format!("AUTO PRF: {}", best.name().trim_start_matches("PD ")));
        }
    }

    /// Waterfall rows for the time until now.
    fn add_rows(&mut self) {
        while self.world.time >= self.row_time {
            self.row_time = (self.row_time + 1.0 / ROWS_PER_S).max(self.world.time - 0.5);
            if let Some(r) = &self.row {
                self.rows.push_back(r.clone());
            }
        }
    }

    /// Fly and map the ground for a short time.
    fn map_ground(&mut self) {
        self.hw = self.beams[0].steered(self.off_plate(self.sar.az), 0.0);
        self.clicks.clear();
        let dt = self.sar.step(&self.world, &self.hw, self.ctl.sar);
        self.world.step(dt, &mut self.rng);
        self.echo = self.sar.echo.take();
        self.tone = self.sar.tone;
        if let Some((d, r)) = self.sar.spectrum.take() {
            self.row = Some(WfRow { doppler: Arc::new(resample(&d, ROW)), range: Arc::new(resample(&r, ROW)) });
        }
        self.add_rows();
        if let Some(m) = self.sar.message
            && (self.message.0 != m || self.world.time > self.message.1 + 1.0)
        {
            self.say(m);
        } else if self.sar.message.is_none() {
            self.message.0.clear();
        }
    }

    /// An array does not stop its scan for a lock. When the lock is good, each second CPI goes to the scan.
    pub fn shares(&self) -> bool {
        self.beams[0].array
            && self.ctl.steer.is_none()
            && !self.ctl.mapping()
            && self.mode() != Mode::Pulse
            && self.stt.is_some_and(|s| !s.hold && s.pick.is_none() && s.find.is_none() && s.good > 40 && s.coast < 0.3)
    }

    /// Run one CPI, and turn the plate of the array during its time.
    pub fn step(&mut self) {
        let t0 = self.world.time;
        self.step_beams();
        // The locked aircraft hears the lock.
        let id = self.stt.filter(|s| s.locked() && !s.hold).and_then(|s| self.nearest(&s).map(|t| t.id));
        self.world.warned = id.map(|i| self.world.warned.filter(|w| w.0 == i).unwrap_or((i, self.world.time)));
        self.world.react = self.ctl.react;
        self.turn_plate((self.world.time - t0).clamp(0.0, 0.5));
    }

    /// The azimuth of a beam relative to the plate of the array, radians.
    fn off_plate(&self, az: f64) -> f64 {
        wrap(az - self.plate)
    }

    /// The mount of an array is heavy, so it turns slowly. In a scan it turns only as much as the edges of the
    /// scan need, and it goes to a locked target. It does not follow the beams to the tracks: only the beam jumps.
    fn turn_plate(&mut self, dt: f64) {
        let most = if self.beams[0].array { self.ctl.antenna.turn.to_radians() } else { 0.0 };
        let to = if self.ctl.mapping() {
            self.sar.az
        } else if let Some(s) = &self.stt {
            s.az
        } else if let Some((az, _)) = self.ctl.steer {
            az.to_radians()
        } else {
            let more = (1.0 - crate::world::ARRAY_SCAN / self.ctl.scan).max(0.0);
            self.ctl.middle().to_radians() + more * self.ctl.from_middle(self.az)
        };
        let step = PLATE_RATE * dt;
        self.plate = (self.plate + (wrap(to).clamp(-most, most) - self.plate).clamp(-step, step)).clamp(-most, most);
    }

    fn step_beams(&mut self) {
        self.side = !self.side;
        if !(self.side && self.shares()) {
            return self.step_one();
        }
        let Some(mut s) = self.stt.take() else { return };
        let t0 = self.world.time;
        let keep = (self.last_wave, self.dets, self.hw, self.echo.take(), self.tone.take());
        std::mem::swap(&mut self.ground, &mut self.ground2);
        self.quiet = true;
        self.step_one();
        self.quiet = false;
        std::mem::swap(&mut self.ground, &mut self.ground2);
        let dt = self.world.time - t0;
        (self.last_wave, self.dets, self.hw, self.tone) = (keep.0, keep.1, keep.2, keep.4);
        // The sound of the lock continues during the CPI of the scan.
        self.echo = keep.3.map(|e| {
            let n = ((dt * e.prf).round() as usize).max(1);
            Echo { iq: e.iq.iter().cycle().take(n).copied().collect(), ..e }
        });
        // The lock did not see its target in this time: move its prediction.
        s.range -= s.closure * dt;
        s.fit.range -= if s.doppler { s.closure * dt } else { 0.0 };
        s.fit.time += dt;
        s.glide(dt);
        self.stt = Some(s);
    }

    fn step_one(&mut self) {
        self.world.traffic = self.ctl.traffic;
        if self.ctl.mapping() {
            return self.map_ground();
        }
        if !self.quiet {
            self.pick();
        }
        self.hw = self.beams[usize::from(self.stt.is_some_and(|s| s.narrow))];
        let (wave, az, el, index) = match self.stt {
            Some(s) => {
                let vm = clutter::main_lobe_speed(&self.world, s.az, s.el);
                let fd = 2.0 * (s.closure - vm) / self.hw.lambda;
                let base = wave::dwell(self.mode(), self.ctl.scale, 0)[0];
                let notch = self.notch(s.az, &base) - 4.0 * base.prf() / base.pulses as f64;
                let notch = if self.ground_gate(&base, (s.az, s.el), base.fold(s.range)) { notch } else { 0.0 };
                let w = wave::track(self.mode(), self.ctl.scale, s.range, fd, notch, self.altitude(vm), s.wave);
                if let Some((b, _)) = s.pick {
                    // The box is correct only for the PRF of its map.
                    (b.wave, wrap(s.az), s.el, 0)
                } else if let Some(f) = s.find.filter(|_| self.mode() == Mode::Mprf) {
                    let gates = wave::MPRF_GATES[f.n % 8];
                    (Wave { gates, tg: 1e-6, tx: 7, pulses: 128, ramp: 0.0 }, wrap(s.az), s.el, 0)
                } else if self.mode() == Mode::Hprf && s.turns >= 6 && s.good > 5 {
                    // Every seventh CPI has the FM slope: it shows the ambiguity number.
                    (Wave { ramp: wave::RAMP, ..w }, wrap(s.az), s.el, 1)
                } else {
                    let mut w = w;
                    if let Some(now) = s.wave.filter(|_| self.mode() == Mode::Lprf && self.world.time < s.keep) {
                        w = now;
                    } else if self.mode() == Mode::Lprf && s.coast > 0.25 {
                        // No echo: it can be in the notch of this PRF, so try the two in turn.
                        let low = wave::dwell(Mode::Lprf, self.ctl.scale, 0)[0].gates;
                        w.gates = [low + low / 9, low][(s.coast / 0.25) as usize % 2];
                    }
                    if self.lock_mti() {
                        w.gates += [0, w.gates / 9][self.turn % 2];
                    }
                    (w, wrap(s.az), s.el, 0)
                }
            }
            None => {
                if self.dwell.is_none() {
                    self.visit = self.due();
                    // LPRF keeps its PRF for one scan of all bars, and for 2 s or more. A change at each beam position
                    // would move the line of an aircraft many times each second. Each bar gets the other PRF the next time.
                    let turn = match (self.mode(), self.ctl.steer) {
                        (Mode::Lprf, None) => self.sweeps,
                        (Mode::Lprf, Some(_)) => (self.world.time / 2.0) as usize,
                        _ => self.turn,
                    };
                    let mut waves = wave::dwell(self.mode(), self.ctl.scale, turn);
                    if self.ctl.velocity && self.mode() == Mode::Hprf {
                        waves.truncate(1);
                    }
                    // The FM slope moves far ground through many filters. When the beam sees the
                    // ground, the slope goes down: the ground then moves away from closing targets.
                    if self.mode() == Mode::Hprf && self.ctl.platform == Platform::Airborne && self.scan_el() < 0.5 * self.hw.bw_el {
                        waves.iter_mut().zip([0.0, -0.5, -1.0]).for_each(|(w, k)| w.ramp = k * wave::RAMP);
                    }
                    self.turn += 1;
                    self.dwell = Some(Dwell { waves, next: 0, dets: vec![], beams: vec![], heard: vec![] });
                }
                let d = self.dwell.as_ref().unwrap();
                let (a, e) = self.visit.unwrap_or((self.az, self.scan_el()));
                (d.waves[d.next], a, e, d.next)
            }
        };
        self.hw = self.hw.steered(self.off_plate(az), el);
        // The angle that the radar believes (az, el), and where the beam is (true_az, true_el).
        let (mut az, mut el) = (az, el);
        let (mut true_az, mut true_el) = (az, el);
        let ground = self.ctl.platform == Platform::Ground;
        self.clicks.clear();
        if ground {
            let (a, e) = self.dish;
            self.order(el, wave.duration());
            (az, el) = (wrap(a.count), e.count);
            (true_az, true_el) = (wrap(a.dish), e.dish);
        }
        // A steady beam sees the same ground for some time. A beam that moves does not: old
        // ground would make wide bands on the B-scope and the waterfall.
        let narrow = self.stt.is_some_and(|s| s.narrow);
        let (a, e, n) = self.patch_beam;
        let moved = (wrap(true_az - a) * true_el.cos() / self.hw.bw_az).hypot((true_el - e) / self.hw.bw_el) > 0.1 || n != narrow;
        if index == 0 && self.ctl.clutter && (self.stt.is_none() || moved || self.world.time >= self.patch_time + 0.1) {
            self.patch_time = self.world.time;
            self.patch_beam = (true_az, true_el, narrow);
            let mut p = std::mem::take(&mut self.patches);
            clutter::patches(&self.world, &self.hw, true_az, true_el, &mut self.rng, &mut p);
            self.patches = p;
        }
        let mut cpi = self.receive(wave, true_az, true_el);
        self.sounds(&cpi, true_az, true_el);
        if self.stt.is_none() && let Some(d) = &mut self.dwell {
            d.heard.push((wave, cpi.ch[0].clone(), cpi.vm));
        }
        if self.lock_mti() {
            // The ground has more speeds when the radar moves and looks to the side.
            let curves = (2.0 * self.notch(true_az, &wave) * wave.duration()).ceil() as usize + 1;
            let gate = self.stt.map_or(0, |s| wave.fold(s.range) as usize);
            let removed = cancel(&mut cpi, curves.clamp(3, wave.pulses / 3), gate);
            // A target is blind when its Doppler is near a multiple of the PRF: the filter then removes its echo.
            // Only then change to the other PRF. A change at each CPI would make two tones, and an echo that goes on and off.
            if let Some(s) = self.stt.as_mut().filter(|s| s.coast > 0.08 && removed > 0.8 && self.world.time > s.keep) {
                self.turn += 1;
                s.keep = self.world.time + 0.5;
            }
        }
        // A scan in Pulse mode joins the two PRFs of one beam position.
        let (mut wave, mut index, mut joined) = (wave, index, None);
        if self.stt.is_none() && self.mode() == Mode::Pulse {
            let Some(first) = self.first.take().filter(|_| index == 1) else {
                self.first = Some(cpi);
                let d = self.dwell.as_mut().unwrap();
                d.beams.push((az, el));
                d.next += 1;
                self.add_rows();
                return;
            };
            let power;
            (cpi, power) = join(&first, &cpi);
            (wave, index, joined) = (cpi.wave, 0, Some(power));
            let b = &mut self.dwell.as_mut().unwrap().beams[0];
            (az, el) = (wrap(b.0 + 0.5 * wrap(az - b.0)), 0.5 * (b.1 + el));
            *b = (az, el);
        } else {
            self.first = None;
        }
        let sp = self.spectra(&cpi);
        let (ng, n) = (wave.gates, wave.pulses);
        let power: Vec<f32> = if let Some(p) = joined {
            p
        } else if self.mode() == Mode::Pulse {
            cpi.ch[0].chunks_exact(n).map(|r| r.iter().map(|v| v.norm_sqr()).sum::<f32>() / n as f32).collect()
        } else {
            sp[0].iter().map(|v| v.norm_sqr()).collect()
        };
        // The pictures of a lock in Pulse mode join the echoes of the last CPIs, so that a weak echo does not go on
        // and off. The tracker uses each new echo.
        if self.mode() == Mode::Pulse && self.stt.is_some_and(|s| s.good > 0) {
            let k = (-wave.duration() / 0.12).exp() as f32;
            if self.joined.len() == power.len() {
                self.joined.iter_mut().zip(&power).for_each(|(a, p)| *a = k * *a + (1.0 - k) * p);
            } else {
                self.joined.clone_from(&power);
            }
        } else {
            self.joined.clear();
        }
        let notch = self.notch(az, &wave);
        self.measure_ground(&wave, &power, notch);
        self.remember(&wave, &power, (az, el));
        let joined = std::mem::take(&mut self.joined);
        self.pictures(&wave, if joined.is_empty() { &power } else { &joined }, notch, (az, el), index);
        self.joined = joined;
        match self.stt.take() {
            Some(s) => {
                // The error to the true target, or to the ordered angle for a ground echo.
                let l = self.nearest(&s).filter(|_| !s.hold).map(|t| self.world.look(t)).map_or((s.az, s.el), |l| (l.az, l.el));
                self.errors.push_back([wrap(true_az - l.0) * true_el.cos(), true_el - l.1].map(|v| v.to_degrees() as f32));
                while self.errors.len() > 400 {
                    self.errors.pop_front();
                }
                self.stt = self.follow(s, &cpi, &sp, &power, notch, (az, el));
                self.carry();
                self.recognise(wave.duration());
            }
            None => {
                if self.mode() == Mode::Pulse {
                    let dr = (self.ctl.scale * NM / Map::RANGE as f64).max(wave.gate_m());
                    if self.map.dr != dr {
                        let az = (TAU / self.hw.bw_az * 2.0).ceil() as usize;
                        self.map = Map { cells: vec![Cell::default(); Map::BARS * az * Map::RANGE], az, dr };
                    }
                    // A steady beam has no last scan to compare with.
                    if self.ctl.steer.is_none() {
                        self.map.write(self.bar, az, spread(self.hw.bw_az, el), &power, wave.gate_m(), self.world.time, self.frame_s);
                    }
                }
                let dets = self.detect(&cpi, &sp, &power, notch, (az, el));
                self.dets = dets.len();
                let d = self.dwell.as_mut().unwrap();
                d.dets.push(dets);
                d.beams.push((az, el));
                d.next += 1;
                if d.next == d.waves.len() {
                    let d = self.dwell.take().unwrap();
                    let plots = self.resolve(&d, cpi.vm);
                    self.hear(&d, &plots);
                    self.associate(plots);
                    self.type_track(d.waves.iter().map(Wave::duration).sum());
                    if self.visit.take().is_none() {
                        self.advance();
                    }
                }
            }
        }
        // Waterfall rows at a fixed rate.
        self.add_rows();
        while self.rows.len() > 240 {
            self.rows.pop_front();
        }
        let (now, frame) = (self.world.time, self.frame_s);
        self.plots.retain(|p| now - p.time < p.life(frame));
        debug_assert!(power.len() >= ng);
    }

    /// Look at the locked target with wideband pulses and a burst for its engines.
    fn recognise(&mut self, dt: f64) {
        let now = self.world.time;
        let on = self.stt.filter(|s| s.locked() && !s.hold && s.coast < 0.15);
        let found = on.and_then(|s| self.nearest(&s).map(|t| (t.clone(), self.world.look(t), s)));
        // The pulses must be on the target, not on the ground or on another echo.
        let hit = found.filter(|(_, l, s)| (l.range - s.range).abs() < 400.0 && (l.closure - s.closure).abs() < 60.0);
        if let Some((t, l, _)) = hit {
            let air = self.hw.air(self.world.own[2], t.pos[2], l.range);
            self.ident.step(now, dt, &t, &l, &self.hw, air, self.mode() != Mode::Pulse);
            // The label of the track is the result of the lock, also when the scan gave a different type.
            if let (Some(id), Some(c)) = (self.ident.id.clone(), self.carried)
                && let Some(t) = self.tracks.iter_mut().find(|t| t.id == c)
            {
                relabel(&mut t.kind, &id);
            }
            if self.ctl.hear && let Some(e) = self.ident.sideband(dt, t.kind, t.id) {
                self.echo = Some(e);
                // The warning receiver would cover this weak sound.
                if let Some(t) = &mut self.tone {
                    t.level = 0.0;
                }
            }
        } else if on.is_some() || self.stt.is_none_or(|s| s.hold) {
            // The lock is on something else. A memory track keeps the last result.
            self.ident.stop();
        }
    }

    /// Make the sound of a dwell in a scan from its samples. The strongest plot makes a tone: the output of
    /// its Doppler filter in its range gate. An echo that the radar does not detect makes no tone.
    fn hear(&mut self, d: &Dwell, plots: &[Plot]) {
        let best = plots.iter().max_by(|a, b| a.snr_db.total_cmp(&b.snr_db));
        self.playing.clear();
        if self.aside() {
            return;
        }
        for (i, (w, iq, vm)) in d.heard.iter().enumerate() {
            let n = w.pulses;
            let row = |g: usize| &iq[g * n..(g + 1) * n];
            let mut now = C32::default();
            let mut video = vec![];
            if let Some(p) = best {
                // LPRF has no speed and a velocity search has no range: use the detection of the plot.
                let det = d.dets.get(i).and_then(|v| {
                    let off = |x: &Det| p.range.map_or(0.0, |r| (x.g - w.fold(r)).abs()) + p.closure.map_or(0.0, |c| (x.f * self.hw.lambda / 2.0 + vm - c).abs());
                    v.iter().min_by(|a, b| off(a).total_cmp(&off(b)))
                });
                let g = p.range.map_or(det.map_or(0.0, |x| x.g), |r| w.fold(r));
                let g = (g.round() as usize % w.gates).clamp(w.tx, w.gates - 1);
                if self.mode() == Mode::Pulse {
                    // No Doppler: the strength of each pulse above the mean noise.
                    video = row(g).iter().map(|v| (v.norm() - 0.89).max(0.0)).collect();
                    self.hum.2 = 700.0;
                } else {
                    let f = p.closure.map_or(det.map_or(0.0, |x| x.f), |c| 2.0 * (c - vm) / self.hw.lambda + w.ramp * 2.0 * p.range.unwrap_or(0.0) / C);
                    let win = self.plans.window(n);
                    let step = TAU * f / w.prf();
                    now = row(g).iter().zip(win.iter()).enumerate().map(|(k, (v, a))| v * C32::from_polar(*a, -(self.hum.0 + step * k as f64).rem_euclid(TAU) as f32)).sum();
                    self.hum.0 = (self.hum.0 + step * n as f64).rem_euclid(TAU);
                    self.hum.2 = p.closure.map_or(600.0, |c| 250.0 + 1.3 * c.abs());
                }
            }
            // The noise is from the gate with the least ground.
            let power = |g: usize| row(g).iter().map(|v| v.norm_sqr()).sum::<f32>() / n as f32;
            let calm = (w.tx..w.gates).map(|g| (g, power(g))).min_by(|a, b| a.1.total_cmp(&b.1)).unwrap_or((w.tx, 1.0));
            let k = (2.0 / calm.1.max(2.0)).sqrt() * (w.prf() / 7000.0).max(1.0).sqrt() as f32;
            let from = self.hum.1;
            let out = row(calm.0).iter().enumerate().map(|(j, v)| {
                let tone = from + (now - from) * (j as f32 / n as f32);
                v * k + tone + video.get(j).copied().unwrap_or(0.0)
            });
            self.playing.push_back(Echo { iq: out.collect(), prf: w.prf(), shift: Some(0.0), pitch: self.hum.2, level: true });
            self.hum.1 = now;
        }
    }

    fn sounds(&mut self, cpi: &Cpi, az: f64, el: f64) {
        let w = cpi.wave;
        let n = w.pulses;
        if self.stt.is_none() {
            // The warning receiver of an aircraft knows more than this radar, so it is quiet in a scan.
            self.echo = self.playing.pop_front().or_else(|| Some(Echo { iq: vec![C32::default(); n], prf: w.prf(), shift: Some(0.0), pitch: self.hum.2, level: true }));
            self.tone = Some(Tone { hz: w.prf() / self.mode().tone_div(), level: 0.0 });
            return;
        }
        self.playing.clear();
        let (range, f, pitch) = match &self.stt {
            Some(s) => (s.range, 2.0 * (s.closure - cpi.vm) / self.hw.lambda + w.ramp * 2.0 * s.range / C, 250.0 + 1.3 * s.closure.abs()),
            None => (self.cursor.1, 0.0, 500.0),
        };
        let g = (w.fold(range).round() as usize % w.gates).max(w.tx).min(w.gates - 1);
        // The power of one Doppler filter. Pulse mode has no filters.
        let k = if self.mode() == Mode::Pulse { 1.0 } else { (n as f32).sqrt() };
        self.echo = Some(Echo {
            iq: cpi.ch[0][g * n..(g + 1) * n].iter().map(|v| v * k).collect(),
            prf: w.prf(),
            shift: if self.mode() == Mode::Pulse { None } else { Some(f) },
            pitch,
            level: true,
        });
        // The warning receiver is in the locked target.
        let gain = |t: &Target| {
            let l = self.world.look(t);
            let (daz, del) = off_beam((az, el), l.az, l.el);
            self.hw.pattern_db(daz, del)
        };
        let db = self.stt.and_then(|s| self.nearest(&s)).map_or(-60.0, gain);
        self.tone = Some(Tone { hz: w.prf() / self.mode().tone_div(), level: ((db + 38.0) / 38.0).clamp(0.0, 1.0) as f32 });
    }

    /// MTI in a lock: the radar cancels the steady echoes from pulse to pulse.
    fn lock_mti(&self) -> bool {
        self.ctl.mti && self.ctl.mode == Mode::Pulse && self.stt.is_some() && self.mode() == Mode::Pulse
    }

    /// Store the echoes of a Pulse lock.
    fn remember(&mut self, w: &Wave, power: &[f32], beam: (f64, f64)) {
        let Some(s) = self.stt.filter(|_| self.lock_mti()) else {
            self.past.clear();
            return;
        };
        let now = self.world.time;
        let mut p = power.to_vec();
        if !s.hold {
            // The locked echo is not ground: put the level of the gates around it there.
            let g = s.range / w.gate_m();
            let near = |a: f64, b: f64| p.iter().enumerate().filter(|(i, _)| (a..=b).contains(&(*i as f64 - g))).map(|x| *x.1).fold(1.0, f32::max);
            let around = near(-6.0, -3.0).max(near(3.0, 6.0));
            p.iter_mut().enumerate().filter(|(i, _)| (*i as f64 - g).abs() < 3.0).for_each(|(_, x)| *x = x.min(around));
        }
        let join = self.past.back().is_some_and(|q| self.beam_distance(q.beam, beam) < 0.05);
        match self.past.back_mut() {
            Some(q) if join && now - q.time < 0.25 => {
                q.power.iter_mut().zip(&p).for_each(|(a, b)| *a += b);
                q.count += 1.0;
            }
            _ => self.past.push_back(Past { time: now, beam, count: 1.0, power: p }),
        }
        while self.past.front().is_some_and(|q| now - q.time > 4.0) {
            self.past.pop_front();
        }
    }

    /// The level of the ground in the locked beam. None: the beam was not here before.
    fn steady_ground(&self, az: f64, el: f64, w: &Wave) -> Option<Vec<f32>> {
        let now = self.world.time;
        let v = self.still(az);
        let here: Vec<&Past> = self.past.iter().filter(|q| now - q.time > 0.05 && self.beam_distance(q.beam, (az, el)) < 0.15).collect();
        // A moving target is at another place after one second.
        let old = here.iter().filter(|q| now - q.time > 1.0).count();
        let take = if old > 0 { old } else { here.len() };
        let mut top: Option<Vec<f32>> = None;
        for q in &here[..take] {
            let shift = (v * (now - q.time) / w.gate_m()).round() as i64;
            let top = top.get_or_insert_with(|| vec![0.0; w.gates]);
            for (g, x) in top.iter_mut().enumerate() {
                for k in -1..=1 {
                    if let Some(p) = usize::try_from(g as i64 + shift + k).ok().and_then(|i| q.power.get(i)) {
                        *x = x.max(p / q.count);
                    }
                }
            }
        }
        top
    }

    /// Distance between two directions, in beam widths.
    fn beam_distance(&self, a: (f64, f64), b: (f64, f64)) -> f64 {
        let (x, y) = off_beam(a, b.0, b.1);
        (x / self.hw.bw_az).hypot(y / self.hw.bw_el)
    }

    fn pictures(&mut self, w: &Wave, power: &[f32], notch: f64, (az, el): (f64, f64), index: usize) {
        // The pictures show the scan and the lock. A beam to a track would make stripes in the waterfall.
        // With a selected track, they show the beams to that track.
        let scan = self.visit.is_none() || self.stt.is_some();
        if self.quiet || !scan && self.aside() || !scan && self.focus().is_none() {
            return;
        }
        let (ng, n) = (w.gates, w.pulses);
        let pulse = self.mode() == Mode::Pulse;
        let bin = w.prf() / n as f64;
        // Range profile: outside the notch.
        let profile: Vec<f32> = if pulse {
            power.iter().map(|&p| db(p)).collect()
        } else {
            let open: Vec<usize> = (0..n).filter(|&k| circ(k as f64 * bin, w.prf()).abs() > notch).collect();
            power.chunks_exact(n).map(|r| db(open.iter().map(|&k| r[k]).fold(0.0, f32::max))).collect()
        };
        let low = matches!(self.mode(), Mode::Pulse | Mode::Lprf);
        let locked = self.stt.map(|s| s.range);
        if locked.is_some() && !pulse {
            // The beam does not come back to the other directions, so their old video goes dark.
            let k = (-w.duration() / 1.5).exp() as f32;
            self.video.iter_mut().for_each(|v| *v *= k);
        }
        if low && scan || locked.is_some() && index == 0 {
            // The video of one beam position, for the B-scope.
            let cells = ((self.ctl.scale * NM / w.gate_m()) as usize).min(ng);
            let mut v = if pulse && self.ctl.mti {
                // Subtract the logarithmic video of the last scan. The ground of a fixed radar
                // stays the same for all time, also when the dish stopped for a lock.
                // In a lock, the beam has another elevation and gain than the scan.
                let locked = self.stt.map(|_| self.steady_ground(az, el, w));
                let age = if self.ctl.platform == Platform::Ground { f64::INFINITY } else { 3.0 * self.frame_s };
                let (still, now) = (self.still(az), self.world.time);
                let new = |(g, &p): (usize, &f32)| {
                    let r = (g as f64 + 0.5) * w.gate_m();
                    match &locked {
                        Some(Some(m)) => p - db(m[g]).max(0.0),
                        // No ground is known for this direction yet.
                        Some(None) => 0.0,
                        None => p - self.map.before(self.bar, az, r, still, now, self.frame_s, age).map_or(0.0, |m| db(m).max(0.0)),
                    }
                };
                resample(&profile[..cells].iter().enumerate().map(new).collect::<Vec<_>>(), VIDEO_R)
            } else if let (false, Some(range)) = (low, locked) {
                // The range is folded. The lock shows which interval is the correct one.
                let cell = self.ctl.scale * NM / VIDEO_R as f64;
                (0..VIDEO_R)
                    .map(|i| {
                        let (a, b) = (i as f64 * cell, (i + 1) as f64 * cell);
                        if ((a + b) / 2.0 - range).abs() > w.ru() / 2.0 {
                            return 0.0;
                        }
                        let (a, b) = ((a / w.gate_m()).round() as usize, (b / w.gate_m()).round() as usize);
                        (a..=b.max(a + 1) - 1).map(|g| profile[g % ng]).fold(0.0, f32::max)
                    })
                    .collect()
            } else {
                resample(&profile[..cells], VIDEO_R)
            };
            // The largest of 64 noise values is higher than their mean.
            if !pulse {
                v.iter_mut().for_each(|x| *x = (*x - 6.0).max(0.0));
            }
            let span = self.ctl.scan.to_radians();
            let col = |a: f64| ((a + span) / (2.0 * span) * VIDEO_AZ as f64).floor() as i64;
            let half = 0.4 * spread(self.hw.bw_az, self.dish.1.count * f64::from(u8::from(self.ctl.platform == Platform::Ground)));
            // Columns count from the left side of the scan.
            let az = if self.ctl.scan >= 180.0 { az } else { self.ctl.from_middle(az) };
            for c in col(az - half)..=col(az + half) {
                let c = if self.ctl.scan >= 180.0 { c.rem_euclid(VIDEO_AZ as i64) } else { c };
                if (0..VIDEO_AZ as i64).contains(&c) {
                    let o = c as usize * VIDEO_R;
                    let column = &mut self.video[o..o + VIDEO_R];
                    // Some beam positions of one pass share a column: the strongest stays.
                    let now = self.world.time;
                    if self.stt.is_none() && now - self.painted[c as usize] < 4.0 * w.duration() {
                        column.iter_mut().zip(&v).for_each(|(a, b)| *a = a.max(*b));
                    } else {
                        column.copy_from_slice(&v);
                    }
                    self.painted[c as usize] = now;
                }
            }
        }
        if index != 0 {
            return;
        }
        let cells = if low { ((self.ctl.scale * NM / w.gate_m()) as usize).min(ng) } else { ng };
        let range = Arc::new(resample(&profile[..cells], ROW));
        self.profile = range.clone();
        let doppler = if pulse {
            range.clone()
        } else {
            let gates = match &self.stt {
                Some(s) => {
                    vec![(w.fold(s.range).round() as usize).clamp(w.tx, ng - 1)]
                }
                None => (w.tx..ng).collect(),
            };
            let line: Vec<f32> =
                (0..n).map(|k| db(gates.iter().map(|&g| power[g * n + (k + n / 2) % n]).fold(0.0, f32::max))).collect();
            // One fixed frequency axis for all PRFs of the mode.
            let span = span(self.mode(), self.ctl.scale, self.hw.lambda);
            // A wider PRF is cut at the two sides, a narrower one leaves empty sides.
            let cut = ((1.0 - span / w.prf()).max(0.0) * n as f64 / 2.0) as usize;
            let wide = ((w.prf() / span * ROW as f64) as usize).clamp(8, ROW);
            let part = resample(&line[cut..n - cut], wide);
            let mut row = vec![-10.0; ROW];
            let o = (ROW - wide) / 2;
            row[o..o + wide].copy_from_slice(&part);
            Arc::new(row)
        };
        // The scan continues behind a selected track of an array, but the displays keep the last beam to it.
        if self.aside() {
            return;
        }
        self.row = Some(WfRow { doppler, range });
        if !pulse {
            let map = (0..ng * n).map(|i| db(power[i / n * n + (i % n + n / 2) % n])).collect();
            self.rd = Some(Arc::new(RdMap { gates: ng, bins: n, db: map, wave: *w }));
        } else {
            self.rd = None;
        }
    }

    /// Resolve the range and velocity ambiguities of a dwell.
    fn resolve(&self, d: &Dwell, vm: f64) -> Vec<Plot> {
        let hw = &self.hw;
        let now = self.world.time;
        let max = self.ctl.scale * NM;
        // Two aircraft with the same speed are at different angles.
        let together = |i: usize, a: &Det, j: usize, b: &Det| {
            let (p, q) = (on_beam(d.beams[i], a.daz, a.del), on_beam(d.beams[j], b.daz, b.del));
            (wrap(p.0 - q.0) * p.1.cos()).abs() < 0.25 * hw.bw_az
        };
        // The angle is the mean of all CPIs that have the echo; a strong echo has more weight.
        let plot = |range: Option<f64>, closure: Option<f64>, from: &[(usize, Det)]| {
            let at = |&(i, x): &(usize, Det)| on_beam(d.beams[i], x.daz, x.del);
            let first = at(&from[0]).0;
            let (mut sum, mut a, mut e, mut top) = (0.0, 0.0, 0.0, 0f32);
            for f in from {
                let (w, (az, el)) = (f64::from(f.1.p), at(f));
                sum += w;
                a += w * wrap(az - first);
                e += w * el;
                top = top.max(f.1.p);
            }
            Plot { time: now, range, closure, az: wrap(first + a / sum), el: e / sum, snr_db: db(top), bw: hw.bw_az, beam: false }
        };
        match self.mode() {
            Mode::Pulse | Mode::Lprf => {
                let w = &d.waves[0];
                d.dets[0].iter().filter(|x| x.g * w.gate_m() < max).map(|x| plot(Some(x.g * w.gate_m()), None, &[(0, *x)])).collect()
            }
            Mode::Hprf if d.waves.len() == 1 => {
                d.dets[0].iter().map(|x| plot(None, Some(x.f * hw.lambda / 2.0 + vm), &[(0, *x)])).collect()
            }
            Mode::Hprf => {
                let mut out: Vec<Plot> = vec![];
                let bin = d.waves[0].prf() / d.waves[0].pulses as f64;
                let (k, twice) = (d.waves[1].ramp, d.waves[2].ramp / d.waves[1].ramp);
                for a in &d.dets[0] {
                    // One slope moves the line by s, the double slope by 2s: s gives the range.
                    let mut best: Option<(f64, f64, Det, Det)> = None;
                    for b in &d.dets[1] {
                        let s = b.f - a.f;
                        if s / k < 0.0 || s / k * C / 2.0 > max || (a.g - b.g).abs() > 1.6 || !together(0, a, 1, b) {
                            continue;
                        }
                        for c in &d.dets[2] {
                            let e = (c.f - a.f - twice * s).abs();
                            if e < 1.5 * bin && (a.g - c.g).abs() <= 1.6 && together(0, a, 2, c) && best.is_none_or(|x| e < x.0) {
                                best = Some((e, (s + twice * (c.f - a.f)) / (1.0 + twice * twice), *b, *c));
                            }
                        }
                    }
                    if let Some((_, s, b, c)) = best {
                        out.push(plot(Some(s / k * C / 2.0), Some(a.f * hw.lambda / 2.0 + vm), &[(0, *a), (1, b), (2, c)]));
                    }
                }
                out
            }
            Mode::Mprf => {
                let mut dets = d.dets.clone();
                let mut out = vec![];
                // An aircraft past the edge of the scope also gives echoes. The search must include its true range,
                // or it gets a wrong range on the scope.
                let mut turns = 0;
                while let Some((count, range, closure, used)) = self.best_fold(&dets, &d.waves, vm, max.max(MPRF_FAR)) {
                    turns += 1;
                    if count < MPRF_NEED || turns > 60 {
                        break;
                    }
                    let from: Vec<(usize, Det)> = used.iter().map(|&(i, j)| (i, dets[i].remove(j))).collect();
                    if range < max {
                        out.push(plot(Some(range), Some(closure), &from));
                    }
                }
                out
            }
        }
    }

    /// The range and velocity at which the most PRFs agree.
    #[allow(clippy::type_complexity)]
    fn best_fold(&self, dets: &[Vec<Det>], waves: &[Wave], vm: f64, max: f64) -> Option<(usize, f64, f64, Vec<(usize, usize)>)> {
        let lam = self.hw.lambda;
        let mut best: Option<(usize, f64, f64, f64, Vec<(usize, usize)>)> = None;
        for (i, w) in waves.iter().enumerate() {
            for x in &dets[i] {
                let mut r = x.g * w.gate_m();
                while r < max {
                    // Closing speeds from -900 to 1500 m/s.
                    let lo = ((2.0 * (-900.0 - vm) / lam - x.f) / w.prf()).ceil() as i64;
                    let hi = ((2.0 * (1500.0 - vm) / lam - x.f) / w.prf()).floor() as i64;
                    // Detections in the other PRFs that agree in range.
                    let mut near: Vec<(usize, usize, f64)> = vec![];
                    for (j, v) in waves.iter().enumerate() {
                        let g = v.fold(r);
                        for (m, y) in dets[j].iter().enumerate() {
                            let e = circ(y.g - g, v.gates as f64);
                            if e.abs() < 1.1 {
                                near.push((j, m, e));
                            }
                        }
                    }
                    if near.len() >= MPRF_NEED {
                        for q in lo..=hi {
                            let f = x.f + q as f64 * w.prf();
                            let (mut cost, mut sum, mut used) = (0.0, 0.0, Vec::<(usize, usize)>::new());
                            for &(j, m, e) in &near {
                                let v = &waves[j];
                                let ef = circ(dets[j][m].f - f, v.prf()) / (v.prf() / v.pulses as f64);
                                if ef.abs() < 1.2 && used.last().is_none_or(|u| u.0 != j) {
                                    used.push((j, m));
                                    cost += e * e + ef * ef;
                                    sum += e * v.gate_m();
                                }
                            }
                            let c = used.len();
                            let better = best.as_ref().is_none_or(|b| c > b.0 || (c == b.0 && cost < b.3));
                            if c > 0 && better {
                                best = Some((c, r + sum / c as f64, f * lam / 2.0 + vm, cost, used));
                            }
                        }
                    }
                    r += w.ru();
                }
            }
        }
        best.map(|b| (b.0, b.1, b.2, b.4))
    }

    /// Track while scan: put plots into tracks.
    fn associate(&mut self, plots: Vec<Plot>) {
        let now = self.world.time;
        // Engine blade lines are at the place of the body, but weaker and with a wrong speed.
        // With a steady beam, the transmitter can cover the body at one moment, so use the last second.
        let recent: Vec<Plot> = self.plots.iter().filter(|q| self.ctl.steer.is_some() && now - q.time < 1.0).copied().collect();
        // HPRF: a group of lines that are near to each other gets a wrong range from the FM slope.
        let wide = if self.mode() == Mode::Hprf { 3000.0 } else { 400.0 };
        let blade = |p: &Plot| {
            plots.iter().chain(&recent).any(|q| {
                let near = p.range.zip(q.range).is_some_and(|(a, b)| (a - b).abs() < if q.time < now { 1500f64.max(wide) } else { wide });
                // The same line again is not a blade line.
                let line = q.time == now || p.closure.zip(q.closure).is_some_and(|(a, b)| (a - b).abs() > 20.0);
                near && line && q.snr_db > p.snr_db + 10.0 && off_beam((q.az, q.el), p.az, p.el).0.abs() < self.hw.bw_az
            })
        };
        let plots: Vec<Plot> = plots.iter().filter(|p| !blade(p)).copied().collect();
        let same_pass = (0.35 * self.frame_s).min(1.0);
        // An aircraft radar gets a strong echo from the ground straight down. It has no closure.
        let down = (self.ctl.platform == Platform::Airborne).then_some(self.world.own[2]);
        let altitude = |p: &Plot| {
            let still = p.closure.is_some_and(|c| c.abs() < 80.0);
            still && p.range.zip(down).is_some_and(|(r, h)| r > h - 300.0 && r < h + 1000.0)
        };
        let beam = self.visit.is_some();
        for p in plots.into_iter().filter(|p| !altitude(p)) {
            let p = Plot { beam, ..p };
            // The same target in the next beam position: one plot, not two.
            let twin = self.plots.iter().rposition(|q| {
                let near = |a: Option<f64>, b: Option<f64>, most: f64| match (a, b) {
                    (Some(a), Some(b)) => (a - b).abs() < most,
                    (None, None) => true,
                    _ => false,
                };
                q.time < now && now - q.time < same_pass && near(p.range, q.range, 400.0) && near(p.closure, q.closure, 15.0) && off_beam((q.az, q.el), p.az, p.el).0.abs() < 0.5 * self.hw.bw_az
            });
            if let Some(q) = twin.filter(|_| self.mode() != Mode::Pulse).and_then(|i| self.plots.remove(i)) {
                let w = 1.0 / (1.0 + 10f64.powf(f64::from(p.snr_db - q.snr_db) / 10.0));
                let mean = |a: f64, b: f64| a + w * (b - a);
                self.plots.push_back(Plot { az: wrap(p.az + w * wrap(q.az - p.az)), el: mean(p.el, q.el), snr_db: p.snr_db.max(q.snr_db), ..p });
            } else {
                self.plots.push_back(p);
            }
            while self.plots.len() > 600 {
                self.plots.pop_front();
            }
            // Nearer than one mile there is only clutter from the edge of the pulse.
            let Some(r) = p.range.filter(|r| *r > NM) else { continue };
            let pos = self.world.place(r, p.az, p.el);
            let dir: [f64; 3] = std::array::from_fn(|i| (pos[i] - self.world.own[i]) / r);
            let own = self.world.own_speed * dir[1];
            // Radial speed over the ground, away from the radar.
            let radial = p.closure.map(|c| own - c);
            let sigma = 500.0 + r * self.hw.bw_az * 0.12;
            // The accuracy of this plot, for the filter.
            // The FM slope of HPRF gives a poor range.
            let noise = (r * accuracy(self.hw.bw_az, p.snr_db)).hypot(if self.mode() == Mode::Hprf { 200.0 } else { 40.0 }).powi(2);
            let mut best: Option<(f64, usize)> = None;
            for (i, t) in self.tracks.iter().enumerate() {
                let dt = now - t.last;
                let q = (0..2).map(|k| t.pos[k] + t.vel[k] * dt - pos[k]).fold(0.0f64, |a, b| a.hypot(b));
                let unknown = if t.hits < 2 && p.closure.is_none() { 700.0 } else { 90.0 };
                let v: f64 = (0..3).map(|k| t.vel[k] * dir[k]).sum();
                let agree = radial.is_none_or(|x| (x - v).abs() < 60.0 + 40.0 * dt);
                let gate = if self.mode() == Mode::Pulse {
                    3.5 * sigma + unknown * dt
                } else {
                    // Four sigma of the track and the plot together, or two aircraft become one track.
                    let [x, c, v] = t.var;
                    150.0 + 4.0 * (x + 2.0 * dt * c + dt * dt * v + TURN * dt.powi(3) / 3.0 + noise).sqrt()
                };
                // The range is exact and the angle is not, so a Pulse plot must agree in range.
                let agree = agree && (self.mode() != Mode::Pulse || {
                    let along: f64 = (0..3).map(|k| (t.pos[k] + t.vel[k] * dt - pos[k]) * dir[k]).sum();
                    along.abs() < if t.hits < 2 { 200.0 + 700.0 * dt } else { 250.0 + 12.0 * dt * dt }
                });
                if q < gate && agree && best.is_none_or(|b| q < b.0) {
                    best = Some((q, i));
                }
            }
            let pulse = self.mode() == Mode::Pulse;
            match best {
                Some((_, i)) => {
                    let t = &mut self.tracks[i];
                    let dt = now - t.last;
                    // The same target in the next beam position: no new hit.
                    let fresh = dt > same_pass || self.ctl.steer.is_some() && now - t.seen > same_pass || self.visit.is_some() && dt > 0.0;
                    // Kalman filter for a target that can turn with about 1.5 g.
                    let [x, c, v] = t.var;
                    let turn = TURN * dt;
                    let (x, c, v) = (x + 2.0 * dt * c + dt * dt * v + turn * dt * dt / 3.0, c + dt * v + turn * dt / 2.0, v + turn);
                    let (mut a, mut b) = (x / (x + noise), c / (x + noise));
                    t.var = [(1.0 - a) * x, (1.0 - a) * c, v - b * c];
                    if pulse {
                        // Ground echoes mix with the target, so its accuracy is not known.
                        (a, b) = match (fresh, t.hits) {
                            (false, _) => (0.35, 0.0),
                            (_, 1) => (0.8, 0.9 / dt),
                            _ => (0.55, 0.25 / dt),
                        };
                    }
                    for k in 0..3 {
                        let pred = t.pos[k] + t.vel[k] * dt;
                        let e = pos[k] - pred;
                        t.pos[k] = pred + a * e;
                        if k < 2 {
                            t.vel[k] += b * e;
                        }
                    }
                    if let Some(x) = radial {
                        let v: f64 = (0..3).map(|k| t.vel[k] * dir[k]).sum();
                        for k in 0..3 {
                            t.vel[k] += 0.8 * (x - v) * dir[k];
                        }
                    }
                    t.last = now;
                    t.snr_db = p.snr_db;
                    t.hits += u32::from(fresh);
                    if fresh {
                        t.seen = now;
                    }
                }
                // A steady beam gives many plots of one target, and some have a large range error.
                None if self.ctl.steer.is_some()
                    && self.tracks.iter().any(|t| {
                        let dt = now - t.last;
                        let e: [f64; 3] = std::array::from_fn(|k| t.pos[k] + t.vel[k] * dt - pos[k]);
                        let v: f64 = (0..3).map(|k| t.vel[k] * dir[k]).sum();
                        e[0].hypot(e[1]) < 3000.0 && radial.is_some_and(|x| (x - v).abs() < 20.0)
                    }) => {}
                // A weak echo or an engine blade line of an aircraft, from the next bar, is not a second aircraft.
                None if self.mode() == Mode::Hprf
                    && self.tracks.iter().any(|t| {
                        let dt = now - t.last;
                        let e: [f64; 3] = std::array::from_fn(|k| t.pos[k] + t.vel[k] * dt - pos[k]);
                        t.snr_db > p.snr_db + 10.0 && e[0].hypot(e[1]) < 3000.0
                    }) => {}
                None if self.tracks.len() < 200 => {
                    let v = radial.unwrap_or(0.0);
                    if self.mode() == Mode::Hprf {
                        // The weak echo from the bar before this one can already have a new track.
                        self.tracks.retain(|t| {
                            let dt = now - t.last;
                            let e: [f64; 3] = std::array::from_fn(|k| t.pos[k] + t.vel[k] * dt - pos[k]);
                            t.hits > 2 || p.snr_db < t.snr_db + 10.0 || e[0].hypot(e[1]) > 1500.0
                        });
                    }
                    self.tracks.push(Track {
                        id: self.next_track,
                        pos,
                        vel: dir.map(|d| d * v),
                        hits: 1,
                        last: now,
                        seen: now,
                        asked: 0.0,
                        kind: None,
                        tried: -100.0,
                        snr_db: p.snr_db,
                        // The Doppler gives the speed along the beam, but not across it.
                        var: [noise, 0.0, if radial.is_some() { 200f64.powi(2) } else { 400f64.powi(2) }],
                        need: if radial.is_some() { 2 } else { 3 },
                    });
                    self.next_track += 1;
                }
                None => {}
            }
        }
        let f = self.frame_s;
        // An array sends a beam to each track each second. A track with no echo in that beam is lost.
        // A scan must have one more pass of the beam before it can lose a track.
        let beams = self.beams[0].array && self.mode() != Mode::Pulse && self.ctl.steer.is_none();
        let most = match self.ctl.timeout {
            t if t > 0.0 && beams => t,
            t if t > 0.0 => t.max(1.3 * f),
            _ if beams => (3.6 * f).min(TIMEOUT),
            _ => 3.6 * f,
        };
        self.tracks.retain(|t| now - t.last < if t.firm() { most } else { most.min(2.6 * f) });
        if self.chosen.is_some_and(|p| self.tracks.iter().all(|t| t.id != p.0)) {
            self.pick_track(None);
        }
    }

    /// Drive the dish for the time of one CPI: scan, or follow the locked target.
    fn order(&mut self, el: f64, dur: f64) {
        let d = Drive { size: self.ctl.mass_size(), ..self.ctl.drive };
        let el = el.clamp(-2f64.to_radians(), 90f64.to_radians());
        let (a, e) = &mut self.dish;
        let mut clicks = std::mem::take(&mut self.clicks);
        match &self.stt {
            Some(s) => {
                let goal = a.count + wrap(s.az - a.count);
                a.run(&d, goal, s.az_rate.clamp(-0.5, 0.5), 9.0, dur, &mut clicks);
                e.run(&d, el, s.el_rate.clamp(-0.5, 0.5), 9.0, dur, &mut clicks);
            }
            None if self.ctl.steer.is_some() => {
                let to = self.ctl.steer.map_or(0.0, |s| s.0.to_radians());
                a.run(&d, a.count + wrap(to - a.count), 0.0, 9.0, dur, &mut clicks);
                e.run(&d, el, 0.0, 9.0, dur, &mut clicks);
            }
            None => {
                // One beam step in the time of one dwell.
                let dwell: f64 = wave::dwell(self.ctl.mode, self.ctl.scale, 0).iter().map(Wave::duration).sum();
                let rate = 0.7 * spread(self.hw.bw_az, el) / dwell;
                let goal = if self.ctl.scan >= 180.0 {
                    a.count + 1.0
                } else {
                    a.count + self.dir * (self.ctl.scan.to_radians() + 0.01) - self.ctl.from_middle(a.count)
                };
                a.run(&d, goal, 0.0, rate, dur, &mut clicks);
                e.run(&d, el, 0.0, 9.0, dur, &mut clicks);
            }
        }
        self.clicks = clicks;
    }

    /// Move the beam to the next position.
    fn advance(&mut self) {
        let span = self.ctl.scan.to_radians();
        if let Some((az, _)) = self.ctl.steer {
            self.az = wrap(if self.ctl.platform == Platform::Ground { self.dish.0.count } else { az.to_radians() });
            return;
        }
        if self.ctl.platform == Platform::Ground {
            let az = wrap(self.dish.0.count);
            let end = if self.ctl.scan >= 180.0 { az < self.az - 3.0 } else { self.ctl.from_middle(az) * self.dir >= span };
            self.az = az;
            if end {
                self.dir = if self.ctl.scan >= 180.0 { 1.0 } else { -self.dir };
                self.end_bar();
            }
            return;
        }
        let step = 0.7 * self.hw.bw_az;
        self.az += self.dir * step;
        let full = self.ctl.scan >= 180.0;
        let mid = self.ctl.middle().to_radians();
        let from = self.ctl.from_middle(self.az) * self.dir;
        if !full && from < -span - step {
            // The scan has a new middle: start at its near side.
            self.az = mid - self.dir * span;
        }
        let end = if full { self.az > span } else { from > span };
        if !end {
            return;
        }
        if full {
            self.az -= 2.0 * span;
            self.dir = 1.0;
        } else {
            self.az = mid + self.dir * span;
            self.dir = -self.dir;
        }
        self.end_bar();
    }

    /// An array can put its beam on a track between two beams of the scan. A new track gets a second look
    /// immediately, and each track gets a look each second. Not more than each second beam goes to a track.
    fn due(&mut self) -> Option<(f64, f64)> {
        let now = self.world.time;
        if !self.beams[0].array || self.ctl.steer.is_some() || self.mode() == Mode::Pulse || std::mem::take(&mut self.visited) {
            return None;
        }
        let mut best: Option<(f64, usize, (f64, f64))> = None;
        for (i, t) in self.tracks.iter().enumerate() {
            // HPRF measures the range with the FM slope. A wrong range comes again in a second look, so there
            // the next scan must confirm a new track.
            if !t.firm() && self.mode() == Mode::Hprf {
                continue;
            }
            let wait = if t.firm() || t.asked > t.last { UPDATE } else { -1.0 };
            let late = now - t.last.max(t.asked) - wait;
            if late > 0.0 && best.is_none_or(|b| late > b.0) && let Some(b) = self.beam_to(t) {
                best = Some((late, i, b));
            }
        }
        // NCTR: the other beams go to one track until the radar knows its type. A track that is late by
        // one second gets its beam first.
        if self.ctl.nctr && !self.quiet {
            if let Some((id, t0)) = self.job {
                let i = self.tracks.iter().position(|t| t.id == id);
                let gone = i.is_none_or(|i| self.tracks[i].kind.is_some() || self.beam_to(&self.tracks[i]).is_none());
                if gone || now - t0 > TYPE_TIME {
                    if let Some(i) = i {
                        self.tracks[i].tried = now;
                    }
                    self.job = None;
                }
            }
            if self.job.is_none() {
                let open = |t: &&Track| t.firm() && t.kind.is_none() && now - t.tried > TYPE_AGAIN && self.beam_to(t).is_some();
                self.job = self.tracks.iter().filter(open).min_by(|a, b| a.tried.total_cmp(&b.tried)).map(|t| (t.id, now));
                if self.job.is_some() {
                    self.ident.stop();
                }
            }
            if let Some((id, _)) = self.job
                && best.is_none_or(|b| b.0 < 1.0)
                && let Some(i) = self.tracks.iter().position(|t| t.id == id)
                && let Some(b) = self.beam_to(&self.tracks[i])
            {
                best = Some((f64::MAX, i, b));
            }
        } else if !self.ctl.nctr {
            self.job = None;
        }
        // The selected track gets the spare beams until the radar knows its type, and then four beams each second.
        if let Some((id, t0)) = self.chosen.filter(|_| !self.quiet && self.ctl.digital())
            && best.is_none_or(|b| b.0 < 1.0 || b.0 == f64::MAX)
            && let Some(i) = self.tracks.iter().position(|t| t.id == id && t.firm())
            && (self.tracks[i].kind.is_none() && now - t0 < TYPE_TIME || now - self.tracks[i].asked > 0.25)
            && let Some(b) = self.beam_to(&self.tracks[i])
        {
            best = Some((f64::MAX, i, b));
        }
        let (_, i, beam) = best?;
        self.tracks[i].asked = now;
        self.visit_for = Some(self.tracks[i].id);
        self.visited = true;
        Some(beam)
    }

    /// An array with a selected track shows and plays only the beams to that track. True for a beam
    /// that is not for the selected track.
    fn aside(&self) -> bool {
        self.focus().is_some_and(|id| self.visit.is_none() || self.visit_for != Some(id))
    }

    /// The selected track of an array, when the array can send beams to it.
    fn focus(&self) -> Option<u32> {
        let (id, _) = self.chosen?;
        let array = self.beams[0].array && self.stt.is_none() && self.mode() != Mode::Pulse && self.ctl.steer.is_none();
        (array && !self.quiet && self.ctl.digital() && self.tracks.iter().any(|t| t.id == id && t.firm() && self.beam_to(t).is_some())).then_some(id)
    }

    /// In a lock the scan does not update the tracks. The track of the locked target gets its place and
    /// its speed from the lock, so its symbol stays on the target.
    fn carry(&mut self) {
        let Some(s) = self.stt.filter(|s| !s.hold) else {
            self.carried = None;
            return;
        };
        if !s.locked() || s.memory || s.coast > 0.3 {
            return;
        }
        let now = self.world.time;
        let pos = self.world.place(s.range, s.az, s.el);
        // The place one second later, without the movement of the radar.
        let next = self.world.place(s.range - s.closure, s.az + s.usual.0, s.el + s.usual.1);
        let vel = [next[0] - pos[0], next[1] - pos[1] + self.world.own_speed, next[2] - pos[2]];
        let known = self.carried.filter(|id| self.tracks.iter().any(|t| t.id == *id));
        // The track that is nearest to the lock, when it started from that track.
        let near = |t: &Track| {
            let dt = now - t.last;
            (0..3).map(|k| (t.pos[k] + t.vel[k] * dt - pos[k]).powi(2)).sum::<f64>().sqrt()
        };
        let found = || self.tracks.iter().filter(|t| t.firm()).map(|t| (near(t), t.id)).filter(|x| x.0 < 6000.0).min_by(|a, b| a.0.total_cmp(&b.0)).map(|x| x.1);
        self.carried = known.or_else(found);
        if let Some(t) = self.carried.and_then(|id| self.tracks.iter_mut().find(|t| t.id == id)) {
            (t.pos, t.vel, t.last, t.snr_db) = (pos, vel, now, s.snr_db);
        }
    }

    /// The direction of a track now, if it is in the scan.
    fn beam_to(&self, t: &Track) -> Option<(f64, f64)> {
        let dt = self.world.time - t.last;
        let l = self.world.look_at(std::array::from_fn(|k| t.pos[k] + t.vel[k] * dt), [0.0; 3]);
        let near = self.off_plate(l.az).abs() < (crate::world::ARRAY_SCAN + 5.0).to_radians();
        (near && self.ctl.from_middle(l.az).abs() < self.ctl.scan.to_radians() && !self.ctl.past_gimbal(l.az, l.el)).then_some((l.az, l.el))
    }

    /// NCTR in the scan: a beam to a track gave an echo, so the radar measures the engine lines and the
    /// range profile for the time of that beam.
    fn type_track(&mut self, dt: f64) {
        let now = self.world.time;
        let Some(id) = self.visit_for.filter(|_| self.visit.is_some() && !self.quiet && self.ctl.digital()) else { return };
        let picked = self.chosen.is_some_and(|p| p.0 == id);
        if !picked && self.job.is_none_or(|j| j.0 != id) {
            return;
        }
        let Some(i) = self.tracks.iter().position(|t| t.id == id) else { return };
        let t = &self.tracks[i];
        if t.last < now {
            return;
        }
        let far = |x: &Target| (x.pos[0] - t.pos[0]).hypot(x.pos[1] - t.pos[1]);
        let Some(x) = self.world.targets.iter().min_by(|a, b| far(a).total_cmp(&far(b))).filter(|x| far(x) < 2000.0).cloned() else { return };
        let l = self.world.look(&x);
        let air = self.hw.air(self.world.own[2], x.pos[2], l.range);
        let ident = if picked { &mut self.look } else { &mut self.ident };
        ident.step(now, dt, &x, &l, &self.hw, air, true);
        if let Some(d) = ident.id.clone() {
            relabel(&mut self.tracks[i].kind, &d);
            if d.name().is_some() {
                self.job = self.job.filter(|j| j.0 != id);
            }
        }
    }

    fn end_bar(&mut self) {
        // The beam goes to and fro, from the top bar to the bottom bar (bar 0), and then up to the top left. So the top
        // bar goes from left to right. After a change of the bars, one bar can have the wrong direction: scan it again.
        let from_top = self.ctl.bars - 1 - self.bar;
        let next = if from_top.is_multiple_of(2) { -1.0 } else { 1.0 };
        if self.ctl.bars > 1 && self.ctl.scan < 180.0 && self.dir != next {
            return;
        }
        if self.bar > 0 {
            self.bar -= 1;
        } else {
            self.bar = self.ctl.bars - 1;
            if self.world.time > self.swept + 2.0 {
                self.swept = self.world.time;
                self.sweeps += 1;
            }
            self.frame_s = (self.world.time - self.frame_start).clamp(0.5, 120.0);
            self.frame_start = self.world.time;
        }
    }

    /// Move the lock to the strongest echo in the box.
    #[allow(clippy::too_many_arguments)]
    fn take(&mut self, mut s: Stt, b: Box2, tries: u32, cpi: &Cpi, sp: &[Vec<C32>; 4], power: &[f32], notch: f64, beam: (f64, f64)) -> Stt {
        let w = cpi.wave;
        let (ng, n) = (w.gates, w.pulses);
        let mode = self.mode();
        let pulse = mode == Mode::Pulse;
        let bin = w.prf() / n as f64;
        let middle = (b.doppler.0 + b.doppler.1) / 2.0;
        let mut best: Option<Det> = None;
        for g in (b.gates.0.round().max(w.tx as f64) as usize)..=(b.gates.1.round().clamp(0.0, ng as f64 - 1.0) as usize) {
            for k in 0..if pulse { 1 } else { n } {
                let f = circ(k as f64 * bin, w.prf());
                let p = power[if pulse { g } else { g * n + k }];
                let least = if pulse { 1.8 } else { 11.0 };
                if p < least || best.is_some_and(|d| p <= d.p) || !pulse && (f.abs() < notch || circ(f - middle, w.prf()).abs() > (b.doppler.1 - b.doppler.0) / 2.0) {
                    continue;
                }
                let d = if pulse { Det { g: g as f64, f: 0.0, p, daz: 0.0, del: 0.0, side: self.gate_side(cpi, g) } } else { Det { p, ..self.measure(&w, sp, power, g, k) } };
                if self.in_main_lobe(&d, 0.9) {
                    best = Some(d);
                }
            }
        }
        let gates = best.map_or(0.0, |d| circ(d.g - w.fold(s.range), ng as f64));
        if !s.hold {
            let dt = w.duration();
            s.range -= s.closure * dt;
            s.az = wrap(s.az + s.az_rate * dt);
            s.el += s.el_rate * dt;
        }
        let Some(d) = best else {
            s.pick = (tries < 4).then_some((b, tries + 1));
            if s.pick.is_none() {
                self.say("NO ECHO IN THE BOX");
            }
            return s;
        };
        // Another line of the same target, or another target.
        let same = gates.abs() < 3.0 && s.locked() && !s.hold;
        let range = s.range + gates * w.gate_m();
        let mut closure = s.closure;
        if matches!(mode, Mode::Hprf | Mode::Mprf) {
            // The Doppler is folded. The rate of the measured range shows which fold is correct,
            // also when the lock was on a wrong line.
            let fold = w.prf() * self.hw.lambda / 2.0;
            let near = if same { s.closure - s.slip } else { s.closure };
            closure = d.f * self.hw.lambda / 2.0 + cpi.vm;
            closure += ((near - closure) / fold).round() * fold;
        }
        let (az, el) = if same || pulse { (s.az, s.el) } else { on_beam(beam, d.daz, d.del) };
        let (az_rate, el_rate) = if same { (s.az_rate, s.el_rate) } else { (0.0, 0.0) };
        // The place on the map is exact, so the gates are small from the start.
        let good = if matches!(mode, Mode::Hprf | Mode::Mprf) { 5 } else { 0 };
        self.say(if b.doppler.1 - b.doppler.0 < 8.5 * bin && !pulse { "LOCK ON THE BODY LINE" } else { "LOCK ON THE BOX" });
        Stt { az_rate, el_rate, narrow: s.narrow, snr_db: db(d.p), good, fresh: good, wave: Some(w), ..self.stt_new(range, closure, az, el) }
    }

    /// Single target track: range gate, Doppler filter and monopulse angles.
    fn follow(&mut self, mut s: Stt, cpi: &Cpi, sp: &[Vec<C32>; 4], power: &[f32], notch: f64, beam: (f64, f64)) -> Option<Stt> {
        let w = cpi.wave;
        let (ng, n) = (w.gates, w.pulses);
        let dt = w.duration();
        let mode = self.mode();
        s.wave = Some(w);
        if self.ctl.past_gimbal(s.az, s.el) {
            self.say("LOCK LOST AT GIMBAL LIMIT");
            return None;
        }
        if let Some((b, tries)) = s.pick {
            return Some(self.take(s, b, tries, cpi, sp, power, notch, beam));
        }
        if s.hold {
            // The antenna stays, and the Tilt control moves it up and down.
            s.el = self.scan_el();
            let g = (w.fold(s.range).round() as usize).clamp(w.tx, ng - 1);
            let line = if mode == Mode::Pulse { &power[g..=g] } else { &power[g * n..(g + 1) * n] };
            s.snr_db += (1.0 - (-dt / 0.2).exp()) as f32 * (db(line.iter().copied().fold(0.0, f32::max)) - s.snr_db);
            return Some(s);
        }
        // The gate at the start of the CPI and the filter for its centre.
        let g = w.fold(s.range);
        let notch = if self.ground_gate(&w, (s.az, s.el), g) { notch } else { 0.0 };
        let weak = self.weak_ground(&w, power, g, notch);
        let fp = 2.0 * (s.closure - cpi.vm) / self.hw.lambda + w.ramp * 2.0 * s.range / C;
        let ranging = w.ramp > 0.0;
        let bin = w.prf() / n as f64;
        let hprf = ng < 40;
        let acquiring = s.good < 5;
        let reach = if hprf {
            2.0
        } else if s.find.is_some() {
            60.0
        } else if mode == Mode::Pulse && acquiring {
            // Wide for the first echo only, or the gate walks along the ground to the radar.
            if s.good == 0 { 6.0 } else { 1.6 }
        } else if mode == Mode::Lprf && s.good == 0 {
            // The dish also needs time to turn to an old plot.
            // An old plot has its own allowance for the flight since then.
            if s.blur > 0.0 { 4.0 + (s.blur + 350.0 * (self.world.time - s.since)) / w.gate_m() } else { 10.0 }
        } else if acquiring { if matches!(mode, Mode::Pulse | Mode::Lprf) { 10.0 } else { 5.0 } } else if s.memory { 1.6 + 0.3 * s.coast } else { 1.6 + 2.0 * s.coast };
        // Pointing error of the dish: the monopulse angle is relative to the beam.
        let miss = off_beam(beam, s.az, s.el);
        let mut hit: Option<Det> = None;
        if mode == Mode::Pulse {
            let lo = (g - reach).max(w.tx as f64) as usize;
            let hi = ((g + reach) as usize + 1).min(ng - 1);
            if let Some(k) = (lo..=hi).max_by(|&a, &b| power[a].total_cmp(&power[b]))
                && power[k] > 1.8
            {
                // Split gate: the centre of the echo in a soft window. The window is on the
                // strongest gate at first, and on the predicted range in a track.
                let mid = if s.good == 0 || s.coast > 0.1 { k as f64 } else { g };
                let (mut a, mut e, mut sum, mut at) = (0f64, 0f64, 0f64, 0f64);
                for j in (mid - 2.0).ceil().max(w.tx as f64) as usize..=((mid + 2.0) as usize).min(ng - 1) {
                    let d = j as f64 - mid;
                    let soft = (d * std::f64::consts::PI / 4.0).cos().powi(2);
                    for i in j * n..(j + 1) * n {
                        let c = cpi.ch[0][i].conj();
                        a += soft * f64::from((cpi.ch[1][i] * c).re);
                        e += soft * f64::from((cpi.ch[2][i] * c).re);
                        sum += soft * f64::from(c.norm_sqr());
                        at += soft * d * f64::from(c.norm_sqr());
                    }
                }
                hit = Some(Det { g: mid + at / sum, f: 0.0, p: power[k] * n as f32, daz: Hardware::angle(a / sum, self.hw.bw_az), del: Hardware::angle(e / sum, self.hw.bw_el), side: self.gate_side(cpi, k) });
            }
        } else {
            s.notched = circ(fp, w.prf()).abs() < notch;
            // In a good lock, take only an echo that can be the target:
            // the ground is weaker, and it pulls the beam down.
            // A beam that looks up has no ground in it.
            let low = s.el < 0.8;
            let close = low && (2.0 * (s.closure - cpi.vm) / self.hw.lambda).abs() < notch + 2.0 * 20.0 / self.hw.lambda;
            // A target that comes out of the clutter gets faster: that is no reason for the memory.
            let inward = (s.closure - cpi.vm).abs() < (s.slow - cpi.vm).abs() + 1.0;
            s.memory = if s.coast > 0.05 { s.memory || close && inward && s.coast < 0.3 && s.good > 40 } else { false };
            let strict = low && s.good > 40;
            let wide = if s.memory { (0.35 + 0.04 * s.coast).min(0.7) } else { (0.35 + 0.4 * s.coast).min(0.8) };
            // The wide feed has less gain than the pencil beam, on transmit and on receive.
            let less = 2.0 * (self.beams[1].steered(self.off_plate(s.az), s.el).gain_db - self.hw.gain_db).max(0.0);
            let usual = if strict { 10f64.powf((s.level - less - 15.0) / 10.0) as f32 } else { 0.0 };
            let window = match mode {
                Mode::Lprf => w.prf(),
                _ if ranging => 5.0 * bin + 400.0,
                _ if s.find.is_some() => 2.0 * bin + 2.0 * 8.0 / self.hw.lambda,
                // LPRF gives a poor speed, so the gate is wide after a change also.
                // The speed from the range in Pulse mode is late when the target turns.
                _ if s.late && s.fresh < 5 => 5.0 * bin + 2.0 * 60.0 / self.hw.lambda,
                _ if acquiring || s.fresh < 5 => 5.0 * bin + 2.0 * 25.0 / self.hw.lambda,
                // A coasting target can turn: open the gate with time.
                _ => 2.0 * bin + 2.0 * (2.0 + 60.0 * s.coast) / self.hw.lambda,
            };
            let mut top = 0.0;
            let least = if s.good == 0 && mode == Mode::Lprf { 16.0 } else if acquiring || mode == Mode::Lprf { 11.0 } else { 18.0 };
            let least = usual.max(least);
            for gi in w.tx..ng {
                if circ(gi as f64 - g, ng as f64).abs() > reach {
                    continue;
                }
                for k in 0..n {
                    let f = circ(k as f64 * bin, w.prf());
                    let p = power[gi * n + k];
                    // For the first echo of an LPRF lock, the range gate is wide. An echo near the
                    // plot is better than a stronger aircraft far from it.
                    let near = if mode == Mode::Lprf && s.good == 0 { 1.0 / (1.0 + (2.0 * circ(gi as f64 - g, ng as f64) / reach).powi(2)) as f32 } else { 1.0 };
                    // An echo in the notch that is much stronger than the ground there is an aircraft.
                    let ground = f.abs() < notch && weak.is_none_or(|l| p < 16.0 * l);
                    if p < least || p * near < top || ground || circ(f - fp, w.prf()).abs() > window {
                        continue;
                    }
                    // The local floor: the other gates at this Doppler, or the other filters.
                    let floor = if hprf {
                        (8..24).map(|d| power[gi * n + (k + d) % n] + power[gi * n + (k + n - d) % n]).sum::<f32>() / 32.0
                    } else {
                        let far = |x: &usize| circ(*x as f64 - gi as f64, ng as f64).abs() > 3.0;
                        let (sum, c) = (w.tx..ng).filter(far).fold((0.0, 0), |a, x| (a.0 + power[x * n + k].min(p), a.1 + 1));
                        sum / c as f32
                    };
                    if p < 8.0 * floor || self.altitude_line(&w, cpi.vm, gi as f64, f) {
                        continue;
                    }
                    let d = self.measure(&w, sp, power, gi, k);
                    // Distance from the predicted direction, in beam widths.
                    let off = ((d.daz + miss.0) / self.hw.bw_az).hypot((d.del + miss.1) / self.hw.bw_el);
                    if strict && off > wide {
                        continue;
                    }
                    if self.in_main_lobe(&d, 0.8) {
                        top = p * near;
                        hit = Some(d);
                    }
                }
            }
            // No echo at the place of the lock, but an echo with the usual strength is near in
            // range at another Doppler: the lock was on a wrong line. Go to that echo.
            let aimed = (miss.0 / self.hw.bw_az).hypot(miss.1 / self.hw.bw_el) < 1.0;
            if hit.is_none() && strict && aimed && !s.memory && s.coast > 0.25 && mode != Mode::Lprf && !ranging && s.find.is_none() {
                let mut best: Option<(usize, usize, f32)> = None;
                for gi in (w.tx..ng).filter(|gi| circ(*gi as f64 - g, ng as f64).abs() <= reach) {
                    for k in 0..n {
                        let (f, p) = (circ(k as f64 * bin, w.prf()), power[gi * n + k]);
                        // 6 dB below the usual level, for the changes of the echo.
                        if p > 8.0 * usual && f.abs() > notch && best.is_none_or(|b| p > b.2) && !self.altitude_line(&w, cpi.vm, gi as f64, f) {
                            best = Some((gi, k, p));
                        }
                    }
                }
                let found = best.map(|(gi, k, _)| self.measure(&w, sp, power, gi, k)).filter(|d| self.in_main_lobe(d, 0.8));
                s.again = match found {
                    Some(d) if (d.f - s.again.0).abs() < 3.0 * bin => (d.f, d.g, s.again.2 + 1),
                    Some(d) => (d.f, d.g, 1),
                    None => (0.0, 0.0, 0),
                };
                if s.again.2 >= 6 {
                    let (f, gate) = (s.again.0, s.again.1);
                    s.again.2 = 0;
                    s.pick = Some((Box2 { wave: w, az: s.az, gates: (gate - 3.0, gate + 3.0), doppler: (f - 4.0 * bin, f + 4.0 * bin) }, 0));
                }
            }
        }
        // With MTI, a PRF can be blind for the target. Then the rest of the ground is not an echo.
        let hit = hit.filter(|d| mode != Mode::Pulse || !self.ctl.mti || self.ctl.mode != Mode::Pulse || s.good < 40 || f64::from(db(d.p)) > s.level - 12.0);
        // An echo outside the main lobe is sidelobe clutter, not the target.
        let hit = hit.filter(|d| self.in_main_lobe(d, 0.9));
        // While the dish turns to the target, the echoes are from other directions.
        let there = (miss.0 / self.hw.bw_az).hypot(miss.1 / self.hw.bw_el) < 1.0;
        let mut hit = hit.filter(|_| there);
        // The echo is clear of the weak ground: the notch does not hide it.
        s.notched &= hit.is_none() || weak.is_none();
        if s.memory {
            // Ground echoes are different in each CPI. The target is steady.
            match hit {
                Some(d) => {
                    let v = s.closure + circ(d.f - fp, w.prf()) * self.hw.lambda / 2.0;
                    let r = circ(d.g - g, ng as f64) * w.gate_m();
                    let same = (v - s.again.0).abs() < 8.0 && (r - s.again.1).abs() < 150.0;
                    s.again = (v, r, if same { s.again.2 + 1 } else { 1 });
                }
                None => s.again.2 = s.again.2.saturating_sub(1),
            }
            // Then go directly to the place of the echo: the memory is not exact.
            if let Some(d) = hit.filter(|_| s.again.2 >= 5) {
                (s.memory, s.coast, s.closure) = (false, 0.0, s.again.0);
                (s.az, s.el) = on_beam(beam, d.daz, d.del);
                s.range += s.again.1;
                (s.fresh, s.slip, s.votes, s.slow, s.fit) = (0, 0.0, 0, s.closure, Fit::default());
            }
            hit = None;
        }
        // Move the prediction to the end of the CPI, then correct it.
        s.range -= s.closure * dt;
        // Until the Doppler is in use, the line shows the full speed.
        s.fit.range -= if s.doppler { s.closure * dt } else { 0.0 };
        s.fit.time += dt;
        if s.coast > 0.5 {
            s.fit = Fit::default();
        }
        s.glide(dt);
        let gain = |t: f64| 1.0 - (-dt / t).exp();
        s.turns = if ranging { 0 } else { s.turns + 1 };
        if ranging {
            if let Some(d) = hit {
                let r = (circ(d.f - fp, w.prf())) / w.ramp * C / 2.0;
                s.fm.0[s.fm.1] = r;
                s.fm.1 += 1;
            }
            if s.fm.1 == 9 {
                // The median: one wrong line does not move it.
                s.fm.0.sort_by(f64::total_cmp);
                let steps = (s.fm.0[4] / w.ru()).round();
                s.range += steps * w.ru();
                s.fm.1 = 0;
            }
            return Some(s);
        }
        if let Some(mut f) = s.find {
            f.seen[f.n] = hit.map(|d| (circ(d.g - g, ng as f64), ng as f64));
            f.n += 1;
            if f.n == 8 {
                let found = f.result();
                if let Some(x) = found {
                    s.range += x * w.gate_m();
                }
                f = Find { tries: f.tries + 1, ..Find::default() };
                s.find = (found.is_none() && f.tries < 5).then_some(f);
            } else {
                s.find = Some(f);
            }
            return Some(s);
        }
        if let Some(d) = hit {
            let e = circ(d.g - g, ng as f64) * w.gate_m();
            let a = gain(if hprf { 0.4 } else { 0.12 });
            s.range += a * e;
            if acquiring && (mode == Mode::Pulse || mode == Mode::Lprf && s.good == 0) {
                // Go directly to the echo: the first error is not a speed.
                if s.good == 0 {
                    s.range += (1.0 - a) * e;
                }
            } else if mode == Mode::Pulse || mode == Mode::Lprf && !s.doppler {
                let a = gain(0.5);
                s.closure -= a * a * e / dt;
                if mode == Mode::Lprf {
                    s.fit.add(s.range + (1.0 - a) * e);
                    let (slope, error) = s.fit.slope();
                    // Good enough for the fold of the lower bands. Later fits correct the others.
                    if s.fit.time > 0.7 && error < 12.0 || s.fit.time > 3.0 {
                        s.closure = -slope;
                        (s.doppler, s.off, s.fit) = (true, 99, Fit::default());
                    }
                }
            } else if mode == Mode::Lprf {
                // The Doppler gives the exact speed in its fold. The range shows the fold.
                let miss = circ(d.f - fp, w.prf());
                // The body line can be in the notch. Then this gate has a strong echo there that the
                // gates around it do not have. The other PRF moves the body line out.
                let still = |g: usize| (0..n).filter(|&k| circ(k as f64 * bin, w.prf()).abs() < notch).map(|k| power[g * n + k]).fold(0.0, f32::max);
                let gate = (d.g.round() as usize).clamp(w.tx, ng - 1);
                let around = (4..9).flat_map(|i| [gate.saturating_sub(i).max(w.tx), (gate + i).min(ng - 1)]).map(still).fold(0.0, f32::max);
                let hidden = still(gate) > 5.0 * d.p.max(5.0 * around);
                if hidden && self.world.time > s.keep {
                    let low = wave::dwell(mode, self.ctl.scale, 0)[0].gates;
                    s.wave = Some(Wave { gates: if ng == low { low + low / 9 } else { low }, ..w });
                    (s.keep, s.off) = (self.world.time + 0.3, 99);
                } else if hidden {
                    s.off = 99;
                } else if miss.abs() < 4.0 * bin || s.off > 15 {
                    let k = if s.off > 15 { 1.0 } else { gain(0.04) };
                    s.closure += k * miss * self.hw.lambda / 2.0;
                    s.off = 0;
                } else {
                    s.off += 1;
                }
                s.fit.add(s.range + (1.0 - a) * e);
                if s.fit.time > 3.0 {
                    let (slope, error) = s.fit.slope();
                    let fold = w.prf() * self.hw.lambda / 2.0;
                    if error < fold / 5.0 {
                        s.closure -= (slope / fold).round() * fold;
                    }
                    s.fit = Fit::default();
                }
            } else {
                let f = fp + circ(d.f - fp, w.prf());
                s.closure += gain(0.04) * (f * self.hw.lambda / 2.0 + cpi.vm - s.closure);
                if !acquiring {
                    s.slip += gain(0.4) * (a * e / dt - s.slip);
                    // On an engine blade line the Doppler does not agree with the range rate. The
                    // body line is stronger, and it agrees. Move there after some CPIs.
                    let rate = s.closure - s.slip;
                    let gate = (d.g.round() as usize).clamp(w.tx, ng - 1);
                    let line = &power[gate * n..(gate + 1) * n];
                    let far = |k: usize| {
                        let f = circ(k as f64 * bin, w.prf());
                        f.abs() > notch && circ(f - d.f, w.prf()).abs() > 6.0 * bin
                    };
                    let body = (0..n).filter(|&k| far(k)).max_by(|&a, &b| line[a].total_cmp(&line[b])).filter(|&k| line[k] > 5.0 * d.p);
                    let better = body.map(|k| circ(k as f64 * bin, w.prf())).filter(|f| {
                        let fold = w.prf() * self.hw.lambda / 2.0;
                        let miss = circ(f * self.hw.lambda / 2.0 + cpi.vm - rate, fold);
                        s.fresh > 40 && miss.abs() < 0.5 * s.slip.abs()
                    });
                    // In a turn of the target, the range rate is late and the ground is near.
                    // A larger difference is a new measurement and not a turn.
                    s.slow = if (s.closure - s.slow).abs() > 45.0 { s.closure } else { s.slow + gain(1.0) * (s.closure - s.slow) };
                    let steady = (s.closure - s.slow).abs() < 6.0;
                    s.votes = if !steady { 0 } else if better.is_some() { s.votes + 1 } else { s.votes.saturating_sub(1) };
                    if let Some(f) = better.filter(|_| s.votes >= 12) {
                        s.votes = 0;
                        let g = gate as f64;
                        s.pick = Some((Box2 { wave: w, az: s.az, gates: (g - 3.0, g + 3.0), doppler: (f - 4.0 * bin, f + 4.0 * bin) }, 0));
                    }
                }
            }
            // A wrong speed makes a constant range error. MPRF folds the speed, so correct it by
            // complete folds.
            // Two short measurements must agree: the first one after a new echo is not steady.
            if mode == Mode::Mprf && s.fresh > 8 && s.coast < 0.5 {
                s.lag = (s.lag.0 + e, s.lag.1 + 1, s.lag.2);
                if s.lag.1 == 32 {
                    let fold = w.prf() * self.hw.lambda / 2.0;
                    let v = s.lag.0 / 32.0 * a / dt;
                    let wrong = (v / fold).round() * fold;
                    if wrong != 0.0 && (v - wrong).abs() < 0.3 * fold && (v - s.lag.2).abs() < 0.3 * fold {
                        s.closure -= wrong;
                        s.slow -= wrong;
                        s.slip -= wrong;
                        s.lag = (0.0, 0, f64::NAN);
                    } else {
                        s.lag = (0.0, 0, v);
                    }
                }
            } else {
                s.lag = (0.0, 0, f64::NAN);
            }
            // A weak echo gives a poor angle: it has less weight.
            let a = gain(0.15) * f64::from(d.p / (d.p + 25.0));
            let seen = on_beam(beam, d.daz, d.del);
            let (da, de) = (wrap(seen.0 - s.az), seen.1 - s.el);
            s.az += a * da;
            s.el += a * de;
            s.az_rate += a * a * 0.2 * da / dt;
            s.el_rate += a * a * 0.2 * de / dt;
            s.snr_db += gain(0.2) as f32 * (db(d.p) - s.snr_db);
            s.level += gain(if s.good < 40 { 0.1 } else { 1.0 }) * (f64::from(db(d.p)) - s.level);
            if d.p > 100.0 && s.good > 40 && s.coast == 0.0 {
                s.usual.0 += gain(1.0) * (s.az_rate - s.usual.0);
                s.usual.1 += gain(1.0) * (s.el_rate - s.usual.1);
            }
            s.good += 1;
            s.fresh += 1;
            // One noise peak does not end a coast: only a continuous echo does.
            s.coast = (s.coast - dt).max(0.0);
            // When the angle is good, change from the wide feed to the pencil beam.
            // An own track antenna must also see the target in azimuth, and get a good echo.
            let pencil = self.beams[1].bw_el;
            let own = self.ctl.track.is_none() || (da * s.el.cos()).abs() < 0.25 * self.beams[1].bw_az && self.track_snr(&s) > 14.0;
            s.narrow |= s.good > 12 && de.abs() < 0.25 * pencil && miss.1.abs() < 0.25 * pencil && own;
            if s.good == 5 {
                self.say("LOCK");
            }
        } else {
            // While the dish still turns to the target, the lock timer does not run.
            if s.good > 0 || there || self.world.time - s.since > 12.0 {
                s.coast += dt;
            }
            s.snr_db += gain(0.2) as f32 * (0.0 - s.snr_db);
            // Search for the lost echo with the wide feed.
            s.narrow &= s.coast < 0.7;
            // Do not follow a noisy rate when there is no echo. Overhead, the flight goes on.
            let k = if s.el > 0.8 { 1.0 } else { (-dt / 0.4).exp() };
            // A straight flight keeps range x range x angle rate constant: the rate grows when the
            // target comes nearer. In a long memory, a constant rate puts the beam behind the target.
            if s.el <= 0.8 && s.good > 40 {
                let nearer = 1.0 + 2.0 * s.closure * dt / s.range;
                s.usual.0 *= nearer;
                s.az_rate *= nearer;
            }
            s.az_rate = s.usual.0 + (s.az_rate - s.usual.0) * k;
            s.el_rate = s.usual.1 + (s.el_rate - s.usual.1) * k;
            if s.memory {
                // The target is where the ground hides it: its speed is that of the ground here.
                s.closure += gain(0.5) * (cpi.vm - s.closure);
            }
        }
        // Overhead, the dish must turn by 180 degrees: give it time.
        let limit = if s.good < 5 { 2.0 } else if s.el > 1.2 { 8.0 } else if s.memory { 25.0 } else { 3.0 };
        if s.coast > limit || s.range < 300.0 || s.range > 1.3 * self.ctl.scale * NM {
            let why = if s.good < 5 && self.ctl.mti && mode == Mode::Pulse { "NO MOVING ECHO" } else if s.good < 5 { "NO LOCK" } else if s.notched { "LOCK LOST IN NOTCH" } else { "LOCK LOST" };
            self.say(why);
            return None;
        }
        Some(s)
    }

    pub fn view(&self, load: f32) -> View {
        let (az, el) = match &self.stt {
            Some(s) => (s.az, s.el),
            None => self.visit.unwrap_or((self.az, self.scan_el())),
        };
        let vm = clutter::main_lobe_speed(&self.world, az, el);
        View {
            time: self.world.time,
            az,
            el,
            bar: self.bar,
            plate: self.plate,
            visit: self.visit.is_some() && self.stt.is_none(),
            typing: self.job.map(|j| j.0).filter(|_| self.stt.is_none()),
            picked: self.chosen.map(|p| p.0),
            shared: self.shares(),
            mode: self.mode(),
            wave: self.last_wave,
            notch: self.notch(az, &self.last_wave),
            notch_gates: {
                let on: Vec<bool> = (0..self.last_wave.gates).map(|g| self.ground_gate(&self.last_wave, (az, el), g as f64)).collect();
                let mut at = 0;
                on.chunk_by(|a, b| a == b).filter_map(|c| {
                    at += c.len();
                    c[0].then_some((at - c.len(), at))
                }).collect()
            },
            vm,
            hw: self.hw,
            rd: self.rd.clone(),
            profile: self.profile.clone(),
            plots: self.plots.iter().copied().collect(),
            tracks: self.tracks.iter().filter(|t| t.firm()).cloned().collect(),
            truth: self
                .world
                .targets
                .iter()
                .map(|t| {
                    let look = self.world.look(t);
                    Truth { id: t.id, look, clutter_rel: look.closure - vm, civil: t.leg.map(|_| ident::TYPES[t.kind].name) }
                })
                .collect(),
            stt: self.stt,
            id: if self.stt.is_some() { self.ident.id.clone() } else { self.look.id.clone().filter(|_| self.chosen.is_some()) },
            frame_s: self.frame_s,
            cursor: self.cursor,
            sar: self.ctl.mapping().then_some((self.sar.az, self.sar.fill)),
            message: if self.world.time - self.message.1 < 4.0 { self.message.0.clone() } else { String::new() },
            dets: self.dets,
            load,
            wf_span: if self.ctl.mapping() { self.sar.span } else { span(self.mode(), self.ctl.scale, self.hw.lambda) },
            own: self.world.own,
            own_vel: [0.0, self.world.own_speed, 0.0],
            airways: self.world.airways(),
            dish: self.dish,
            errors: self.errors.iter().copied().collect(),
        }
    }
}

/// Level of the ground that leaks into other filters: -78 dB.
const LEAK: f32 = 1.6e-8;

/// HPRF displays show the speeds to 1200 kt on each side of the ground, m/s.
const V_SHOW: f64 = 620.0;

/// Full width of the Doppler displays in HPRF, Hz.
pub fn hprf_span(lambda: f64) -> f64 {
    (4.0 * V_SHOW / lambda).min(186e3)
}

/// Full width of the Doppler waterfall, Hz. MPRF: the highest PRF. The other modes: the
/// lowest one, so that the PRF changes do not show at the sides.
/// The type label of a track takes the latest result. A result that is not safe after some seconds, and
/// that has a different first type, removes the label.
fn relabel(kind: &mut Option<(&'static str, f32)>, id: &ident::Id) {
    if let Some(name) = id.name() {
        *kind = Some((name, id.guesses[0].1));
    } else if id.time > 3.0 && kind.is_some_and(|k| id.guesses.first().is_some_and(|g| g.0 != k.0)) {
        *kind = None;
    }
}

pub fn span(mode: Mode, scale: f64, lambda: f64) -> f64 {
    match mode {
        Mode::Hprf => hprf_span(lambda),
        Mode::Mprf => 1e6 / wave::MPRF_GATES[0] as f64,
        _ => wave::dwell(mode, scale, 1)[0].prf(),
    }
}
