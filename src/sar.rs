//! Synthetic aperture radar: strip map, spotlight and Doppler beam sharpening.
//!
//! The program makes I/Q samples (range gate, pulse) and forms the image from them only.
//! The short cut is in how it makes them. In a strip, the echo of one ground line is the same
//! for each pulse except for its delay and phase. The sum over all ground lines is thus a
//! convolution, and an FFT does it exactly. For the small spotlight area the sum is one FFT.
//! Vehicles, trains and ships do not stand still, so the program adds them pulse by pulse
//! with their true distance. Their wrong place and their blur in the image come from this.
//!
//! The samples are those after the presum filter: it removes the Doppler that the image does
//! not use, so there are fewer pulses than the radar sends.

mod focus;

use crate::dsp::{C32, Rng, db, wrap};
use crate::gmti::{self, Beam, Found, Gmti, Mover};
use focus::{Pass, Patch, Want};
use crate::scene::{self, Kind, Point};
use crate::sound::{Echo, Tone};
use crate::world::{Hardware, NM, RE, World};
use rustfft::FftPlanner;
use std::collections::VecDeque;
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[derive(serde::Serialize, serde::Deserialize)]
pub enum Type {
    #[default]
    Strip,
    Spot,
    Dbs,
    /// A wide map of the objects that move, on a dim beam-sharpened map.
    Gmti,
    /// Beam sharpening of a smaller sector, with more pulses: twice as sharp.
    Dbs1,
    /// Four times as sharp, in a sector that is smaller again.
    Dbs2,
}

impl Type {
    /// A sector in front of the aircraft, not a flat image.
    pub fn sector(self) -> bool {
        matches!(self, Self::Dbs | Self::Gmti) || self.patch()
    }
    /// A part of the sector that stays at one place on the ground during a sweep.
    pub fn patch(self) -> bool {
        matches!(self, Self::Dbs1 | Self::Dbs2)
    }
    pub fn dbs(self) -> bool {
        self == Self::Dbs || self.patch()
    }
    /// Pulses in one look, half of the sector, and half of its depth as a part of the range.
    fn sharp(self) -> (usize, f64, f64) {
        match self {
            Self::Dbs1 => (128, PI / 6.0, 0.4),
            Self::Dbs2 => (256, PI / 12.0, 0.2),
            _ => (64, DBS_HALF, 0.0),
        }
    }
    /// Largest angle from the nose to the middle of a patch, degrees.
    pub fn aim_limit(self, gimbal: f64) -> f64 {
        gimbal.min(70.0) - self.sharp().1.to_degrees()
    }
}

/// The settings of the SAR modes.
#[derive(Clone, Copy, PartialEq, Debug)]
#[derive(serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct Setup {
    pub on: bool,
    pub kind: Type,
    /// Resolution on the ground, metres. Strip and spotlight.
    pub res: f64,
    /// Slant range to the middle of the image, nautical miles.
    pub range: f64,
    /// Azimuth of the middle of a DBS1 or DBS2 sector, degrees.
    pub aim: f64,
    /// Look to the right (land) or to the left (sea).
    pub right: bool,
    pub looks: usize,
    /// Strip and spotlight: find the objects that move, at the same time.
    pub gmti: bool,
    /// Largest angle between the antenna and the nose, degrees.
    pub gimbal: f64,
    /// Place for the spotlight. None: the next landmark.
    pub spot: Option<(f64, f64)>,
    /// Height of the image, pixels. A spotlight image has the same width.
    pub rows: usize,
    /// Spotlight: scan this part of the image again in fine detail. Its middle, and its side in metres.
    pub detail: Option<((f64, f64), f64)>,
}

impl Default for Setup {
    fn default() -> Self {
        Self { on: false, kind: Type::Strip, res: 3.0, range: 12.5, aim: 35.0, right: true, looks: 3, gmti: false, gimbal: crate::engine::GIMBAL, spot: None, rows: 720, detail: None }
    }
}

impl Setup {
    /// A landmark that the antenna can see for some time. `back`: degrees from the usual direction, to the nose.
    pub fn landmark(&self, own: [f64; 3], back: f64) -> (f64, f64) {
        let d = ((self.range * NM).powi(2) - own[2] * own[2]).max(1e6).sqrt();
        let az = ((self.gimbal - 24.0).min(80.0) - back).to_radians();
        let side = if self.right { 1.0 } else { -1.0 };
        scene::landmark(own[0] + side * d * az.sin(), own[1] + d * az.cos())
    }
}

/// Smallest and largest height of an image, pixels.
pub const ROWS: (usize, usize) = (240, 1000);
/// Azimuth columns and range rows of the beam-sharpened map.
pub const DBS_COLS: usize = 1200;
pub const DBS_ROWS: usize = 480;
/// Half of the sector of the beam-sharpened map, radians.
pub const DBS_HALF: f64 = PI / 3.0;

/// Where the pixels of an image are, and the numbers that the window shows.
#[derive(Clone, Debug)]
pub struct Plan {
    pub kind: Type,
    pub res: f64,
    /// Resolution along the image. Near the flight path it is coarser than `res`, the one in range.
    pub across: f64,
    /// Pixel size on the ground, metres. For the beam-sharpened map: the size of a range row.
    pub px: f64,
    pub rows: usize,
    pub looks: usize,
    pub right: bool,
    /// Middle and half of the azimuth of a sector, radians.
    pub mid: f64,
    pub half: f64,
    /// Strip: the aircraft at column 0. Spotlight: the middle of the image. DBS1 and DBS2: the
    /// aircraft at the start of the sweep.
    pub origin: (f64, f64),
    /// Unit vector on the ground from the radar to the image.
    pub look: (f64, f64),
    /// Ground distance (strip) or slant range (beam sharpening) of the near edge.
    pub near: f64,
    /// Length of the synthetic aperture, metres, and its time, seconds.
    pub aperture: f64,
    pub time: f64,
    /// Doppler band or PRF, Hz.
    pub band: f64,
    /// The setup asks for more than the antenna or the aperture time can give.
    pub limited: bool,
}

impl Plan {
    /// The direction on the ground in which the columns go.
    pub fn along(&self) -> (f64, f64) {
        let (x, y) = self.look;
        if self.right { (-y, x) } else { (y, -x) }
    }
    /// World position of a pixel. `own`: the aircraft, for the beam-sharpened map only.
    pub fn world(&self, col: f64, row: f64, own: [f64; 3]) -> (f64, f64) {
        if self.kind.sector() {
            let az = self.mid + (col / DBS_COLS as f64 * 2.0 - 1.0) * self.half;
            let own = self.from(own);
            let r = self.near + row * self.px;
            let d = (r * r - own[2] * own[2]).max(0.0).sqrt();
            return (own[0] + d * az.sin(), own[1] + d * az.cos());
        }
        let far = if self.right { row } else { self.rows as f64 - row } * self.px;
        let (d, c) = if self.kind == Type::Strip { (self.near + far, col) } else { (far - self.rows as f64 * self.px / 2.0, col - self.rows as f64 / 2.0) };
        let a = self.along();
        (self.origin.0 + self.look.0 * d + a.0 * c * self.px, self.origin.1 + self.look.1 * d + a.1 * c * self.px)
    }
    /// The place from which the angles and the ranges of a sector are.
    pub fn from(&self, own: [f64; 3]) -> [f64; 3] {
        if self.kind.patch() { [self.origin.0, self.origin.1, own[2]] } else { own }
    }
    /// The opposite of `world`, for a sector.
    fn polar(&self, x: f64, y: f64, own: [f64; 3]) -> (f64, f64) {
        let own = self.from(own);
        let (x, y) = (x - own[0], y - own[1]);
        let r = (x * x + y * y + own[2] * own[2]).sqrt();
        ((wrap(x.atan2(y) - self.mid) / self.half + 1.0) / 2.0 * DBS_COLS as f64, (r - self.near) / self.px)
    }
    /// The opposite of `world`, for a strip or a spotlight image.
    pub fn pixel(&self, x: f64, y: f64) -> (f64, f64) {
        let (dx, dy) = (x - self.origin.0, y - self.origin.1);
        let a = self.along();
        let (d, c) = (dx * self.look.0 + dy * self.look.1, (dx * a.0 + dy * a.1) / self.px);
        let far = if self.kind == Type::Strip { d - self.near } else { d + self.rows as f64 * self.px / 2.0 } / self.px;
        (if self.kind == Type::Strip { c } else { c + self.rows as f64 / 2.0 }, if self.right { far } else { self.rows as f64 - far })
    }
}

/// An object that moves: where the image shows it, and where it is.
#[derive(Clone, Copy, Debug)]
pub struct Mark {
    pub image: (f64, f64),
    pub real: (f64, f64),
    pub speed: f64,
    pub kind: Kind,
}

/// The output of the processor.
#[derive(Clone, Debug)]
pub enum Out {
    /// A new image starts.
    Start(Arc<Plan>),
    /// One column, dB (sigma zero).
    Column(usize, Vec<f32>),
    /// A full spotlight image, column after column, and the part of the aperture in it.
    Image(Arc<Vec<f32>>, f32),
    /// The same for the part in fine detail, with its own plan.
    Detail(Arc<Plan>, Arc<Vec<f32>>, f32),
    Mark(Mark),
    Movers(Arc<Found>),
    /// A spotlight image shows this mover in focus at this place.
    Focus(u32, (f64, f64)),
}

const WORKERS: usize = 6;

/// Work on equal parts of `v` at the same time. `f` gets the index of the first piece.
pub(crate) fn share<T: Send>(v: &mut [T], piece: usize, f: impl Fn(usize, &mut [T]) + Sync) {
    let n = v.len() / piece;
    let each = n.div_ceil(WORKERS).max(1);
    std::thread::scope(|s| {
        for (k, part) in v.chunks_mut(each * piece).enumerate() {
            let f = &f;
            s.spawn(move || f(k * each, part));
        }
    });
}

fn hamming(x: f64) -> f64 {
    if x.abs() < 0.5 { 0.54 + 0.46 * (TAU * x).cos() } else { 0.0 }
}

fn sinc(x: f64) -> f64 {
    if x.abs() < 1e-9 { 1.0 } else { (PI * x).sin() / (PI * x) }
}

/// The Hamming window makes a line 1.3 times as wide as the band alone.
const WIDE: f64 = 1.3;

/// Slant-range sampling and the shape of the pulse after compression.
#[derive(Clone)]
struct Gates {
    r0: f64,
    dr: f64,
    n: usize,
    /// Pulse shape on half gates.
    fir: Vec<f32>,
    res: f64,
    scale: f64,
}

impl Gates {
    fn new(near: f64, far: f64, res: f64, cos: f64) -> Self {
        let dr = 0.7 * res;
        let half = dr / 2.0;
        let taps = (1.7 * res / half) as i32;
        let shape: Vec<f64> = (-taps..=taps).map(|i| Self::shape(f64::from(i) * half, res)).collect();
        // The power of ground with a sigma zero of 1 is then 1 for each metre of azimuth.
        let scale = (cos / half / shape.iter().map(|v| v * v).sum::<f64>()).sqrt();
        let r0 = near - 6.0 * dr;
        Self { r0, dr, n: ((far - r0) / dr) as usize + 7, fir: shape.iter().map(|v| (v * scale) as f32).collect(), res, scale }
    }
    fn shape(r: f64, res: f64) -> f64 {
        sinc(r * WIDE / res) * hamming(r / (3.6 * res)).max(0.0)
    }
    fn pos(&self, r: f64) -> f64 {
        (r - self.r0) / self.dr
    }
    /// Add an echo at the slant range `r` to the gates of one pulse.
    fn add(&self, out: impl Fn(usize) -> usize, buf: &mut [C32], r: f64, a: C32) {
        let k = self.pos(r);
        let reach = 1.7 * self.res / self.dr;
        for i in (k - reach).ceil().max(0.0) as usize..=((k + reach).floor().max(-1.0) as isize).min(self.n as isize - 1).max(0) as usize {
            let s = Self::shape((i as f64 - k) * self.dr, self.res) * self.scale;
            if (i as f64 - k).abs() <= reach {
                buf[out(i)] += a * s as f32;
            }
        }
    }
}

/// A straight look over the ground from one place of the radar.
struct Ray {
    /// Identity of the ground line: the same line always has the same speckle.
    id: u64,
    from: (f64, f64),
    dir: (f64, f64),
    /// Width of the line, metres.
    width: f64,
}

/// Echo amplitude of `out.len() / gates` near ground lines in each gate, with shadows and
/// layover. The lines have the same heights and materials, and each has its own speckle.
fn cast(ray: &Ray, alt: f64, ground: (f64, f64), g: &Gates, noise: &[C32], out: &mut [C32]) {
    let half = g.dr / 2.0;
    let nh = 2 * g.n;
    let pad = g.fir.len() / 2;
    let lines = out.len() / g.n;
    let long = nh + 2 * pad;
    let mut fine = vec![C32::default(); long * lines];
    let step = half / 0.97;
    let mut rng = Rng::new(ray.id ^ 0x5bd1_e995);
    let mut put = |r0: f64, r1: f64, power: f64, rng: &mut Rng| {
        // A wall covers more than one gate.
        let n = ((r1 - r0).abs() / half).ceil().clamp(1.0, 200.0);
        let a = (power / n).sqrt() as f32;
        for i in 0..n as usize {
            let r = r0 + (r1 - r0) * (i as f64 + 0.5) / n;
            let k = ((r - g.r0) / half).round();
            if k >= -(pad as f64) && k < (nh + pad) as f64 {
                for l in 0..lines {
                    fine[l * long + (k + pad as f64) as usize] += noise[(rng.u64() >> 50) as usize] * a;
                }
            }
        }
    };
    let mut d = ground.0;
    let mut low = f64::INFINITY;
    let mut last: Option<(f64, f64, bool)> = None;
    while d < ground.1 {
        let s = scene::at(ray.from.0 + ray.dir.0 * d, ray.from.1 + ray.dir.1 * d);
        let (h, down) = (f64::from(s.h), alt + d * d / (2.0 * RE));
        let high = down - h;
        let r = d.hypot(high);
        // The depression angle must become smaller with each step, or the place is in shadow.
        let visible = high / d < low;
        if visible {
            low = high / d;
        }
        if let Some((h0, r0, seen)) = last
            && visible
        {
            let up = h - h0;
            let facing = (up * d + step * high) / r;
            if facing > 0.0 {
                let wall = up > 2.0 && s.shine > 0.0;
                let gamma = if wall { 0.3 } else { f64::from(s.gamma) };
                put(r0, r, gamma * facing * ray.width, &mut rng);
                if wall && seen {
                    // The wall and the ground before it make a corner.
                    put(r0, r0, f64::from(s.shine) * up * ray.width, &mut rng);
                }
            }
        }
        last = Some((h, r, visible));
        d += step;
    }
    for (out, fine) in out.chunks_mut(g.n).zip(fine.chunks(long)) {
        for (i, o) in out.iter_mut().enumerate() {
            *o = g.fir.iter().zip(&fine[2 * i..]).map(|(k, v)| v * *k).sum();
        }
    }
}

/// Noise power that has the same strength as an echo of one square metre after a time `t` at
/// the range `r`.
pub(crate) fn noise_m2(hw: &Hardware, alt: f64, r: f64, t: f64) -> f64 {
    const DUTY: f64 = 0.1;
    r.powi(4) / (hw.snr1(DUTY * t) * hw.air(alt, 0.0, r))
}

struct Strip {
    plan: Arc<Plan>,
    g: Gates,
    alt: f64,
    /// Distance between two pulses, metres.
    dx: f64,
    /// Doppler band in the image, cycles for each metre of flight.
    band: f64,
    y0: f64,
    /// Pulses that the aircraft has sent.
    now: i64,
    /// Ground lines, and pulses with samples: index of the first one, and the data.
    lines: (i64, VecDeque<Vec<C32>>),
    raw: (i64, VecDeque<Vec<C32>>),
    /// The difference of two halves of the antenna, for the same pulses. Empty without GMTI.
    diff: VecDeque<Arc<Vec<C32>>>,
    lag: f64,
    /// The movers before this pulse are in focus, and the thread that works on the next ones.
    fixed: i64,
    task: Option<(i64, std::thread::JoinHandle<focus::Strip>)>,
    /// Movers in focus: place in the image without a correction, and speed. And their numbers.
    done: Vec<((f64, f64), f64)>,
    known: Vec<u32>,
    /// Power in the last columns, and the number of the first one.
    power: (i64, VecDeque<Vec<f32>>),
    /// Movers in focus for columns that do not exist yet: column, gate and power.
    ahead: Vec<(i64, usize, f32)>,
    view: Rows,
    next: i64,
    /// Half of the aperture at the far edge, in pulses.
    m: i64,
    hop: i64,
    /// Samples in one column of the image.
    per: i64,
    ground: (f64, f64),
}

#[derive(Clone)]
struct Spot {
    plan: Arc<Plan>,
    g: Gates,
    alt: f64,
    centre: (f64, f64),
    /// Slant range to the centre, and the cosine of the depression angle.
    rc: f64,
    cos: f64,
    dv: f64,
    /// Angle between two pulses, and the number of pulses.
    dphi: f64,
    m: usize,
    lines: Vec<C32>,
    /// Amplitude of the ground on the other side of the flight path: it has the same range and Doppler.
    mirror: f32,
    cast: usize,
    raw: Vec<C32>,
    /// Difference of two parts of the antenna that pass the same point one after the other: without
    /// the fixed ground. `lag`: phase between the two for each m/s, radians.
    diff: Vec<C32>,
    lag: f64,
    done: usize,
    shown: f64,
    /// The image is complete.
    end: Option<f64>,
    noise: f32,
    /// Distance on the ground at the middle of the aperture, the speed, and the time of that middle.
    mid: (f64, f64, f64),
    /// The focus step has started, the power of the movers in the image, and an image to send.
    tried: bool,
    moved: Vec<f32>,
    due: bool,
    /// Output that goes out together with that image, so that the image before it stays until then.
    late: Vec<Out>,
    /// The part in fine detail that this job makes.
    detail: Option<((f64, f64), f64)>,
}

/// Finest resolution of a part in fine detail, metres. The 3D models have cells of the same size.
const FINE: f64 = 0.15;

const SPOT_N: usize = 2048;
/// Lines of ground that one step prepares, and the time of a step.
const SPOT_CAST: usize = 128;
const SPOT_DT: f64 = 0.02;
/// Smallest angle between the flight path and the middle of a spotlight image, radians.
const NOSE: f64 = 0.01;

struct Wide {
    plan: Arc<Plan>,
    beam: i32,
    dir: i32,
}

struct Dbs {
    plan: Arc<Plan>,
    beam: i32,
    dir: i32,
    alt: f64,
    /// The image of a patch, column after column.
    pic: Vec<f32>,
    /// Samples of a long dwell that the radar did not give yet.
    rest: std::collections::VecDeque<C32>,
    prf: f64,
    /// The antenna turns during a dwell: the azimuth at its start and at its end, and its samples.
    turn: (f64, f64),
    all: usize,
    /// Columns of this dwell that the display does not have yet, in the order of the sweep.
    wait: std::collections::VecDeque<Out>,
}

#[derive(Default)]
enum Job {
    #[default]
    None,
    Strip(Box<Strip>),
    Spot(Box<Spot>),
    Dbs(Box<Dbs>),
    Wide(Box<Wide>),
}

type Focus = std::thread::JoinHandle<focus::Fixed>;
/// Fixed ground that stays in the difference of the channels: 35 dB below its echo.
const LEAK: f32 = 0.018;
/// Largest distance on each side to which a mover goes in a strip that is not corrected, metres.
const STRIP_SIDE: f64 = 150.0;
/// Most movers that one image puts in focus.
const MOST: usize = 32;

pub struct Sar {
    job: Job,
    key: Option<(Setup, u64, Hardware)>,
    pub out: Vec<Out>,
    table: Vec<C32>,
    planner: FftPlanner<f32>,
    rng: Rng,
    /// Part of the aperture that is complete.
    pub fill: f32,
    /// Direction of the antenna.
    pub az: f64,
    pub message: Option<&'static str>,
    pub echo: Option<Echo>,
    pub tone: Option<Tone>,
    /// Doppler and range power for the waterfall, dB, and the width of the Doppler axis, Hz.
    pub spectrum: Option<(Vec<f32>, Vec<f32>)>,
    pub span: f64,
    /// The first spotlight image for this place is complete.
    again: bool,
    /// The place of the spotlight when the user selected none: the next images stay on it.
    kept: Option<(f64, f64)>,
    /// The part in fine detail that is complete.
    fine: Option<((f64, f64), f64)>,
    pub gmti: Gmti,
    /// Time of the next GMTI dwell beside a strip or a spotlight.
    look: f64,
    /// Another thread puts the movers in focus.
    focus: Option<Focus>,
}

/// What one step of the radar needs.
struct Now<'a> {
    w: &'a World,
    hw: &'a Hardware,
    set: Setup,
}

impl Sar {
    pub fn new(seed: u64) -> Self {
        let mut rng = Rng::new(seed ^ 0xA5A5);
        Self {
            job: Job::None,
            key: None,
            out: vec![],
            table: (0..1 << 14).map(|_| rng.cn()).collect(),
            planner: FftPlanner::new(),
            rng,
            fill: 0.0,
            az: PI / 2.0,
            message: None,
            echo: None,
            tone: None,
            spectrum: None,
            span: 1000.0,
            again: false,
            kept: None,
            fine: None,
            gmti: Gmti::new(seed),
            look: 0.0,
            focus: None,
        }
    }

    pub fn stop(&mut self) {
        self.job = Job::None;
        self.key = None;
        self.again = false;
        self.kept = None;
        self.fine = None;
        self.fill = 0.0;
        self.gmti.clear();
        self.focus = None;
    }

    /// Fly and listen for about 20 ms. Returns the time that it used.
    pub fn step(&mut self, w: &World, hw: &Hardware, set: Setup) -> f64 {
        // GMTI runs beside the image: its switch does not start the image again.
        // A box for fine detail also keeps the image, and it fixes the place that the radar chose.
        // The beam of an array changes with its direction. That does not start the image again.
        let fixed = if hw.array { Hardware { bw_az: 0.0, bw_el: 0.0, gain_db: 0.0, scan_db: 0.0, ..*hw } } else { *hw };
        let mut key = (Setup { gmti: false, detail: None, ..set }, w.own[2].to_bits(), fixed);
        if let (Some((old, ..)), Some(_)) = (&self.key, set.detail) && old.spot.is_none() {
            key.0.spot = None;
        }
        if self.key != Some(key) {
            self.stop();
        }
        self.key = Some((Setup { gmti: false, detail: None, ..set }, key.1, key.2));
        // A new box: the radar scans it when the image is complete.
        if let Job::Spot(s) = &self.job
            && if s.detail.is_some() { s.detail != set.detail } else { self.again && set.detail.is_some() && self.fine != set.detail }
        {
            self.job = Job::None;
            self.focus = None;
        }
        let n = Now { w, hw, set };
        if matches!(self.job, Job::None) {
            self.begin(&n);
        }
        let dt = match std::mem::take(&mut self.job) {
            Job::None => self.quiet(0.02),
            Job::Strip(mut s) => {
                let dt = self.strip(&n, &mut s);
                self.job = Job::Strip(s);
                dt
            }
            Job::Spot(mut s) => {
                let (dt, keep) = self.spot(&n, &mut s);
                self.job = if keep { Job::Spot(s) } else { Job::None };
                dt
            }
            Job::Dbs(mut s) => {
                let dt = self.dbs(&n, &mut s);
                self.job = Job::Dbs(s);
                dt
            }
            Job::Wide(mut s) => {
                let dt = self.wide(&n, &mut s);
                self.job = Job::Wide(s);
                dt
            }
        };
        self.beside(&n);
        self.tone = Some(Tone { hz: 1000.0, level: 0.3 });
        dt
    }

    /// No echo for the time `dt`.
    fn quiet(&mut self, dt: f64) -> f64 {
        let n = (dt * 1000.0).round().max(1.0) as usize;
        self.echo = Some(Echo { iq: (0..n).map(|_| self.rng.cn() * 0.1).collect(), prf: n as f64 / dt, shift: Some(0.0), pitch: 400.0, level: false });
        dt
    }

    fn begin(&mut self, n: &Now) {
        match n.set.kind {
            Type::Strip => self.begin_strip(n),
            Type::Spot => self.begin_spot(n),
            Type::Dbs | Type::Gmti | Type::Dbs1 | Type::Dbs2 => {
                let alt = n.w.own[2];
                // GMTI cannot use the steep near ground: its Doppler changes from gate to gate.
                let kind = n.set.kind;
                let mut near = if kind == Type::Gmti { 1.45 } else { 1.08 } * alt;
                let (_, half, deep) = kind.sharp();
                let range = n.set.range * NM;
                let far = if kind.patch() { (1.0 + deep) * range } else { 1.3 * range };
                if kind.patch() {
                    near = near.max((1.0 - deep) * range);
                }
                let limit = kind.aim_limit(n.set.gimbal);
                let mid = if kind.patch() { n.set.aim.clamp(-limit, limit).to_radians() } else { 0.0 };
                let plan = Plan {
                    kind: n.set.kind,
                    res: 0.0,
                    across: 0.0,
                    rows: DBS_ROWS,
                    px: ((far - near) / DBS_ROWS as f64).max(8.0),
                    looks: 2,
                    right: true,
                    mid,
                    half,
                    origin: (n.w.own[0], n.w.own[1]),
                    look: (0.0, 1.0),
                    near,
                    aperture: 0.0,
                    time: 0.0,
                    band: 0.0,
                    limited: false,
                };
                let plan = Arc::new(plan);
                self.out.push(Out::Start(plan.clone()));
                if n.set.kind == Type::Gmti {
                    self.job = Job::Wide(Box::new(Wide { plan, beam: -((DBS_HALF / (0.8 * n.hw.bw_az)).ceil() as i32), dir: 1 }));
                    return;
                }
                self.job = Job::Dbs(Box::new(Dbs {
                    beam: -((half / (0.8 * n.hw.bw_az)).ceil() as i32),
                    dir: 1,
                    alt,
                    pic: if kind.patch() { vec![f32::NEG_INFINITY; DBS_COLS * DBS_ROWS] } else { vec![] },
                    rest: Default::default(),
                    prf: 1.0,
                    turn: (0.0, 0.0),
                    all: 0,
                    wait: Default::default(),
                    plan,
                }));
            }
        }
    }

    // ---- strip map ----

    fn begin_strip(&mut self, n: &Now) {
        let (alt, v, set) = (n.w.own[2], n.w.own_speed, n.set);
        let px = 0.8 * set.res;
        let rows = set.rows.clamp(ROWS.0, ROWS.1);
        let size = px * rows as f64;
        // The beam cannot look straight down.
        let mid = ((set.range * NM).powi(2) - alt * alt).max(0.0).sqrt().max(0.6 * alt + size / 2.0);
        let (near, far) = (mid - size / 2.0, mid + size / 2.0);
        let slant = |d: f64| d.hypot(alt + d * d / (2.0 * RE));
        let r = slant(mid);
        let cos = mid / r;
        // The band is limited by the beam, by the aperture time and by the memory.
        let most = (2.0 * n.hw.bw_az / n.hw.lambda).min(2.0 * 10.0 * v / (n.hw.lambda * slant(far)));
        let one = WIDE / set.res;
        let mut looks = set.looks;
        let sampling = |band: f64| (px * 1.2 * band).ceil().max(1.0);
        let pulses = |band: f64| n.hw.lambda * slant(far) * band / 2.0 / (px / sampling(band));
        while looks > 1 && (one * looks as f64 > most || pulses(one * looks as f64) > 3000.0) {
            looks -= 1;
        }
        let mut band = (one * looks as f64).min(most);
        while pulses(band) > 6000.0 {
            band *= 0.9;
        }
        let per = sampling(band);
        let dx = px / per;
        let m = (n.hw.lambda * slant(far) * band / 4.0 / dx).ceil() as i64 + 12;
        // Layover moves high objects to the radar, so the ground starts and ends outside.
        let ground = (near - 40.0, far + 40.0 + 60.0 * alt / mid);
        let g = Gates::new(slant(near), slant(far) + n.hw.lambda.powi(2) * band * band / 32.0 * slant(far), set.res * cos, cos);
        let per = per as i64;
        let hop = ((0.2 * v / dx) as i64).max(m / 3).max(per) / per * per;
        let side = if set.right { 1.0 } else { -1.0 };
        let len = n.hw.lambda * r * band / 2.0;
        let res = WIDE * looks as f64 / band;
        let plan = Arc::new(Plan {
            mid: 0.0,
            half: 0.0,
            kind: Type::Strip,
            res,
            across: res,
            px,
            rows,
            looks,
            right: set.right,
            origin: (n.w.own[0], n.w.own[1]),
            look: (side, 0.0),
            near,
            aperture: len,
            time: len / v,
            band: v / dx,
            limited: looks < set.looks || res > 1.05 * set.res,
        });
        let view = Rows::new(&g, rows, set.right, |row| slant(near + row * px));
        self.out.push(Out::Start(plan.clone()));
        self.az = side * PI / 2.0;
        self.job = Job::Strip(Box::new(Strip {
            plan,
            g,
            alt,
            dx,
            band,
            y0: n.w.own[1],
            now: 0,
            lines: (-m, VecDeque::new()),
            raw: (0, VecDeque::new()),
            diff: VecDeque::new(),
            lag: 2.0 * TAU * cos * 1.15 / n.hw.bw_az / 4.0 / v,
            fixed: 0,
            task: None,
            done: vec![],
            known: vec![],
            power: (0, VecDeque::new()),
            ahead: vec![],
            view,
            next: (m / per + 1) * per,
            m,
            hop,
            per,
            ground,
        }));
    }

    fn strip(&mut self, n: &Now, s: &mut Strip) -> f64 {
        let v = n.w.own_speed;
        let pulses = ((0.02 * v / s.dx).round() as i64).max(1);
        while s.raw.0 + (s.raw.1.len() as i64) < s.now + pulses {
            self.strip_raw(n, s);
        }
        // The echo of the middle gate is the sound.
        let mid = s.g.n / 2;
        let iq: Vec<C32> = (0..pulses).filter_map(|i| s.raw.1.get((s.now + i - s.raw.0) as usize).map(|p| p[mid])).collect();
        let level = iq.iter().map(|c| c.norm_sqr()).sum::<f32>() / iq.len() as f32;
        let k = 0.5 / level.max(1e-20).sqrt();
        self.echo = Some(Echo { iq: iq.iter().map(|c| c * k).collect(), prf: v / s.dx, shift: Some(0.0), pitch: 420.0, level: false });
        s.now += pulses;
        let wait = self.strip_movers(n, s);
        let margin = (STRIP_SIDE / s.dx) as i64;
        let mut late = false;
        while s.next + s.hop + s.m + if n.set.gmti { margin } else { 0 } <= s.now {
            // The samples must not have the movers in them. But the image does not wait without end.
            late = wait && s.fixed < s.next + s.hop + margin;
            if late && s.now - s.next - s.hop - s.m < margin + (2.5 * v / s.dx) as i64 {
                break;
            }
            self.strip_image(n, s);
        }
        self.fill = if s.next <= s.m + s.per { (s.now as f32 / (2 * s.m + s.hop) as f32).min(1.0) } else { 1.0 };
        self.message = if s.now < 2 * s.m + s.hop { Some("FILL THE APERTURE") } else { late.then_some("FOCUS") };
        self.strip_spectrum(s);
        self.span = v / s.dx;
        pulses as f64 * s.dx / v
    }

    /// Spectrum of the last pulses, for the waterfall.
    fn strip_spectrum(&mut self, s: &Strip) {
        let (end, n) = ((s.now - s.raw.0) as usize, 256);
        if end < n || end > s.raw.1.len() {
            return;
        }
        let f = self.planner.plan_fft_forward(n);
        let mut sum = vec![0f32; n];
        for k in 0..16 {
            let gate = (2 * k + 1) * s.g.n / 32;
            let mut b: Vec<C32> = (0..n).map(|i| s.raw.1[end - n + i][gate] * hamming((i as f64 + 0.5) / n as f64 - 0.5) as f32).collect();
            f.process(&mut b);
            for (i, c) in b.iter().enumerate() {
                sum[(i + n / 2) % n] += c.norm_sqr();
            }
        }
        let range = (0..s.g.n).map(|g| s.raw.1.range(end - 16..end).map(|p| p[g].norm_sqr()).sum::<f32>()).collect::<Vec<_>>();
        self.spectrum = Some((level(&sum), level(&range)));
    }

    /// Gate delay of a line in the Doppler domain, metres for one metre of range.
    fn walk(lambda: f64, f: f64) -> f64 {
        1.0 / (1.0 - (lambda * f / 2.0).powi(2)).sqrt() - 1.0
    }

    /// Make the samples of the next pulses.
    fn strip_raw(&mut self, n: &Now, s: &mut Strip) {
        let first = s.raw.0 + s.raw.1.len() as i64;
        let len = (s.hop + 2 * s.m) as usize;
        let nfft = len.next_power_of_two();
        let from = first - s.m;
        // New ground lines, and forget the old ones.
        while s.lines.0 < from && s.lines.1.pop_front().is_some() {
            s.lines.0 += 1;
        }
        let have = s.lines.0 + s.lines.1.len() as i64;
        // Lines that are nearer than 2.5 m share their geometry.
        let group = ((2.5 / s.dx) as i64).clamp(1, s.per) as usize;
        let count = ((from + len as i64 - have).max(0) as usize).div_ceil(group) * group;
        let gates = s.g.n;
        let mut new = vec![C32::default(); count * gates];
        let (x0, look, table) = (n.w.own[0], s.plan.look, &self.table);
        let q = &*s;
        share(&mut new, gates * group, |a, part| {
            for (i, o) in part.chunks_mut(gates * group).enumerate() {
                let line = have as f64 + ((a + i) * group) as f64 + (group - 1) as f64 / 2.0;
                let y = q.y0 + line * q.dx;
                let ray = Ray { id: (y / q.dx).round() as i64 as u64, from: (x0, y), dir: look, width: q.dx };
                cast(&ray, q.alt, q.ground, &q.g, table, o);
            }
        });
        s.lines.1.extend(new.chunks(gates).map(<[C32]>::to_vec));
        // The echo of a line is a chirp along the flight: multiply the spectra.
        let (fwd, inv) = (self.planner.plan_fft_forward(nfft), self.planner.plan_fft_inverse(nfft));
        let lambda = n.hw.lambda;
        let mut cube = vec![C32::default(); gates * nfft];
        let q = &*s;
        let gain: Vec<f32> = (0..nfft)
            .map(|k| {
                let f = q.bin(k, nfft);
                if f.abs() > 0.6 * q.band { 0.0 } else { (10f64.powf(2.0 * n.hw.pattern_db((lambda * f / 2.0).asin(), 0.0).max(-40.0) / 20.0) / nfft as f64) as f32 }
            })
            .collect();
        share(&mut cube, nfft, |a, part| {
            let mut scratch = vec![C32::default(); fwd.get_inplace_scratch_len()];
            for (i, row) in part.chunks_mut(nfft).enumerate() {
                let gate = a + i;
                for (o, l) in row.iter_mut().zip(q.lines.1.iter().take(len)) {
                    *o = l[gate];
                }
                fwd.process_with_scratch(row, &mut scratch);
                q.focus(row, gate, lambda, &gain, 1.0);
            }
        });
        s.migrate(&mut cube, nfft, lambda, -1.0);
        share(&mut cube, nfft, |_, part| {
            let mut scratch = vec![C32::default(); inv.get_inplace_scratch_len()];
            for row in part.chunks_mut(nfft) {
                inv.process_with_scratch(row, &mut scratch);
            }
        });
        // Objects that move, and other strong points, with their true distance at each pulse.
        let v = n.w.own_speed;
        let y = |i: i64| s.y0 + i as f64 * s.dx;
        let time = |i: i64| n.w.time + (y(i) - n.w.own[1]) / v;
        let reach = s.plan.aperture + 12.0 / v * (s.g.r0 + s.g.dr * gates as f64);
        let edge = [x0 + look.0 * (s.ground.0 - 60.0), x0 + look.0 * s.ground.1];
        let pts = tracks(time(first), s.hop as f64 * s.dx / v, (edge[0].min(edge[1]), edge[0].max(edge[1])), (y(first) - reach, y(first + s.hop) + reach));
        let gmti = n.set.gmti;
        // Range slope in the distance `v` in one second: the Doppler of the point.
        let chirp = s.dx * (2.0 / lambda).sqrt();
        let noise = self.strip_noise(n, s);
        for i in 0..s.hop {
            let mut p: Vec<C32> = (0..gates).map(|g| cube[g * nfft + (i + s.m) as usize] + self.rng.cn() * noise[g]).collect();
            // Fixed ground is almost equal in the two halves of the antenna.
            let mut d: Vec<C32> = if gmti { p.iter().zip(&noise).map(|(v, k)| v * LEAK + self.rng.cn() * *k * std::f32::consts::SQRT_2).collect() } else { vec![] };
            let (py, t) = (y(first + i), i as f64 * s.dx / v);
            for (q, rise) in &pts {
                let (a, b) = (q.pos[0] + q.vel[0] * t - x0, q.pos[1] + q.vel[1] * t - py);
                let e = a.abs();
                let high = s.alt + e * e / (2.0 * RE) - q.pos[2] - rise * t;
                let r = (e * e + b * b + high * high).sqrt();
                let slope = (a * q.vel[0] + b * q.vel[1]) / (r * v) - b / r;
                if (2.0 * slope / lambda).abs() > 0.6 * s.band {
                    continue;
                }
                let g = 10f64.powf(2.0 * n.hw.pattern_db(b / r, 0.0).max(-40.0) / 20.0);
                let amp = (q.rcs / r).sqrt() * chirp * g;
                let echo = C32::from_polar(amp as f32, (-2.0 * TAU * r / lambda % TAU) as f32);
                s.g.add(|k| k, &mut p, r, echo);
                if gmti {
                    let away = (a * q.vel[0] + b * q.vel[1]) / e.hypot(b);
                    s.g.add(|k| k, &mut d, r, echo * (focus::differ(s.lag, away) + LEAK));
                }
            }
            s.raw.1.push_back(p);
            s.diff.push_back(Arc::new(d));
        }
        while s.raw.0 < s.next - s.m - 2 * s.per && s.raw.0 < s.now - 300 {
            s.raw.1.pop_front();
            s.diff.pop_front();
            s.raw.0 += 1;
        }
    }

    /// Noise amplitude of a sample in each gate, in the unit of the echoes.
    fn strip_noise(&self, n: &Now, s: &Strip) -> Vec<f32> {
        let mid = s.g.r0 + s.g.dr * s.g.n as f64 / 2.0;
        let down = |r: f64| ((s.alt + r * r / (2.0 * RE)) / r).min(1.0).asin();
        (0..s.g.n)
            .map(|k| {
                let r = s.g.r0 + s.g.dr * k as f64;
                let t = n.hw.lambda * r * s.band / 2.0 / n.w.own_speed;
                let beam = 10f64.powf(2.0 * n.hw.pattern_db(0.0, down(r) - down(mid)) / 10.0);
                (noise_m2(n.hw, s.alt, r, t) / beam * s.dx * s.band * s.g.scale.powi(2)).sqrt() as f32
            })
            .collect()
    }

    /// Form the next columns of the image from the samples.
    fn strip_image(&mut self, n: &Now, s: &mut Strip) {
        let len = (s.hop + 2 * s.m) as usize;
        let nfft = len.next_power_of_two();
        let from = (s.next - s.m - s.raw.0) as usize;
        let gates = s.g.n;
        let lambda = n.hw.lambda;
        let (fwd, inv) = (self.planner.plan_fft_forward(nfft), self.planner.plan_fft_inverse(nfft));
        let mut cube = vec![C32::default(); gates * nfft];
        let q = &*s;
        share(&mut cube, nfft, |a, part| {
            let mut scratch = vec![C32::default(); fwd.get_inplace_scratch_len()];
            for (i, row) in part.chunks_mut(nfft).enumerate() {
                for (o, p) in row.iter_mut().zip(q.raw.1.range(from..from + len)) {
                    *o = p[a + i];
                }
                fwd.process_with_scratch(row, &mut scratch);
            }
        });
        s.migrate(&mut cube, nfft, lambda, 1.0);
        let looks = s.plan.looks;
        let each = s.band / looks as f64;
        let windows: Vec<Vec<f32>> = (0..looks)
            .map(|l| {
                let mid = (l as f64 + 0.5) * each - s.band / 2.0;
                let w: Vec<f64> = (0..nfft).map(|k| hamming((s.bin(k, nfft) - mid) / each)).collect();
                // Ground with a sigma zero of 1 gives a power of 1. Two times 1/n: the inverse FFT.
                let e = w.iter().map(|v| v * v).sum::<f64>() / nfft as f64 * s.dx;
                w.iter().map(|v| (v / e.sqrt() / nfft as f64) as f32).collect()
            })
            .collect();
        let cols = (s.hop / s.per) as usize;
        let mut power = vec![0f32; gates * cols];
        let q = &*s;
        let data = &cube;
        share(&mut power, cols, |a, part| {
            let mut scratch = vec![C32::default(); inv.get_inplace_scratch_len()];
            let mut b = vec![C32::default(); nfft];
            for (i, out) in part.chunks_mut(cols).enumerate() {
                for w in &windows {
                    b.copy_from_slice(&data[(a + i) * nfft..(a + i + 1) * nfft]);
                    q.focus(&mut b, a + i, lambda, w, -1.0);
                    inv.process_with_scratch(&mut b, &mut scratch);
                    let per = q.per as usize;
                    for (o, c) in out.iter_mut().zip(b[q.m as usize..].chunks(per)) {
                        *o += c.iter().map(|v| v.norm_sqr()).sum::<f32>() / (per * looks) as f32;
                    }
                }
            }
        });
        for c in 0..cols {
            let index = s.next / s.per + c as i64;
            let mut col: Vec<f32> = (0..gates).map(|g| power[g * cols + c]).collect();
            s.ahead.retain(|(i, g, v)| {
                if *i == index {
                    col[*g] += v;
                }
                *i > index
            });
            self.out.push(Out::Column(index as usize, s.view.read(|g| col[g])));
            if s.power.1.is_empty() {
                s.power.0 = index;
            }
            s.power.1.push_back(col);
        }
        // The true place of a mover can be in an old column.
        let far = if n.set.gmti { (1.3 * n.hw.bw_az * (s.g.r0 + s.g.dr * gates as f64) / s.plan.px) as usize } else { 0 };
        while s.power.1.len() > far {
            s.power.1.pop_front();
            s.power.0 += 1;
        }
        self.strip_marks(n, s);
        s.next += s.hop;
    }

    /// Take the movers out of the samples before the image uses them, and put them at their true
    /// places, in columns that are complete or in later ones. Another thread puts them in focus.
    /// Returns true if the image must wait for it.
    fn strip_movers(&mut self, n: &Now, s: &mut Strip) -> bool {
        if !n.set.gmti {
            // Pulses without the difference of the channels.
            s.task = None;
            s.fixed = s.raw.0 + s.raw.1.len() as i64 + s.m;
            return false;
        }
        if let Some((to, task)) = s.task.take() {
            if !task.is_finished() {
                s.task = Some((to, task));
                return true;
            }
            s.fixed = to;
            if let Ok(f) = task.join() {
                self.strip_moved(s, f);
            }
        }
        let to = s.now - s.m;
        if to <= s.fixed {
            return true;
        }
        let from = s.fixed - (STRIP_SIDE / s.dx) as i64;
        let (v, own, lambda) = (n.w.own_speed, n.w.own, n.hw.lambda);
        let y = s.y0 + s.now as f64 * s.dx;
        let mut list: Vec<Pass> = vec![];
        for m in self.gmti.movers.iter().filter(|m| m.n >= 2 && !s.known.contains(&m.id)) {
            let at = |t: f64| (m.pos.0 + m.away * m.az.sin() * (t - m.last), m.pos.1 + m.away * m.az.cos() * (t - m.last));
            // The time at which the Doppler of the mover is zero.
            let mut t = m.last;
            let (mut d, mut ahead) = (0.0, 0.0);
            for _ in 0..6 {
                let q = at(t);
                d = (q.0 - own[0]).abs();
                ahead = m.away * d / v;
                t = n.w.time + (q.1 - ahead - y) / v;
            }
            let pulse = s.now + ((t - n.w.time) * v / s.dx).round() as i64;
            let q = at(t);
            let high = s.alt + d * d / (2.0 * RE) - f64::from(scene::at(q.0, q.1).h);
            let r = (d * d + ahead * ahead + high * high).sqrt();
            let half = focus::Part::half(lambda, s.band, s.dx, r);
            let ready = pulse - half >= s.raw.0 && s.diff.get((pulse - half - s.raw.0).max(0) as usize).is_some_and(|d| !d.is_empty());
            if (from..to).contains(&pulse) && ready {
                list.push(Pass { id: m.id, pulse, r, d, ahead, away: m.away, sigma: m.sigma });
            }
        }
        if list.is_empty() {
            s.fixed = to;
            return true;
        }
        list.truncate(MOST);
        let part = focus::Part {
            lambda,
            g: s.g.clone(),
            dx: s.dx,
            px: s.plan.px,
            band: s.band,
            y0: s.y0,
            x0: own[0],
            look: s.plan.look,
            alt: s.alt,
            v,
            res: s.plan.res,
            lag: s.lag,
            first: s.raw.0,
            diff: s.diff.iter().take((s.now - s.raw.0) as usize).cloned().collect(),
            done: s.done.clone(),
        };
        s.task = Some((to, std::thread::spawn(move || focus::strip(part, &list))));
        true
    }

    /// Use the movers in focus: correct the samples and the columns.
    fn strip_moved(&mut self, s: &mut Strip, f: focus::Strip) {
        let mut again = std::collections::BTreeSet::new();
        for m in &f.moved {
            for (i, (e, p)) in m.echo.chunks(m.gates).zip(m.part.chunks(m.gates)).enumerate() {
                let k = m.pulse + i as i64 - s.raw.0;
                if k < 0 || k >= s.raw.1.len() as i64 {
                    continue;
                }
                let k = k as usize;
                let (a, b) = (m.gate, m.gate + m.gates);
                s.raw.1[k][a..b].iter_mut().zip(e).for_each(|(v, e)| *v -= e);
                Arc::make_mut(&mut s.diff[k])[a..b].iter_mut().zip(p).for_each(|(v, e)| *v -= e);
            }
            for (c, g, v) in &m.power {
                if *c >= s.next / s.per {
                    s.ahead.push((*c, *g, *v));
                } else if let Some(col) = s.power.1.get_mut((c - s.power.0).max(0) as usize).filter(|_| *c >= s.power.0) {
                    col[*g] += v;
                    again.insert(*c);
                }
            }
        }
        for c in again {
            let col = &s.power.1[(c - s.power.0) as usize];
            self.out.push(Out::Column(c as usize, s.view.read(|g| col[g])));
        }
        s.done.extend(f.done);
        for (id, at) in f.at {
            s.known.push(id);
            self.out.push(Out::Focus(id, at));
        }
    }

    /// Objects that move and that the new columns show.
    fn strip_marks(&mut self, n: &Now, s: &Strip) {
        let v = n.w.own_speed;
        let (a, b) = (s.y0 + s.next as f64 * s.dx, s.y0 + (s.next + s.hop) as f64 * s.dx);
        let t = n.w.time + ((a + b) / 2.0 - n.w.own[1]) / v;
        let x0 = n.w.own[0];
        let edge = [x0 + s.plan.look.0 * s.plan.near, x0 + s.plan.look.0 * (s.plan.near + s.plan.rows as f64 * s.plan.px)];
        let far = 10.0 / v * edge[0].abs().max(edge[1].abs());
        for p in scene::points(t, (edge[0].min(edge[1]), edge[0].max(edge[1])), (a - far, b + far)) {
            let d = (p.pos[0] - x0).abs();
            let r = d.hypot(s.alt);
            let away = p.vel[0] * (p.pos[0] - x0) / r;
            // The pulse at which the Doppler is zero is the place in the image.
            let y = p.pos[1] - away * r / v;
            let speed = p.vel[0].hypot(p.vel[1]);
            if p.lead && speed > 0.5 && y >= a && y < b && (away * r / v).abs() < 1.1 * n.hw.bw_az * r {
                self.out.push(Out::Mark(Mark { image: (p.pos[0], y), real: (p.pos[0], p.pos[1]), speed, kind: p.kind }));
            }
        }
    }

    // ---- spotlight ----

    fn begin_spot(&mut self, n: &Now) {
        let (mut own, v, mut set) = (n.w.own, n.w.own_speed, n.set);
        // The image stays as it is while the box is there: a new image would have another direction.
        let detail = set.detail.filter(|_| self.again);
        if let Some((at, side)) = detail {
            let res = (side / 0.8 / ROWS.1 as f64).max(FINE);
            (set.spot, set.res, set.gmti) = (Some(at), res, false);
            set.rows = (side / 0.8 / res) as usize;
        }
        // The aperture starts when the antenna has turned and the ground is ready.
        own[1] += v * SPOT_DT * (SPOT_N / SPOT_CAST) as f64;
        // With no selected place, the radar stays on the place of its first image.
        let free = set.spot.is_none();
        let old = free && self.kept.is_some();
        let mut centre = set.spot.or(self.kept).unwrap_or_else(|| set.landmark(own, 0.0));
        if free && self.kept.is_none() {
            self.kept = Some(centre);
        }
        let (dx, dy) = (centre.0 - own[0], centre.1 - own[1]);
        let right = dx >= 0.0;
        // Directly ahead no angle changes, and directly below there is no range on the ground. Then the
        // middle of the image is a small distance to the side.
        let (d, least) = (dx.hypot(dy), 0.2 * own[2]);
        let most = if d < least { PI / 2.0 } else { PI };
        let az = if right { 1.0 } else { -1.0 } * dx.abs().atan2(dy).clamp(NOSE, most);
        let d = d.max(least);
        let (dx, dy) = (d * az.sin(), d * az.cos());
        centre = (own[0] + dx, own[1] + dy);
        let a = az.abs();
        let (turn0, limit0) = {
            let cos = d / d.hypot(own[2] + d * d / (2.0 * RE));
            (WIDE / set.res * n.hw.lambda / 2.0 / cos, (set.gimbal.to_radians().cos() / cos).clamp(-1.0, 1.0).acos())
        };
        if old && (a > PI - 0.45 || a + (turn0 / 2.0).min(0.05) > limit0) {
            // The antenna cannot see the place now: the radar goes to the next one, with a new image.
            (self.kept, self.again, self.fine) = (None, false, None);
            return;
        }
        self.az = az;
        if a > PI - 0.45 {
            self.message = Some("THE PLACE IS BEHIND: SELECT ANOTHER ONE");
            self.fill = 0.0;
            self.job = Job::None;
            return;
        }
        let rc = d.hypot(own[2] + d * d / (2.0 * RE));
        let cos = d / rc;
        let turn = |res: f64| WIDE / res * n.hw.lambda / 2.0 / cos;
        // The antenna must see the place during the full aperture. The depression angle counts too.
        let limit = (set.gimbal.to_radians().cos() / cos).clamp(-1.0, 1.0).acos();
        if a + (turn(set.res) / 2.0).min(0.05) > limit {
            self.message = Some("GIMBAL LIMIT: SELECT ANOTHER PLACE");
            self.fill = 0.0;
            self.job = Job::None;
            return;
        }
        let time = |res: f64| {
            // Fly until the angle has changed by this much.
            let end = (a + turn(res)).min(PI - 0.05);
            (dy - dx.abs() / end.tan()) / v
        };
        // Near the flight path the angle changes slowly. The radar then divides the beam by Doppler, as in
        // beam sharpening, with a long aperture. The range stays finer than the angle.
        let ahead = a < 0.3;
        // The bandwidth of the pulse is 1 GHz at most.
        let sharp = set.res.max(0.15 / cos);
        let mut across = sharp;
        // A box for fine detail always gets the finest image that the flight path permits: the radar looks at
        // it for as long as that needs, to one minute.
        let most = if detail.is_some() { 60.0 } else if ahead { 20.0 } else { 14.0 };
        while time(across) > most || a + turn(across) > limit.min(PI - 0.2) || turn(across) > 1.0 {
            across *= 1.1;
        }
        let res = if ahead { sharp.max(across / 4.0) } else { across };
        let t = time(across);
        let middle = own[1] + v * t / 2.0;
        let l = (dx / dx.hypot(centre.1 - middle), (centre.1 - middle) / dx.hypot(centre.1 - middle));
        let px = 0.8 * res;
        let dv = px / 2.0;
        let dphi = n.hw.lambda / (2.0 * cos * dv * SPOT_N as f64);
        // The image stops before the ground directly below.
        let rows = if detail.is_some() { ((set.rows as f64 * set.res / res) as usize).clamp(64, ROWS.1) } else { set.rows.clamp(ROWS.0, ROWS.1) }.min(((1.6 * d / px) as usize).max(64));
        let size = px * rows as f64;
        let slant = |d: f64| d.hypot(own[2] + d * d / (2.0 * RE));
        let g = Gates::new(slant(d - size / 2.0), slant(d + size / 2.0), res * cos, cos);
        let m = (turn(across) / dphi) as usize;
        // The beam also sees the other side of the flight path when it is wide enough.
        let mirror = 2.0 * n.hw.pattern_db(2.0 * l.0.abs().asin(), 0.0);
        let mirror = if l.1 > 0.0 && mirror > -35.0 { 10f64.powf(mirror / 20.0) as f32 } else { 0.0 };
        let noise = (noise_m2(n.hw, own[2], rc, t) * m as f64).sqrt() * g.scale;
        let plan = Arc::new(Plan {
            mid: 0.0,
            half: 0.0,
            kind: Type::Spot,
            res,
            across,
            px,
            rows,
            looks: 1,
            right,
            origin: centre,
            look: l,
            near: d,
            aperture: v * t,
            time: t,
            band: m as f64 / t,
            limited: across > 1.02 * set.res,
        });
        if !self.again && detail.is_none() {
            self.out.push(Out::Start(plan.clone()));
        }
        let (g_n, cells) = (g.n, g.n * SPOT_N);
        self.job = Job::Spot(Box::new(Spot {
            plan,
            g,
            alt: own[2],
            centre,
            rc,
            cos,
            dv,
            dphi,
            m,
            lines: vec![C32::default(); cells],
            mirror,
            cast: 0,
            raw: vec![],
            diff: vec![],
            // The parts are half of the antenna, so their phase centres are a quarter apart.
            lag: 2.0 * TAU * cos * 1.15 / n.hw.bw_az / 4.0 / v,
            done: 0,
            shown: 0.0,
            end: None,
            noise: noise as f32,
            mid: (dx.hypot(centre.1 - middle), v, 0.0),
            tried: false,
            moved: vec![0.0; g_n * rows],
            due: false,
            late: vec![],
            detail,
        }));
    }

    fn spot(&mut self, n: &Now, s: &mut Spot) -> (f64, bool) {
        const DT: f64 = SPOT_DT;
        let (own, gates) = (n.w.own, s.g.n);
        self.az = (s.centre.0 - own[0]).atan2(s.centre.1 - own[1]);
        if let Some(t) = s.end {
            // Look at the complete image for a moment, and then make it again.
            // First the movers, and then the image.
            let last = n.w.time >= t + 1.5 && (s.detail.is_none() || s.detail != n.set.detail);
            let busy = n.set.gmti && s.detail.is_none() && self.focus_movers(n.hw.lambda, s);
            self.message = busy.then_some("FOCUS");
            if !busy && std::mem::take(&mut s.due) {
                self.out.append(&mut s.late);
                self.spot_image(s);
            }
            return (self.quiet(DT), busy || !last);
        }
        let along = s.plan.along();
        if s.cast < SPOT_N {
            // Prepare the ground while the antenna turns.
            let first = s.cast;
            let count = SPOT_CAST.min(SPOT_N - first);
            let half = s.plan.rows as f64 * s.plan.px / 2.0;
            let (d, look, table) = (s.plan.near, s.plan.look, &self.table);
            let mut lines = std::mem::take(&mut s.lines);
            let q = &*s;
            share(&mut lines[first * gates..(first + count) * gates], 2 * gates, |a, part| {
                for (i, o) in part.chunks_mut(2 * gates).enumerate() {
                    let j = first + 2 * (a + i);
                    let v = (j as f64 + 0.5 - SPOT_N as f64 / 2.0) * q.dv;
                    let from = (q.centre.0 - look.0 * d + along.0 * v, q.centre.1 - look.1 * d + along.1 * v);
                    let id = (j as u64) ^ (q.centre.0.to_bits() ^ q.centre.1.to_bits().rotate_left(17));
                    let ray = Ray { id, from, dir: look, width: q.dv };
                    let ground = ((d - half - 30.0).max(100.0), d + half + 30.0 + 60.0 * q.alt / d);
                    cast(&ray, q.alt, ground, &q.g, table, o);
                    if q.mirror > 0.0 {
                        let ray = Ray { id: !id, from: (2.0 * own[0] - from.0, from.1), dir: (-look.0, look.1), width: q.dv };
                        let mut other = vec![C32::default(); o.len()];
                        cast(&ray, q.alt, ground, &q.g, table, &mut other);
                        o.iter_mut().zip(other).for_each(|(a, b)| *a += b * q.mirror);
                    }
                }
            });
            s.lines = lines;
            s.cast += count;
            if s.cast == SPOT_N {
                // Pulse p sees line j with the phase j p / N: one FFT makes all pulses.
                let f = self.planner.plan_fft_forward(SPOT_N);
                let mut raw = vec![C32::default(); gates * SPOT_N];
                let lines = &s.lines;
                share(&mut raw, SPOT_N, |a, part| {
                    let mut scratch = vec![C32::default(); f.get_inplace_scratch_len()];
                    for (i, row) in part.chunks_mut(SPOT_N).enumerate() {
                        for (j, o) in row.iter_mut().enumerate() {
                            *o = lines[((j + SPOT_N / 2) % SPOT_N) * gates + a + i];
                        }
                        f.process_with_scratch(row, &mut scratch);
                    }
                });
                s.diff = raw.iter().map(|v| v * LEAK).collect();
                s.raw = raw;
                s.lines = vec![];
            }
            self.message = Some("SLEW");
            return (self.quiet(DT), true);
        }
        // The pulses until now. The place turns below the radar.
        let phi = |t: f64| {
            let (x, y) = (s.centre.0 - own[0], s.centre.1 - own[1] - n.w.own_speed * t);
            (x * along.0 + y * along.1) / x.hypot(y)
        };
        let half = s.m as f64 / 2.0;
        // The angle changes from plus to minus.
        let to = ((half - phi(DT) / s.dphi).ceil().max(0.0) as usize).min(s.m);
        let lambda = n.hw.lambda;
        let size = s.plan.rows as f64 * s.plan.px;
        let area = |c: f64| (c - 0.8 * size, c + 0.8 * size);
        let from = s.done;
        let sight = (phi(0.0), phi(DT));
        let mut iq = vec![];
        if to > from {
            // The motion in this step goes from one true place to the next, also over hills and bends.
            // A jump between two steps would give copies of the object.
            let pts = tracks(n.w.time, DT, area(s.centre.0), area(s.centre.1));
            for p in from..to {
                let ph = (half - p as f64) * s.dphi;
                // The time at which the line of sight has this angle.
                let t = ((sight.0 - ph) / (sight.0 - sight.1)) * DT;
                let at = s.column(p);
                let column = |g: usize| g * SPOT_N + at;
                for g in 0..gates {
                    let noise = self.rng.cn() * s.noise;
                    s.raw[column(g)] += noise;
                    s.diff[column(g)] += noise + self.rng.cn() * s.noise;
                }
                for (q, rise) in &pts {
                    let (a, b) = (q.pos[0] + q.vel[0] * t - s.centre.0, q.pos[1] + q.vel[1] * t - s.centre.1);
                    let (u, v) = (a * s.plan.look.0 + b * s.plan.look.1, a * along.0 + b * along.1);
                    if v.abs() > 0.49 * SPOT_N as f64 * s.dv {
                        continue;
                    }
                    let dr = u * s.cos - (q.pos[2] + rise * t) * s.alt / s.rc;
                    let phase = -2.0 * TAU / lambda * (dr + s.cos * v * ph);
                    let echo = C32::from_polar(q.rcs.sqrt() as f32, (phase % TAU) as f32);
                    s.g.add(column, &mut s.raw, s.rc + dr, echo);
                    let away = q.vel[0] * s.plan.look.0 + q.vel[1] * s.plan.look.1 + ph * (q.vel[0] * along.0 + q.vel[1] * along.1);
                    let part = focus::differ(s.lag, away) + LEAK;
                    s.g.add(column, &mut s.diff, s.rc + dr, echo * part);
                }
                iq.push(s.raw[column(gates / 2)]);
            }
            s.done = to;
        }
        self.fill = s.done as f32 / s.m as f32;
        self.message = if s.detail.is_some() { Some("FINE DETAIL") } else { (s.mirror > 0.1).then_some("LEFT AND RIGHT OVERLAP") };
        if s.done == s.m || n.w.time - s.shown > 0.24 && s.done > 8 {
            s.shown = n.w.time;
            if s.done == s.m {
                s.end = Some(n.w.time);
                s.mid.2 = n.w.time - s.plan.time / 2.0;
            }
            if s.detail.is_some() {
                // The first scan of a box shows its progress.
                if s.done == s.m || self.fine != s.detail {
                    self.spot_image(s);
                }
                if s.done == s.m {
                    self.fine = s.detail;
                }
            } else if s.done == s.m || !self.again {
                // With GMTI, a repeated image waits for the focus of the movers. The first one does not.
                s.due = s.done == s.m && n.set.gmti && self.again;
                if self.again {
                    s.late.push(Out::Start(s.plan.clone()));
                }
                if !s.due {
                    self.out.append(&mut s.late);
                    self.spot_image(s);
                }
            }
            if s.done == s.m && s.detail.is_none() {
                self.again = true;
                self.spot_marks(n, s);
            }
        }
        self.span = s.plan.band;
        if iq.len() < 2 {
            return (self.quiet(DT), true);
        }
        let level = iq.iter().map(|c| c.norm_sqr()).sum::<f32>() / iq.len() as f32;
        let k = 0.5 / level.max(1e-20).sqrt();
        self.echo = Some(Echo { prf: iq.len() as f64 / DT, iq: iq.into_iter().map(|c| c * k).collect(), shift: Some(0.0), pitch: 420.0, level: false });
        (DT, true)
    }

    fn spot_image(&mut self, s: &Spot) {
        let (gates, m, nr) = (s.g.n, s.done, s.plan.rows);
        let inv = self.planner.plan_fft_inverse(SPOT_N);
        let w: Vec<f32> = (0..m).map(|i| hamming((i as f64 + 0.5) / m as f64 - 0.5) as f32).collect();
        // Ground with a sigma zero of 1 gives a power of 1.
        let e = w.iter().map(|v| v * v).sum::<f32>() * SPOT_N as f32 * s.dv as f32;
        let mut power = vec![0f32; gates * nr];
        let mut doppler = vec![0f32; nr];
        share(&mut power, nr, |a, part| {
            let mut scratch = vec![C32::default(); inv.get_inplace_scratch_len()];
            let mut b = vec![C32::default(); SPOT_N];
            for (i, out) in part.chunks_mut(nr).enumerate() {
                b.fill(C32::default());
                for (p, w) in w.iter().enumerate() {
                    let c = s.column(p);
                    b[c] = s.raw[(a + i) * SPOT_N + c] * w;
                }
                inv.process_with_scratch(&mut b, &mut scratch);
                for (c, o) in out.iter_mut().enumerate() {
                    // Column c is two lines wide.
                    let j = SPOT_N - nr + 2 * c;
                    *o = (b[j % SPOT_N].norm_sqr() + b[(j + 1) % SPOT_N].norm_sqr()) / 2.0 / e;
                }
            }
        });
        power.iter_mut().zip(&s.moved).for_each(|(p, m)| *p += m);
        for row in power.chunks(nr) {
            doppler.iter_mut().zip(row).for_each(|(a, b)| *a += b);
        }
        let range: Vec<f32> = power.chunks(nr).map(|r| r.iter().sum()).collect();
        self.spectrum = Some((level(&doppler), level(&range)));
        let slant = |d: f64| d.hypot(s.alt + d * d / (2.0 * RE));
        let size = s.plan.rows as f64 * s.plan.px;
        let rows = Rows::new(&s.g, s.plan.rows, s.plan.right, |row| slant(s.plan.near - size / 2.0 + row * s.plan.px));
        let mut img = Vec::with_capacity(nr * nr);
        for c in 0..nr {
            img.extend(rows.read(|g| power[g * nr + c]));
        }
        let part = m as f32 / s.m as f32;
        self.out.push(if s.detail.is_some() { Out::Detail(s.plan.clone(), Arc::new(img), part) } else { Out::Image(Arc::new(img), part) });
    }

    /// Take the movers out of the samples, focus them, and put them at their true places. Another
    /// thread does this, and the radar does not wait for it. False: the work is complete.
    fn focus_movers(&mut self, lambda: f64, s: &mut Spot) -> bool {
        if let Some(task) = self.focus.take() {
            if !task.is_finished() {
                self.focus = Some(task);
                return true;
            }
            if let Ok(f) = task.join() {
                let echo = &f.echo;
                share(&mut s.raw, SPOT_N, |a, part| part.iter_mut().zip(&echo[a * SPOT_N..]).for_each(|(v, e)| *v -= e));
                s.moved = f.moved;
                s.late.extend(f.at.into_iter().map(|(id, at)| Out::Focus(id, at)));
                s.due = true;
            }
        }
        if std::mem::replace(&mut s.tried, true) {
            return false;
        }
        let side = s.plan.rows as f64;
        let inside = |m: &&Mover| {
            let (c, r) = s.plan.pixel(m.pos.0, m.pos.1);
            m.n >= 2 && (0.0..side).contains(&c) && (0.0..side).contains(&r)
        };
        let mut movers: Vec<Mover> = self.gmti.movers.iter().filter(inside).cloned().collect();
        if movers.is_empty() {
            return false;
        }
        movers.sort_by(|a, b| b.snr_db.total_cmp(&a.snr_db));
        movers.truncate(MOST);
        // Their places in the middle of the aperture.
        let place = |m: &Mover| {
            let back = s.mid.2 - m.last;
            Want { id: m.id, at: (m.pos.0 + m.away * m.az.sin() * back, m.pos.1 + m.away * m.az.cos() * back), away: m.away, sigma: m.sigma }
        };
        let list: Vec<Want> = movers.iter().map(place).collect();
        let patch = Patch {
            lambda,
            n: SPOT_N,
            m: s.m,
            dphi: s.dphi,
            dv: s.dv,
            g: s.g.clone(),
            centre: s.centre,
            rc: s.rc,
            cos: s.cos,
            look: s.plan.look,
            along: s.plan.along(),
            d: s.mid.0,
            v: s.mid.1,
            time: s.plan.time,
            res: s.plan.res,
            lag: s.lag,
            base: 0.0,
            unit: SPOT_N as f64 * s.dv,
            strip: false,
            // The image does not need it.
            diff: std::mem::take(&mut s.diff),
        };
        let width = s.plan.rows;
        self.focus = Some(std::thread::spawn(move || focus::spot(patch, width, &list)));
        true
    }

    fn spot_marks(&mut self, n: &Now, s: &mut Spot) {
        let size = s.plan.rows as f64 * s.plan.px / 2.0;
        let area = |c: f64| (c - 1.5 * size, c + 1.5 * size);
        let along = s.plan.along();
        // Angle speed of the radar line at the middle of the aperture.
        let t = -s.plan.time / 2.0;
        let turn = -(s.m as f64) * s.dphi / s.plan.time;
        for p in scene::points(n.w.time + t, area(s.centre.0), area(s.centre.1)) {
            let speed = p.vel[0].hypot(p.vel[1]);
            if !p.lead || speed < 0.5 {
                continue;
            }
            let away = p.vel[0] * s.plan.look.0 + p.vel[1] * s.plan.look.1;
            let shift = away / turn;
            let image = (p.pos[0] + along.0 * shift, p.pos[1] + along.1 * shift);
            let (c, r) = s.plan.pixel(image.0, image.1);
            if (0.0..s.plan.rows as f64).contains(&c) && (0.0..s.plan.rows as f64).contains(&r) {
                let out = if s.due { &mut s.late } else { &mut self.out };
                out.push(Out::Mark(Mark { image, real: (p.pos[0], p.pos[1]), speed, kind: p.kind }));
            }
        }
    }

    // ---- moving targets ----

    /// Find the objects that move in the area of a strip or a spotlight image. The three
    /// channels receive the same pulses as the image, so this needs no more time.
    fn beside(&mut self, n: &Now) {
        const AGAIN: f64 = 0.5;
        if n.set.kind.sector() {
            return;
        }
        if !n.set.gmti || n.w.time < self.look {
            if !n.set.gmti && !self.gmti.movers.is_empty() {
                self.gmti.clear();
                self.out.push(Out::Movers(self.gmti.found(n.w.time)));
            }
            return;
        }
        let plan = match &self.job {
            Job::Strip(s) => s.plan.clone(),
            Job::Spot(s) => s.plan.clone(),
            _ => return,
        };
        self.look = n.w.time + AGAIN;
        let size = plan.rows as f64 * plan.px;
        let (a, b) = if plan.kind == Type::Strip { (plan.near, plan.near + size) } else { (plan.near - size / 2.0, plan.near + size / 2.0) };
        // The covariance needs ground on the two sides, so a small image gets more of it.
        let more = (1200.0 - (b - a)).max(200.0) / 2.0;
        let alt = n.w.own[2];
        let slant = |d: f64| d.hypot(alt + d * d / (2.0 * RE));
        let (near, far) = (slant((a - more).max(100.0)), slant(b + more));
        let gate = ((far - near) / 240.0).max(5.0);
        let beam = Beam { az: self.az, near, size: gate, gates: ((far - near) / gate) as usize, fan: false };
        let d = self.gmti.dwell(n.w, n.hw, beam);
        self.gmti.update(n.w.time, 0, &d, gate, AGAIN, if plan.kind == Type::Strip { 150.0 } else { 4.0 });
        self.out.push(Out::Movers(self.gmti.found(n.w.time)));
    }

    /// One beam of the wide map.
    fn wide(&mut self, n: &Now, s: &mut Wide) -> f64 {
        let hw = n.hw;
        let step = 0.8 * hw.bw_az;
        let most = (DBS_HALF / step).ceil() as i32;
        let az = (f64::from(s.beam) * step).clamp(-DBS_HALF, DBS_HALF);
        self.az = az;
        self.fill = (f64::from(s.beam * s.dir + most) / f64::from(2 * most)) as f32;
        let (near, px) = (s.plan.near, s.plan.px);
        let d = self.gmti.dwell(n.w, hw, Beam { az, near, size: px, gates: DBS_ROWS, fan: true });
        let sweep = f64::from(2 * most + 1) * d.time;
        self.gmti.update(n.w.time, s.beam, &d, px, sweep, 3.2 * sweep);
        self.out.push(Out::Movers(self.gmti.found(n.w.time)));
        // The same pulses give a coarse map of the ground: each column takes its Doppler filter.
        let col = |a: f64| (a / DBS_HALF + 1.0) / 2.0 * DBS_COLS as f64;
        let (c0, c1) = (col(az - 0.55 * step).max(0.0) as usize, (col(az + 0.55 * step).ceil().max(0.0) as usize).min(DBS_COLS));
        let angle = |c: usize| ((c as f64 + 0.5) / DBS_COLS as f64 * 2.0 - 1.0) * DBS_HALF;
        let doppler = |a: f64| 2.0 * n.w.own_speed * a.cos() / hw.lambda;
        let filter = d.prf / gmti::PULSES as f64;
        let energy: f64 = crate::dsp::window(gmti::PULSES).iter().map(|w| f64::from(w * w)).sum();
        for c in c0..c1 {
            let a = angle(c);
            // Width of the ground in one filter. At the nose it is the full beam.
            let wide = (filter / (2.0 * n.w.own_speed / hw.lambda * a.sin().abs()).max(1e-9)).min(hw.bw_az);
            let gain = 10f64.powf(hw.pattern_db(a - az, 0.0) / 10.0);
            let v = (0..DBS_ROWS).map(|g| {
                let r = near + (g as f64 + 0.5) * px;
                let sin = ((n.w.own[2] + r * r / (2.0 * RE)) / r).min(1.0);
                let dc = (1.0 - sin * sin).sqrt().max(0.05);
                let k = ((doppler(a) - doppler(az)) * dc / filter).round() as i64;
                let p: f32 = (-1..=1).map(|i| d.power[g * gmti::PULSES + (k + i).rem_euclid(gmti::PULSES as i64) as usize]).sum();
                let size = r * dc * wide * px / dc.max(0.2) * 3.0;
                db((f64::from(p) / (size * gain * energy * gmti::PULSES as f64)) as f32)
            });
            self.out.push(Out::Column(c, v.collect()));
        }
        let half = gmti::PULSES / 2;
        let line: Vec<f32> = (0..gmti::PULSES).map(|i| (0..DBS_ROWS).map(|g| d.power[g * gmti::PULSES + (i + half) % gmti::PULSES]).sum()).collect();
        let range: Vec<f32> = d.power.chunks(gmti::PULSES).map(|r| r.iter().sum()).collect();
        self.spectrum = Some((level(&line), level(&range)));
        self.span = d.prf;
        let k = 0.5 / (d.echo.iter().map(|c| c.norm_sqr()).sum::<f32>() / d.echo.len() as f32).max(1e-20).sqrt();
        self.echo = Some(Echo { iq: d.echo.iter().map(|c| c * k).collect(), prf: d.prf, shift: Some(0.0), pitch: 420.0, level: false });
        self.message = None;
        if s.beam * s.dir >= most {
            s.dir = -s.dir;
        } else {
            s.beam += s.dir;
        }
        d.time
    }

    // ---- Doppler beam sharpening ----

    fn dbs(&mut self, n: &Now, s: &mut Dbs) -> f64 {
        const LOOKS: usize = 2;
        if !s.rest.is_empty() {
            return self.more(s);
        }
        let (hw, v, own) = (n.hw, n.w.own_speed, n.w.own);
        let step = 0.8 * hw.bw_az;
        let (kind, half) = (s.plan.kind, s.plan.half);
        let (pulses, ..) = kind.sharp();
        let cells = pulses * 9 / 8;
        let most = (half / step).ceil() as i32;
        let mut az = s.plan.mid + (f64::from(s.beam) * step).clamp(-half, half);
        let (px, mut near) = (s.plan.px, s.plan.near);
        if kind.patch() {
            // The patch stays on the ground: point at it from where the aircraft is now.
            let r = near + DBS_ROWS as f64 / 2.0 * px;
            let d = (r * r - own[2] * own[2]).max(0.0).sqrt();
            let (x, y) = (s.plan.origin.0 + d * az.sin() - own[0], s.plan.origin.1 + d * az.cos() - own[1]);
            az = x.atan2(y);
            near += (x * x + y * y + own[2] * own[2]).sqrt() - r;
        }
        self.az = az;
        self.fill = (f64::from(s.beam * s.dir + most) / f64::from(2 * most)) as f32;
        // The Doppler of the ground in the beam must fit in the PRF.
        let wide = 1.7 * hw.bw_az;
        let doppler = |a: f64| 2.0 * v * a.cos() / hw.lambda;
        let fc = doppler(az);
        let prf = (1.25 * 2.0 * v / hw.lambda * az.abs().sin().max(0.12) * wide).max(700.0);
        let cell = |k: usize| az + ((k as f64 + 0.5) / cells as f64 - 0.5) * wide;
        let beam: Vec<f64> = (0..cells).map(|k| 10f64.powf(2.0 * hw.pattern_db(cell(k) - az, 0.0) / 10.0)).collect();
        let w: Vec<f64> = (0..pulses).map(|i| hamming((i as f64 + 0.5) / pulses as f64 - 0.5)).collect();
        // The columns that this beam gives, and the response of each cell in them.
        let col = |a: f64| (a / half + 1.0) / 2.0 * DBS_COLS as f64;
        // The columns of a patch are around the beam, and those of the wide map are fixed.
        let (first, c0, c1) = if kind.patch() {
            (az - 0.75 * step + half, 0, col(1.5 * step - half).ceil() as usize)
        } else {
            (0.0, col(az - 0.55 * step).max(0.0) as usize, (col(az + 0.55 * step).ceil().max(0.0) as usize).min(DBS_COLS))
        };
        let angle = |c: usize| first + ((c as f64 + 0.5) / DBS_COLS as f64 * 2.0 - 1.0) * half;
        let steer = |c: usize, down: f64| (0..pulses).map(|i| C32::from_polar(w[i] as f32, (-TAU * (doppler(angle(c)) - fc) * down * i as f64 / prf % TAU) as f32)).collect::<Vec<_>>();
        let mut norm = vec![0f64; c1 - c0];
        share(&mut norm, 1, |first, part| {
            for (i, o) in part.iter_mut().enumerate() {
                let filter = steer(c0 + first + i, 1.0);
                *o = (0..cells)
                    .map(|k| {
                        let turn = C32::from_polar(1.0, (TAU * (doppler(cell(k)) - fc) / prf % TAU) as f32);
                        let mut z = C32::new(1.0, 0.0);
                        let sum: C32 = filter.iter().map(|f| {
                            let x = z * f;
                            z *= turn;
                            x
                        }).sum();
                        f64::from(sum.norm_sqr()) * beam[k]
                    })
                    .sum::<f64>();
            }
        });
        let alt = s.alt;
        // Points that are strong or that move.
        let far = near + px * DBS_ROWS as f64;
        let corner = [az - wide / 2.0, az + wide / 2.0].map(|a| [(near * 0.5 * a.sin(), near * 0.5 * a.cos()), (far * a.sin(), far * a.cos())]);
        let all: Vec<(f64, f64)> = corner.into_iter().flatten().collect();
        let span = |f: fn(&(f64, f64)) -> f64, o: f64| (o + all.iter().map(f).fold(f64::MAX, f64::min), o + all.iter().map(f).fold(f64::MIN, f64::max));
        let pts: Vec<(usize, f64, f64, f64)> = scene::points(n.w.time, span(|p| p.0, own[0]), span(|p| p.1, own[1]))
            .iter()
            .filter_map(|p| {
                let (x, y, z) = (p.pos[0] - own[0], p.pos[1] - own[1], own[2] - p.pos[2]);
                let r = (x * x + y * y + z * z).sqrt();
                let a = x.atan2(y);
                let g = ((r - near) / px).floor();
                let inside = (a - az).abs() < wide / 2.0 && g >= 0.0 && g < DBS_ROWS as f64;
                let f = 2.0 / hw.lambda * (y * v - x * p.vel[0] - y * p.vel[1]) / r;
                inside.then(|| (g as usize, f, p.rcs * 10f64.powf(2.0 * hw.pattern_db(a - az, 0.0) / 10.0), r))
            })
            .collect();
        let cols = c1 - c0;
        let mut power = vec![0f32; DBS_ROWS * cols];
        let mut echo = vec![C32::default(); LOOKS * pulses];
        let seed = self.rng.u64();
        let table = &self.table;
        let make = |gate: usize, rng: &mut Rng| -> Vec<C32> {
            let r = near + (gate as f64 + 0.5) * px;
            let sin = ((alt + r * r / (2.0 * RE)) / r).min(1.0);
            let down = (1.0 - sin * sin).sqrt();
            let mut x = vec![C32::default(); LOOKS * pulses];
            let size = r * down * wide / cells as f64 * px / down.max(0.2);
            for (k, gain) in beam.iter().enumerate() {
                // A cell is large: take some places in it.
                let mut sum = 0.0;
                for _ in 0..3 {
                    let a = cell(k) + (f64::from(rng.f32()) - 0.5) * wide / cells as f64;
                    let d = (r + (f64::from(rng.f32()) - 0.5) * px) * down;
                    let q = scene::at(own[0] + d * a.sin(), own[1] + d * a.cos());
                    // Walls add to the roofs.
                    sum += f64::from(q.gamma) * sin + 0.08 * f64::from(q.shine);
                }
                let turn = C32::from_polar(1.0, (TAU * (doppler(cell(k)) - fc) * down / prf % TAU) as f32);
                for look in x.chunks_mut(pulses) {
                    // The radar changes its frequency between the looks: new speckle.
                    let mut z = table[(rng.u64() >> 50) as usize] * (sum / 3.0 * size * gain).sqrt() as f32;
                    for o in look {
                        *o += z;
                        z *= turn;
                    }
                }
            }
            for (_, f, rcs, r) in pts.iter().filter(|p| p.0 == gate) {
                for (l, look) in x.chunks_mut(pulses).enumerate() {
                    let z = C32::from_polar(rcs.sqrt() as f32, (r * 77.0 + l as f64) as f32);
                    for (i, o) in look.iter_mut().enumerate() {
                        *o += z * C32::from_polar(1.0, (TAU * (f - fc * down) * i as f64 / prf % TAU) as f32);
                    }
                }
            }
            // The beam for a map is wide in elevation, so it has less gain (15 dB, two ways).
            let level = (noise_m2(hw, alt, r, pulses as f64 / prf) * 31.6 * pulses as f64).sqrt() as f32;
            x.iter_mut().for_each(|o| *o += table[(rng.u64() >> 50) as usize] * level);
            x
        };
        let norm = &norm;
        share(&mut power, cols, |first, part| {
            for (i, out) in part.chunks_mut(cols).enumerate() {
                let gate = first + i;
                let mut rng = Rng::new(seed.wrapping_add(gate as u64 * 7919));
                let x = make(gate, &mut rng);
                let r = near + (gate as f64 + 0.5) * px;
                let sin = ((alt + r * r / (2.0 * RE)) / r).min(1.0);
                let down = (1.0 - sin * sin).sqrt();
                let size = r * down * wide / cells as f64 * px / down.max(0.2);
                for (c, o) in out.iter_mut().enumerate() {
                    // Turn the phase from pulse to pulse: a sine for each pulse takes too long.
                    let turn = C32::from_polar(1.0, (-TAU * (doppler(angle(c0 + c)) - fc) * down / prf % TAU) as f32);
                    let mut z = C32::new(1.0, 0.0);
                    let mut sum = [C32::default(); LOOKS];
                    let (a, b) = x.split_at(pulses);
                    for ((a, b), w) in a.iter().zip(b).zip(&w) {
                        let k = z * *w as f32;
                        sum[0] += a * k;
                        sum[1] += b * k;
                        z *= turn;
                    }
                    let p: f32 = sum.iter().map(|s| s.norm_sqr()).sum();
                    *o = p / (LOOKS as f64 * size * norm[c]) as f32;
                }
            }
        });
        if kind.patch() {
            // Put the new part of the image at its place on the ground.
            let reach = 0.62 * step;
            let mut used = vec![false; DBS_COLS];
            for (c, line) in s.pic.chunks_mut(DBS_ROWS).enumerate() {
                for (row, o) in line.iter_mut().enumerate() {
                    let q = s.plan.world(c as f64 + 0.5, row as f64 + 0.5, own);
                    let (x, y) = (q.0 - own[0], q.1 - own[1]);
                    let a = wrap(x.atan2(y) - az);
                    if a.abs() > reach + 0.02 {
                        // The complete column is at another place.
                        if a.abs() > reach + 0.2 {
                            break;
                        }
                        continue;
                    }
                    let g = ((x * x + y * y + own[2] * own[2]).sqrt() - near) / px;
                    let k = col(a + 0.75 * step - half);
                    if a.abs() < reach && g >= 0.0 && g < DBS_ROWS as f64 && k >= 0.0 && k < cols as f64 {
                        *o = db(power[g as usize * cols + k as usize]);
                        used[c] = true;
                    }
                }
            }
            s.wait.extend(s.pic.chunks(DBS_ROWS).enumerate().filter(|(c, _)| used[*c]).map(|(c, l)| Out::Column(c, l.to_vec())));
        } else {
            for c in 0..cols {
                s.wait.push_back(Out::Column(c0 + c, (0..DBS_ROWS).map(|g| db(power[g * cols + c])).collect()));
            }
        }
        // The display gets the columns in the direction of the sweep, while the antenna turns.
        if s.dir < 0 {
            s.wait.make_contiguous().reverse();
        }
        s.turn = (az - 0.5 * step * f64::from(s.dir), az + 0.5 * step * f64::from(s.dir));
        let mid = make(DBS_ROWS / 2, &mut Rng::new(seed));
        echo.copy_from_slice(&mid);
        let mut b = echo[..pulses].to_vec();
        self.planner.plan_fft_forward(pulses).process(&mut b);
        let line: Vec<f32> = (0..pulses).map(|i| b[(i + pulses / 2) % pulses].norm_sqr()).collect();
        // The PRF changes with the angle, but the axis of the waterfall does not.
        let span = 1.25 * 2.0 * v / hw.lambda * wide;
        let bins = ((prf / span * 256.0) as usize).clamp(16, 256);
        let mut doppler = vec![0f32; 256];
        let o = (256 - bins) / 2;
        for i in 0..bins {
            doppler[o + i] = line[i * pulses / bins];
        }
        let range: Vec<f32> = power.chunks(cols).map(|r| r.iter().sum()).collect();
        self.spectrum = Some((level(&doppler), level(&range)));
        self.span = span;
        let k = 0.5 / (echo.iter().map(|c| c.norm_sqr()).sum::<f32>() / echo.len() as f32).max(1e-20).sqrt();
        s.rest = echo.iter().map(|c| c * k).collect();
        s.all = s.rest.len();
        s.prf = prf;
        if s.beam * s.dir >= most {
            s.dir = -s.dir;
            if kind.patch() {
                self.next_patch(s, own);
            }
        } else {
            s.beam += s.dir;
        }
        self.message = (wrap(az).abs() < 0.12).then_some("NO SHARPENING AT THE NOSE");
        self.more(s)
    }

    /// The next samples of a dwell. A long dwell goes out in parts, so that time stays smooth.
    fn more(&mut self, s: &mut Dbs) -> f64 {
        // Short parts: the antenna and the image move in small steps, slow near the nose and fast
        // at the sides, as the time for one beam width changes.
        let all = s.rest.len();
        let long = ((0.03 * s.prf) as usize).max(8);
        let n = if all <= long { all } else { all / all.div_ceil(long) };
        let done = 1.0 - (all - n) as f64 / s.all.max(1) as f64;
        self.az = s.turn.0 + (s.turn.1 - s.turn.0) * done;
        let keep = if all == n { 0 } else { (s.wait.len() as f64 * (all - n) as f64 / all as f64) as usize };
        while s.wait.len() > keep {
            self.out.extend(s.wait.pop_front());
        }
        self.echo = Some(Echo { iq: s.rest.drain(..n).collect(), prf: s.prf, shift: Some(0.0), pitch: 420.0, level: false });
        n as f64 / s.prf
    }

    /// The next sweep of a patch starts from the new place of the aircraft. The image moves with it.
    fn next_patch(&mut self, s: &mut Dbs, own: [f64; 3]) {
        let new = Arc::new(Plan { origin: (own[0], own[1]), ..(*s.plan).clone() });
        let mut pic = vec![f32::NEG_INFINITY; DBS_COLS * DBS_ROWS];
        let (old, plan, last) = (&s.plan, &new, &s.pic);
        share(&mut pic, DBS_ROWS, |first, part| {
            for (i, line) in part.chunks_mut(DBS_ROWS).enumerate() {
                for (row, o) in line.iter_mut().enumerate() {
                    let q = plan.world((first + i) as f64 + 0.5, row as f64 + 0.5, own);
                    let (c, r) = old.polar(q.0, q.1, own);
                    if c >= 0.0 && c < DBS_COLS as f64 && r >= 0.0 && r < DBS_ROWS as f64 {
                        *o = last[c as usize * DBS_ROWS + r as usize];
                    }
                }
            }
        });
        s.pic = pic;
        s.plan = new;
        self.out.push(Out::Start(s.plan.clone()));
        self.out.extend(s.pic.chunks(DBS_ROWS).enumerate().map(|(c, l)| Out::Column(c, l.to_vec())));
    }
}

/// The points at the time `t`, with the mean speed and climb until `t + dt`. The motion then goes from one
/// true place to the next, also over hills and bends. A jump would give copies of the object.
fn tracks(t: f64, dt: f64, x: (f64, f64), y: (f64, f64)) -> Vec<(Point, f64)> {
    let next = scene::points(t + dt, x, y);
    let mut k = 0;
    let one = |mut q: Point| {
        if q.vel == [0.0; 2] {
            return (q, 0.0);
        }
        let then = (q.pos[0] + q.vel[0] * dt, q.pos[1] + q.vel[1] * dt);
        let same = |r: &Point| r.kind == q.kind && r.rcs == q.rcs && (r.pos[0] - then.0).hypot(r.pos[1] - then.1) < 1.0;
        let Some(i) = (k..next.len()).chain(0..k).find(|i| same(&next[*i])) else { return (q, 0.0) };
        k = i + 1;
        q.vel = [(next[i].pos[0] - q.pos[0]) / dt, (next[i].pos[1] - q.pos[1]) / dt];
        (q, (next[i].pos[2] - q.pos[2]) / dt)
    };
    scene::points(t, x, y).into_iter().map(one).collect()
}

/// Power relative to the mean, dB, moved up so that the waterfall colours fit.
fn level(p: &[f32]) -> Vec<f32> {
    let mean = p.iter().sum::<f32>() / p.len().max(1) as f32;
    p.iter().map(|v| db(v / mean.max(1e-20)) + 24.0).collect()
}

/// The gates that make each row of an image with equal steps on the ground.
struct Rows(Vec<(f64, f64)>);

impl Rows {
    fn new(g: &Gates, n: usize, right: bool, slant: impl Fn(f64) -> f64) -> Self {
        let edge = |r: f64| g.pos(slant(r)).clamp(0.5, g.n as f64 - 2.0);
        let v = (0..n).map(|r| if right { r } else { n - 1 - r } as f64);
        Self(v.map(|r| (edge(r), edge(r + 1.0))).collect())
    }
    /// Mean power in each row, dB.
    fn read(&self, p: impl Fn(usize) -> f32) -> Vec<f32> {
        self.0
            .iter()
            .map(|&(a, b)| {
                // A gate covers half a step on each side of its middle.
                let (a, b) = (a + 0.5, b + 0.5);
                let mut sum = 0.0;
                for k in a as usize..=b as usize {
                    let part = (b.min(k as f64 + 1.0) - a.max(k as f64)).max(0.0);
                    sum += f64::from(p(k)) * part;
                }
                db((sum / (b - a).max(1e-9)) as f32)
            })
            .collect()
    }
}

impl Spot {
    /// FFT bin of a pulse. The first pulse has the largest angle.
    fn column(&self, p: usize) -> usize {
        (SPOT_N + self.m / 2 - p) % SPOT_N
    }
}

impl Strip {
    /// Doppler of an FFT bin, cycles for each metre.
    fn bin(&self, k: usize, n: usize) -> f64 {
        let k = if k < n / 2 { k as f64 } else { k as f64 - n as f64 };
        k / (n as f64 * self.dx)
    }

    /// Multiply the spectrum of a gate with the chirp of its range (`sign` 1) or remove it (-1).
    fn focus(&self, row: &mut [C32], gate: usize, lambda: f64, gain: &[f32], sign: f64) {
        let r = self.g.r0 + self.g.dr * gate as f64;
        let n = row.len();
        let k = -sign * 2.0 * TAU * r / lambda;
        for i in 0..=n / 2 {
            let q = (lambda * self.bin(i, n) / 2.0).powi(2);
            let turn = if gain[i] == 0.0 && gain[(n - i) % n] == 0.0 { C32::default() } else { C32::from_polar(1.0, (k * ((1.0 - q).sqrt() - 1.0) % TAU) as f32) };
            row[i] *= turn * gain[i];
            if i > 0 && i < n / 2 {
                row[n - i] *= turn * gain[n - i];
            }
        }
    }

    /// Move the echoes in range by the change of the distance along the aperture. `sign` -1:
    /// put it in. 1: take it out.
    fn migrate(&self, cube: &mut Vec<C32>, n: usize, lambda: f64, sign: f64) {
        const STEPS: usize = 64;
        let far = self.g.r0 + self.g.dr * self.g.n as f64;
        if Sar::walk(lambda, self.band / 2.0) * far < 0.05 * self.g.dr {
            return;
        }
        // Interpolation filters for each part of a gate.
        let table: Vec<[f32; 8]> =
            (0..=STEPS).map(|p| std::array::from_fn(|t| { let d = p as f64 / STEPS as f64 + 3.0 - t as f64; (sinc(d) * hamming(d / 9.0)) as f32 })).collect();
        // The echo of the range r is at r (1 + q): the shift of each bin for one metre of range.
        let shift: Vec<Option<f64>> = (0..n)
            .map(|k| {
                let f = self.bin(k, n);
                let q = Sar::walk(lambda, f);
                (f.abs() <= 0.6 * self.band).then_some(if sign > 0.0 { q } else { 1.0 / (1.0 + q) - 1.0 })
            })
            .collect();
        let gates = self.g.n as i64;
        let from = &*cube;
        let mut out = vec![C32::default(); cube.len()];
        share(&mut out, n, |a, part| {
            for (i, row) in part.chunks_mut(n).enumerate() {
                let g = (a + i) as f64;
                let r = (self.g.r0 + self.g.dr * g) / self.g.dr;
                for (k, o) in row.iter_mut().enumerate() {
                    let Some(q) = shift[k] else { continue };
                    let x = g + r * q;
                    let j = x.floor();
                    let w = &table[((x - j) * STEPS as f64).round() as usize];
                    let j = j as i64 - 3;
                    let mut sum = C32::default();
                    for (t, w) in w.iter().enumerate() {
                        let l = j + t as i64;
                        if l >= 0 && l < gates {
                            sum += from[l as usize * n + k] * *w;
                        }
                    }
                    *o = sum;
                }
            }
        });
        *cube = out;
    }
}

/// Strong points for the tests: the reflectors of the first airfield.
pub fn test_points(t: f64) -> Vec<Point> {
    scene::points(t, (18_500.0, 27_500.0), (-1000.0, 7000.0)).into_iter().filter(|p| p.kind == Kind::Fixed && p.rcs == 1500.0).collect()
}
