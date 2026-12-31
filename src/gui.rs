//! The window: settings, lock strip, B-scope, range-Doppler map, height display and
//! waterfall. The look is the DecSAT look. Each picture has one texel for one physical
//! pixel (see `dsp::resample`), so nothing aliases.

mod about;
mod ground;
mod ident;
pub mod settings;
mod skin;
pub use skin::Skin;

use crate::dish3d::{self, Pose};
use crate::dsp::{circ, off_beam, resample, spread};
use crate::ident::TYPES;
use crate::engine::{Box2, Cmd, Controls, RdMap, VIDEO_AZ, VIDEO_R, View, WfRow, accuracy, hprf_span};
use crate::radars::{RADARS, Radar};
use crate::sim::{Mix, Shared};
use crate::servo::{Drive, MOTOR_STEP};
use crate::wave::Mode;
use crate::world::{Antenna, Band, Feed, FT, Hardware, KT, Kind, Look, NM, Platform, RE, React, Scenario, Turn, World};
use eframe::egui::{
    self, Align2, Color32, ColorImage, CornerRadius, FontFamily, FontId, Frame, Key, Margin, Painter, Rect, RichText, Sense, Shape, Stroke,
    StrokeKind, TextStyle, TextureHandle, TextureOptions, Ui, pos2, vec2,
};
use std::collections::VecDeque;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::time::Instant;

const BG: Color32 = Color32::from_gray(0x1b);
const BAR: Color32 = Color32::from_gray(0x2a);
const SCOPE: Color32 = Color32::from_rgb(0x10, 0x14, 0x18);
const LINE: Color32 = Color32::from_gray(0x3a);
const BORDER: Color32 = Color32::from_gray(0x44);
const TEXT: Color32 = Color32::from_gray(0xd6);
const MUTED: Color32 = Color32::from_gray(0x9a);
const AMBER: Color32 = Color32::from_rgb(0xff, 0xb0, 0x28);
const SALMON: Color32 = Color32::from_rgb(0xff, 0x8a, 0x80);
const SELECT: Color32 = Color32::from_rgb(0x3b, 0x5f, 0x8a);
const TRACE: Color32 = Color32::from_rgb(0x6f, 0xb6, 0xff);
const OK: Color32 = Color32::from_rgb(0x6e, 0xdc, 0x82);
const OK_BG: Color32 = Color32::from_rgb(0x2f, 0x4a, 0x33);
const FAULT: Color32 = Color32::from_rgb(0xff, 0x52, 0x52);
const GRID: Color32 = Color32::from_rgb(0x26, 0x31, 0x3a);
/// Velocity axis of the B-scope in the velocity search, m/s.
const V_AXIS: (f64, f64) = (-300.0, 800.0);

/// The DecSAT waterfall colours (inferno). (From DecSAT `waterfall.rs`.)
pub fn palette() -> Vec<Color32> {
    const STOPS: [(f32, [u8; 3]); 6] =
        [(0.0, [0, 0, 4]), (0.2, [40, 11, 84]), (0.4, [101, 21, 110]), (0.6, [159, 42, 99]), (0.8, [237, 105, 37]), (1.0, [252, 255, 164])];
    (0..256)
        .map(|i| {
            let t = i as f32 / 255.0;
            let k = STOPS.windows(2).position(|w| t <= w[1].0).unwrap_or(STOPS.len() - 2);
            let ((t0, c0), (t1, c1)) = (STOPS[k], STOPS[k + 1]);
            let f = (t - t0) / (t1 - t0);
            let mix = |a: u8, b: u8| (f32::from(a) + f * (f32::from(b) - f32::from(a))).round() as u8;
            Color32::from_rgb(mix(c0[0], c1[0]), mix(c0[1], c1[1]), mix(c0[2], c1[2]))
        })
        .collect()
}

#[derive(Clone, Default)]
pub struct Options {
    pub controls: Controls,
    pub mix: Mix,
    pub truth: bool,
    pub hint: bool,
    pub shot: Option<PathBuf>,
    pub after: f32,
    /// Lock the best track after this time, seconds.
    pub lock: Option<f32>,
    /// Lock or hold this place in place of the best track.
    pub place: Option<Cmd>,
    /// Spawn a fighter at the start: altitude in feet and distance in nautical miles.
    pub fighter: Option<(f64, f64)>,
    /// Show the large ISAR page in a lock.
    pub isar: bool,
    /// The type of this aircraft.
    pub kind: usize,
    /// Its compass course, degrees. None: it flies to the radar.
    pub course: Option<f64>,
    /// It flies to the place where it meets the radar.
    pub collide: bool,
    pub seed: u64,
    pub size: Option<[f32; 2]>,
    /// Open the dish selection screen first.
    pub select: bool,
    pub tab: Tab,
    /// Show the height display in place of the map.
    pub height: bool,
    /// Show the list of keys.
    pub keys: bool,
    /// Show the About window.
    pub about: bool,
    /// Show km, m and km/h.
    pub metric: bool,
    /// The look of the displays. None: the look of the time of the radar.
    pub skin: Option<Skin>,
    /// Ground maps keep their grey levels in a skin with one colour.
    pub grey_maps: bool,
    /// The first display is a sector (a fan) and not a B-scope.
    pub sector: bool,
    /// Write the settings to the file when they change.
    pub save: bool,
}

/// The units on the display. The controls and the axes stay in nautical miles, feet and knots.
#[derive(Clone, Copy, PartialEq)]
struct Units {
    /// Shown distance for each nautical mile. It is also the shown speed for each knot.
    far: f64,
    /// Shown height for each foot.
    high: f64,
    dist: &'static str,
    alt: &'static str,
    speed: &'static str,
}

const AVIATION: Units = Units { far: 1.0, high: 1.0, dist: "nm", alt: "ft", speed: "kt" };
const METRIC: Units = Units { far: NM / 1000.0, high: FT, dist: "km", alt: "m", speed: "km/h" };

impl Units {
    /// The range scales in nautical miles, with their labels.
    fn scales(self) -> [(f64, &'static str); 4] {
        if self == METRIC { [(36.0, "36"), (72.0, "72"), (144.0, "144"), (288.0, "288")].map(|(v, t)| (v / self.far, t)) } else { [(20.0, "20"), (40.0, "40"), (80.0, "80"), (160.0, "160")] }
    }
    /// The scale of these units that is nearest to `nm`.
    fn scale(self, nm: f64) -> f64 {
        self.scales().map(|s| s.0).into_iter().min_by(|a, b| (a / nm).ln().abs().total_cmp(&(b / nm).ln().abs())).unwrap_or(nm)
    }
    /// A distance in metres, in the shown unit.
    fn far(self, metres: f64) -> f64 {
        metres / NM * self.far
    }
    /// Thousand feet or kilometres.
    fn tall(self, kft: f64) -> String {
        if self == METRIC { format!("{:.1}", kft * self.high) } else { format!("{kft:.0}") }
    }
    /// A height in metres, rounded to 100 ft or 50 m.
    fn height(self, metres: f64) -> f64 {
        let step = if self == METRIC { 50.0 } else { 100.0 };
        (metres / FT * self.high / step).round() * step + 0.0
    }
}

/// The dishes on the selection screen.
pub const DISHES: [(&str, Platform, Band, f64); 7] = [
    ("Marine", Platform::Ground, Band::X, 0.6),
    ("Fire control", Platform::Ground, Band::Ku, 1.0),
    ("Millimetre", Platform::Ground, Band::Ka, 0.8),
    ("Tracking", Platform::Ground, Band::C, 2.5),
    ("Weather", Platform::Ground, Band::C, 4.2),
    ("Long range", Platform::Ground, Band::S, 6.0),
    ("Nose antenna", Platform::Airborne, Band::X, 0.65),
];

/// All cards of the start screen: the dishes, and the real radars.
const CARDS: usize = DISHES.len() + RADARS.len();

/// A picture that is drawn 1:1 with the physical pixels.
#[derive(Default)]
struct Picture {
    tex: Option<TextureHandle>,
}

impl Picture {
    /// The plot rectangle on whole physical pixels, and its size in pixels.
    fn snap(ui: &Ui, r: Rect) -> (Rect, usize, usize) {
        let p = ui.ctx().pixels_per_point();
        let a = pos2((r.min.x * p).round() / p, (r.min.y * p).round() / p);
        let (w, h) = (((r.max.x - a.x) * p).floor().max(1.0), ((r.max.y - a.y) * p).floor().max(1.0));
        (Rect::from_min_size(a, vec2(w / p, h / p)), w as usize, h as usize)
    }
    fn set(&mut self, ui: &Ui, name: &str, w: usize, h: usize, px: Vec<Color32>) {
        let img = ColorImage::new([w, h], px);
        match &mut self.tex {
            Some(t) => t.set(img, TextureOptions::NEAREST),
            None => self.tex = Some(ui.ctx().load_texture(name, img, TextureOptions::NEAREST)),
        }
    }
    fn draw(&self, p: &Painter, r: Rect) {
        self.draw_as(p, r, Color32::WHITE);
    }
    /// `tint`: white, or `skin::KEEP` for a picture that keeps its colours in each skin.
    fn draw_as(&self, p: &Painter, r: Rect, tint: Color32) {
        if let Some(t) = &self.tex {
            p.image(t.id(), r, Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)), tint);
        }
    }
}

/// The tabs of the settings column.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug, Default)]
#[derive(serde::Serialize, serde::Deserialize)]
pub enum Tab {
    #[default]
    Radar,
    Dish,
    Target,
    Sound,
    View,
}

impl Tab {
    pub const ALL: [(Tab, &'static str); 5] = [(Tab::Radar, "Radar"), (Tab::Dish, "Dish"), (Tab::Target, "Target"), (Tab::Sound, "Sound"), (Tab::View, "View")];
}

/// A dish picture, and the pose and size that it shows.
type DishPicture = (Picture, Option<(Pose, usize, usize)>);

struct App {
    sh: Arc<Shared>,
    thread: Option<std::thread::JoinHandle<()>>,
    c: Controls,
    mix: Mix,
    truth: bool,
    hint: bool,
    /// The units on the display.
    u: Units,
    /// The next fighter: altitude in feet and distance in nautical miles.
    fighter: (f64, f64),
    /// Its type, a place in `ident::TYPES`.
    kind: usize,
    /// Its direction: 0 to the radar, 1 away, 2 a compass course in degrees, 3 a collision course.
    way: usize,
    course: f64,
    gain: f32,
    wf_range: bool,
    view: Option<View>,
    video: Vec<f32>,
    pal: Vec<Color32>,
    rows: VecDeque<WfRow>,
    pending: VecDeque<WfRow>,
    owed: f32,
    wf_mode: (Mode, u64, u64),
    pics: [Picture; 3],
    rd_seen: Option<(Arc<RdMap>, usize, usize, f32, usize)>,
    /// LPRF lock: the middle of the ranges on the map, nm.
    rd_middle: Option<f64>,
    /// The mouse draws a box on the range-Doppler map: its map, beam azimuth, first corner and
    /// last corner.
    boxing: Option<(Option<Arc<RdMap>>, f64, egui::Pos2, egui::Pos2)>,
    opt: Options,
    started: Instant,
    asked: Option<Instant>,
    locked: bool,
    /// The selection screen is open. `held`: the pause state from before.
    select: bool,
    held: bool,
    edit_track: bool,
    /// Place of the cursor while an arrow key is down.
    cursor: Option<(f64, f64)>,
    /// Movement by Ctrl and the arrow keys that is smaller than one step.
    owed_move: (f64, f64),
    dish_pics: Vec<DishPicture>,
    tab: Tab,
    /// The side display shows the map, not the height.
    map_side: bool,
    /// In a lock, the side display shows the type of the target.
    id_side: bool,
    /// The selected track that the ID display shows, and the time at which it can appear.
    picked: (Option<u32>, f64),
    clock: f64,
    /// The large ISAR page is on.
    isar_page: bool,
    isar_pic: Picture,
    isar_key: (usize, usize),
    help: bool,
    about: bool,
    ground: ground::Ground,
    skin: Skin,
    /// Ground maps keep their grey levels in a skin with one colour.
    grey_maps: bool,
    /// The first display is a sector (a fan) and not a B-scope.
    sector: bool,
    /// For each pixel of the sector: the first and the last azimuth column, and the range row.
    fan_map: ((usize, usize, u64, usize), Vec<[u16; 3]>),
    /// The numbers of the lock strip, with an average.
    read: Option<Read>,
    /// The settings in the file, and the time of the last check.
    saved: (Option<settings::Saved>, Instant),
}

fn style(ctx: &egui::Context) {
    ctx.all_styles_mut(|s| {
        for (ts, size) in [(TextStyle::Body, 12.0), (TextStyle::Button, 12.0), (TextStyle::Small, 10.5), (TextStyle::Monospace, 12.0), (TextStyle::Heading, 14.0)] {
            s.text_styles.insert(ts, FontId::new(size, FontFamily::Monospace));
        }
        s.spacing.item_spacing = vec2(5.0, 4.0);
        s.spacing.slider_width = 112.0;
        let v = &mut s.visuals;
        v.panel_fill = BG;
        v.window_fill = BG;
        v.extreme_bg_color = SCOPE;
        v.override_text_color = Some(TEXT);
        v.selection.bg_fill = SELECT;
        v.selection.stroke = Stroke::new(1.0, Color32::WHITE);
        let r = CornerRadius::same(2);
        for w in [&mut v.widgets.noninteractive, &mut v.widgets.inactive, &mut v.widgets.hovered, &mut v.widgets.active, &mut v.widgets.open] {
            w.corner_radius = r;
            w.bg_stroke = Stroke::new(1.0, BORDER);
        }
        v.widgets.noninteractive.bg_stroke = Stroke::new(1.0, LINE);
        v.widgets.inactive.bg_fill = BAR;
        v.widgets.inactive.weak_bg_fill = BAR;
        v.widgets.hovered.weak_bg_fill = Color32::from_gray(0x36);
        v.widgets.hovered.bg_fill = Color32::from_gray(0x36);
        v.widgets.active.weak_bg_fill = SELECT;
        v.widgets.active.bg_fill = SELECT;
    });
}

fn font(size: f32) -> FontId {
    FontId::new(size, FontFamily::Monospace)
}

fn heading(ui: &mut Ui, text: &str) {
    ui.add_space(3.0);
    ui.label(RichText::new(text).color(AMBER).strong());
}

/// A muted label with a fixed width.
fn tag(ui: &mut Ui, text: &str) {
    let (r, _) = ui.allocate_exact_size(vec2(66.0, 18.0), Sense::hover());
    ui.painter().text(r.left_center(), Align2::LEFT_CENTER, text, font(12.0), MUTED);
}

/// A row of choices with a muted label.
/// The modes of a real radar, for its card.
fn modes(r: &Radar) -> String {
    let mut s: Vec<_> = r.modes.iter().map(|m| m.name().trim_start_matches("PD ")).collect();
    if r.maps {
        s.push("SAR");
    }
    s.join(", ")
}

fn choice<T: PartialEq + Copy>(ui: &mut Ui, label: &str, v: &mut T, list: &[(T, &str)]) {
    ui.horizontal(|ui| {
        if !label.is_empty() {
            tag(ui, label);
        }
        for (x, name) in list {
            let on = *v == *x;
            let t = RichText::new(*name).color(if on { Color32::WHITE } else { TEXT });
            if ui.add(egui::Button::new(t).fill(if on { SELECT } else { BAR })).clicked() {
                *v = *x;
            }
        }
    });
}

fn slide(ui: &mut Ui, label: &str, v: &mut f64, r: std::ops::RangeInclusive<f64>, step: f64, unit: &str) {
    ui.horizontal(|ui| {
        tag(ui, label);
        ui.add(egui::Slider::new(v, r).step_by(step).suffix(unit));
    });
}

/// A slider that shows `v` times `k`. The range and the step are in the shown unit.
fn slide_as(ui: &mut Ui, label: &str, v: &mut f64, k: f64, r: std::ops::RangeInclusive<f64>, step: f64, unit: &str) {
    ui.horizontal(|ui| {
        tag(ui, label);
        let mut x = *v * k;
        if ui.add(egui::Slider::new(&mut x, r).step_by(step).fixed_decimals(usize::from(step < 1.0)).suffix(format!(" {unit}"))).changed() {
            *v = x / k;
        }
    });
}

/// A power with its unit, for example `60 kW`.
fn watts(w: f64) -> String {
    let (v, unit) = if w >= 0.9995e6 { (w / 1e6, "MW") } else if w >= 999.5 { (w / 1e3, "kW") } else { (w, "W") };
    if v < 9.95 { format!("{v:.1} {unit}") } else { format!("{v:.0} {unit}") }
}

/// `60 kW`, `1.2 MW` or `500 W`. A number with no unit is in kilowatts.
fn parse_watts(s: &str) -> Option<f64> {
    let s = s.trim().to_lowercase();
    let n = s.trim_end_matches(|c: char| c.is_alphabetic() || c == ' ');
    let k = match s[n.len()..].trim() {
        "w" => 1.0,
        "mw" | "m" => 1e6,
        "" | "kw" | "k" => 1e3,
        _ => return None,
    };
    n.parse::<f64>().ok().map(|v| v * k)
}

fn level(ui: &mut Ui, label: &str, v: &mut f32) {
    let mut x = f64::from(*v);
    slide(ui, label, &mut x, 0.0..=1.0, 0.01, "");
    *v = x as f32;
}

/// Linear map from a value range to a screen range.
#[derive(Clone, Copy)]
struct Axis(f64, f64, f32, f32);
impl Axis {
    fn at(&self, v: f64) -> f32 {
        self.2 + ((v - self.0) / (self.1 - self.0)) as f32 * (self.3 - self.2)
    }
    fn inv(&self, p: f32) -> f64 {
        self.0 + f64::from((p - self.2) / (self.3 - self.2)) * (self.1 - self.0)
    }
}

/// Frame, title and axis labels of a scope; returns the plot rectangle.
struct Scope<'a> {
    ui: &'a Ui,
    rect: Rect,
    plot: Rect,
    w: usize,
    h: usize,
}

impl<'a> Scope<'a> {
    fn new(ui: &'a Ui, rect: Rect, title: &str, note: &str) -> Self {
        let p = ui.painter();
        p.rect_filled(rect, 0.0, BG);
        p.text(rect.min + vec2(4.0, 3.0), Align2::LEFT_TOP, title, font(12.0), AMBER);
        p.text(pos2(rect.max.x - 4.0, rect.min.y + 3.0), Align2::RIGHT_TOP, note, font(11.0), MUTED);
        let inner = Rect::from_min_max(rect.min + vec2(44.0, 20.0), rect.max - vec2(6.0, 18.0));
        let (plot, w, h) = Picture::snap(ui, inner);
        p.rect_filled(plot, 0.0, SCOPE);
        Self { ui, rect, plot, w, h }
    }
    fn painter(&self) -> Painter {
        self.ui.painter().with_clip_rect(self.plot)
    }
    fn x_ticks(&self, a: Axis, ticks: &[(f64, String)], grid: bool) {
        for (v, t) in ticks {
            let x = a.at(*v);
            if grid {
                self.painter().vline(x, self.plot.y_range(), Stroke::new(1.0, GRID));
            }
            self.ui.painter().text(pos2(x.clamp(self.plot.min.x + 8.0, self.plot.max.x - 14.0), self.plot.max.y + 3.0), Align2::CENTER_TOP, t, font(10.5), MUTED);
        }
    }
    fn y_ticks(&self, a: Axis, ticks: &[(f64, String)], grid: bool) {
        for (v, t) in ticks {
            let y = a.at(*v);
            if grid {
                self.painter().hline(self.plot.x_range(), y, Stroke::new(1.0, GRID));
            }
            self.ui.painter().text(pos2(self.plot.min.x - 4.0, y.clamp(self.plot.min.y + 6.0, self.plot.max.y - 6.0)), Align2::RIGHT_CENTER, t, font(10.5), MUTED);
        }
    }
    fn border(&self) {
        self.ui.painter().rect_stroke(self.plot, 0.0, Stroke::new(1.0, LINE), StrokeKind::Outside);
        self.ui.painter().rect_stroke(self.rect, 0.0, Stroke::new(1.0, LINE), StrokeKind::Inside);
    }
    fn x(&self, a: f64, b: f64) -> Axis {
        Axis(a, b, self.plot.min.x, self.plot.max.x)
    }
    /// Values go up.
    fn y(&self, a: f64, b: f64) -> Axis {
        Axis(a, b, self.plot.max.y, self.plot.min.y)
    }
}

/// The sector scope: a fan in a plot, with the radar at its point. It is true to shape.
/// The numbers of the lock strip: azimuth, elevation, height (m), range, closure and SNR. Each number is
/// an average, and the display takes a new value three times a second, so that you can read it.
#[derive(Clone, Copy, Debug)]
struct Read {
    since: f64,
    time: f64,
    live: [f64; 6],
    shown: [f64; 6],
    at: f64,
}

impl Read {
    /// Time constants of the averages, seconds. The range changes in a steady way, so its average is short.
    const TAU: [f64; 6] = [0.6, 0.6, 1.5, 0.2, 0.6, 1.0];
    /// Time between two new values on the display, seconds.
    const STEP: f64 = 0.33;

    fn height(own: f64, r: f64, el: f64) -> f64 {
        own + r * el.sin() + (r * el.cos()).powi(2) / (2.0 * RE)
    }

    /// `since` is the start time of the lock: a new lock starts new averages.
    fn next(last: Option<Read>, time: f64, since: f64, raw: [f64; 6]) -> Read {
        match last {
            Some(mut r) if r.since == since && time >= r.time => {
                let dt = time - r.time;
                for (i, (l, x)) in r.live.iter_mut().zip(raw).enumerate() {
                    let d = if i == 0 { crate::dsp::wrap(x - *l) } else { x - *l };
                    *l += d * (1.0 - (-dt / Read::TAU[i]).exp());
                }
                r.time = time;
                if time - r.at >= Read::STEP {
                    (r.shown, r.at) = (r.live, time);
                }
                r
            }
            _ => Read { since, time, live: raw, shown: raw, at: time },
        }
    }
}

#[cfg(test)]
mod read_tests {
    use super::Read;

    /// Noise on each number: the display changes three times a second, with much less noise, and a new
    /// lock starts at the new values.
    #[test]
    fn average() {
        let mut seed = 1u32;
        let mut noise = || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            f64::from(seed >> 8) / f64::from(1u32 << 24) - 0.5
        };
        let (mut r, mut changes, mut sum, mut n) = (None::<Read>, 0, 0.0, 0);
        for i in 0..600 {
            let t = f64::from(i) / 60.0;
            let raw = [0.9 + 0.01 * noise(), 0.02, 9000.0, 130_000.0 - 250.0 * t, 250.0 + 6.0 * noise(), 18.0 + 4.0 * noise()];
            let next = Read::next(r, t, 5.0, raw);
            changes += usize::from(r.is_some_and(|l| l.shown != next.shown));
            if t > 3.0 {
                sum += (next.shown[5] - 18.0).powi(2);
                n += 1;
                // The range average follows a target that closes at 250 m/s.
                assert!((next.shown[3] - raw[3]).abs() < 150.0, "range {} {}", next.shown[3], raw[3]);
            }
            r = Some(next);
        }
        assert!((28..=31).contains(&changes), "{changes} changes in 10 s");
        // The noise has an RMS of 1.15 dB.
        assert!((sum / f64::from(n)).sqrt() < 0.25, "SNR noise {}", (sum / f64::from(n)).sqrt());
        let new = Read::next(r, 10.0, 10.0, [-0.5; 6]);
        assert_eq!(new.shown, [-0.5; 6]);
    }
}

struct Fan {
    apex: egui::Pos2,
    r: f32,
    /// Half of the angle of the fan, degrees.
    span: f64,
}

impl Fan {
    fn new(plot: Rect, span: f64) -> Self {
        let half = span.min(180.0).to_radians();
        let wide = if span < 90.0 { half.sin() } else { 1.0 } as f32;
        // A fan of more than a half circle goes below its point.
        let below = (-half.cos()).max(0.0) as f32;
        let r = ((plot.width() - 36.0) / 2.0 / wide).min((plot.height() - 26.0) / (1.0 + below)).floor();
        Self { apex: pos2(plot.center().x.round(), (plot.max.y - 5.0 - r * below).round()), r, span }
    }
    /// `a`: degrees from the middle of the scan. `k`: the range as a part of the scale.
    fn at(&self, a: f64, k: f64) -> egui::Pos2 {
        self.apex + Self::dir(a) * (self.r * k as f32)
    }
    fn dir(a: f64) -> egui::Vec2 {
        let (s, c) = a.to_radians().sin_cos();
        vec2(s as f32, -c as f32)
    }
    fn inv(&self, q: egui::Pos2) -> (f64, f64) {
        let d = q - self.apex;
        (f64::from(d.x.atan2(-d.y)).to_degrees().clamp(-self.span, self.span), f64::from(d.length() / self.r).min(1.0))
    }
    fn arc(&self, k: f64) -> Vec<egui::Pos2> {
        let n = (self.span / 1.5).ceil().max(2.0) as i32;
        (-n..=n).map(|i| self.at(self.span * f64::from(i) / f64::from(n), k)).collect()
    }
}

fn even(a: f64, b: f64, n: usize, f: impl Fn(f64) -> String) -> Vec<(f64, String)> {
    (0..=n).map(|i| a + (b - a) * i as f64 / n as f64).map(|v| (v, f(v))).collect()
}

fn cross(p: &Painter, x: f32, y: f32, c: Color32) {
    let s = Stroke::new(1.0, c);
    p.line_segment([pos2(x - 4.0, y - 4.0), pos2(x + 4.0, y + 4.0)], s);
    p.line_segment([pos2(x - 4.0, y + 4.0), pos2(x + 4.0, y - 4.0)], s);
}

/// A mark that shows where a target is. A target that is not on the scope gets an arrow at
/// the edge. `used` holds the places of the labels, so that they do not cover each other.
fn hint(p: &Painter, plot: Rect, at: egui::Pos2, text: &str, used: &mut Vec<Rect>) {
    const R: f32 = 13.0;
    let inner = plot.shrink(R + 3.0);
    let c = inner.clamp(at);
    let back = SCOPE.gamma_multiply(0.85);
    // A dark line below the bright one: the mark stays clear on bright ground.
    for (w, col) in [(4.0, back), (2.0, OK)] {
        if inner.contains(at) {
            for (x, y) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                let k = c + vec2(x * R, y * R);
                p.line(vec![k - vec2(x * 8.0, 0.0), k, k - vec2(0.0, y * 8.0)], Stroke::new(w, col));
            }
        } else {
            let d = (at - c).normalized();
            let side = d.rot90() * 6.0;
            let tip = c + d * R;
            p.line(vec![tip - d * 10.0 + side, tip, tip - d * 10.0 - side], Stroke::new(w, col));
            p.line_segment([c - d * 8.0, tip], Stroke::new(w, col));
        }
    }
    // The text goes to the side that has space.
    let right = c.x < plot.center().x;
    let (x, align) = if right { (R + 6.0, Align2::LEFT_CENTER) } else { (-R - 6.0, Align2::RIGHT_CENTER) };
    let g = p.layout_no_wrap(text.into(), font(11.0), OK);
    let mut r = align.anchor_size(c + vec2(x, 0.0), g.size()).expand2(vec2(3.0, 1.0));
    while let Some(u) = used.iter().find(|u| u.intersects(r)) {
        r = r.translate(vec2(0.0, u.max.y - r.min.y + 1.0));
    }
    used.push(r);
    p.rect_filled(r, 2.0, back);
    let r = r.shrink2(vec2(3.0, 1.0));
    p.galley(r.min, g, OK);
}

impl App {
    fn new(cc: &eframe::CreationContext, opt: Options) -> Self {
        style(&cc.egui_ctx);
        let sh = Shared::new(opt.controls, opt.mix);
        let mut opt = opt;
        if opt.metric {
            opt.controls.scale = METRIC.scale(opt.controls.scale);
        }
        let mut app = Self {
            sh,
            thread: None,
            c: opt.controls,
            mix: opt.mix,
            truth: opt.truth,
            hint: opt.hint,
            u: if opt.metric { METRIC } else { AVIATION },
            fighter: opt.fighter.unwrap_or((30_000.0, 20.0)),
            kind: opt.kind,
            way: if opt.course.is_some() { 2 } else if opt.collide { 3 } else { 0 },
            course: opt.course.unwrap_or(90.0),
            gain: 0.0,
            wf_range: false,
            view: None,
            video: vec![0.0; VIDEO_AZ * VIDEO_R],
            pal: palette(),
            skin: Skin::Plain,
            grey_maps: opt.grey_maps,
            sector: opt.sector,
            fan_map: Default::default(),
            read: None,
            saved: (None, Instant::now()),
            rows: VecDeque::new(),
            pending: VecDeque::new(),
            owed: 0.0,
            wf_mode: (opt.controls.mode, 0, 0),
            pics: Default::default(),
            rd_seen: None,
            rd_middle: None,
            boxing: None,
            select: opt.select,
            held: false,
            edit_track: false,
            cursor: None,
            owed_move: (0.0, 0.0),
            dish_pics: (0..CARDS + 2).map(|_| Default::default()).collect(),
            tab: opt.tab,
            map_side: !opt.height,
            id_side: !opt.height,
            picked: (None, 0.0),
            clock: 0.0,
            isar_page: opt.isar,
            isar_pic: Picture::default(),
            isar_key: (0, 0),
            help: opt.keys,
            about: opt.about,
            ground: Default::default(),
            opt,
            started: Instant::now(),
            asked: None,
            locked: false,
        };
        let skin = app.opt.skin.unwrap_or_else(|| app.c.radar.map_or(Skin::Plain, |i| Skin::of_radar(RADARS[i].id)));
        app.set_skin(skin);
        if !app.select {
            app.launch();
        }
        app
    }

    /// The settings that the next start gets.
    fn to_save(&self) -> settings::Saved {
        settings::Saved {
            controls: Controls { paused: false, steer: None, ..self.c },
            mix: self.mix,
            truth: self.truth,
            hint: self.hint,
            tab: self.tab,
            height: !self.map_side,
            metric: self.u == METRIC,
            skin: Some(self.skin),
            grey_maps: self.grey_maps,
            sector: self.sector,
        }
    }

    /// Write the settings when they are different from the file.
    fn keep(&mut self) {
        let now = self.to_save();
        if self.opt.save && self.saved.0.as_ref() != Some(&now) {
            now.save();
            self.saved.0 = Some(now);
        }
        self.saved.1 = Instant::now();
    }

    /// Start the simulator thread, one time only.
    fn launch(&mut self) {
        if self.thread.is_none() {
            let (s, seed) = (self.sh.clone(), self.opt.seed);
            *s.controls.lock().unwrap() = self.c;
            self.thread = std::thread::Builder::new().name("radar".into()).spawn(move || crate::sim::run(s, seed)).ok();
        }
    }

    /// Draw the antenna in `r`. `slot` keeps the picture until the antenna moves.
    fn draw_dish(&mut self, ui: &Ui, slot: usize, r: Rect, pose: Pose, zoom: f32) {
        let (r, w, h) = Picture::snap(ui, r);
        let (pic, seen) = &mut self.dish_pics[slot];
        if *seen != Some((pose, w, h)) {
            // The picture must show all of the antenna, also when it turns.
            let tall = h as f32 / w as f32;
            let size = zoom * if pose.plate { 1.15 * tall.max(1.0) } else { 1.68 * (0.88 * tall).max(1.0) };
            let px = dish3d::render(w, h, [SCOPE.r(), SCOPE.g(), SCOPE.b()], pose, size);
            pic.set(ui, "dish", w, h, px.into_iter().map(|c| Color32::from_rgb(c[0], c[1], c[2])).collect());
            *seen = Some((pose, w, h));
        }
        pic.draw(ui.painter(), r);
    }

    /// The antenna that the builder shows: search, or track.
    fn edited(&self) -> Antenna {
        self.c.track.filter(|_| self.edit_track).unwrap_or(self.c.antenna)
    }

    /// The motor limits follow the largest antenna.
    fn set_drive(&mut self, before: f64) {
        let size = self.c.mass_size();
        if before != size {
            let d = Drive::of(size);
            self.c.drive = Drive { speed: d.speed, accel: d.accel, size, ..self.c.drive };
        }
    }

    /// Give the lock its own antenna, or None: the search antenna.
    fn set_track(&mut self, a: Option<Antenna>) {
        let before = self.c.mass_size();
        self.c.track = a.map(|a| a.fit(self.c.platform));
        self.set_drive(before);
    }

    /// Select another search antenna: the drive limits and the scan follow it.
    fn set_antenna(&mut self, p: Platform, a: Antenna) {
        let a = a.fit(p);
        if self.c.platform != p {
            let ground = p == Platform::Ground;
            self.c.tilt = if ground { 3.0 } else { 0.0 };
            self.c.steer = None;
            self.c.bars = if ground { 1 } else { 2 };
        }
        if self.select || self.c.platform != p {
            self.c.scan = a.scan(p);
        }
        if self.select {
            // A range scale that shows the first targets, which start at 45 nm or nearer.
            let nm = 48.0 * World::near(p, Hardware::new(p, &a.usual(), false).reach());
            self.c.scale = self.u.scale(if nm < 20.0 { 20.0 } else if nm < 40.0 { 40.0 } else { 80.0 });
        }
        // Another antenna is not the real radar, but its power can change.
        if a.usual() != self.c.antenna.usual() || p != self.c.platform {
            self.c.radar = None;
        }
        let before = if self.c.platform == p { self.c.mass_size() } else { 0.0 };
        if self.c.platform != p {
            self.c.track = None;
        }
        self.c.platform = p;
        self.c.antenna = a;
        self.set_drive(before);
        self.c = self.c.fit();
    }

    /// Use the real radar of a fighter: its antenna, its limits and only its modes.
    fn set_radar(&mut self, i: usize) {
        self.set_antenna(Platform::Airborne, RADARS[i].antenna());
        self.c.track = None;
        self.edit_track = false;
        self.c.radar = Some(i);
        self.c = self.c.fit();
        self.set_skin(Skin::of_radar(RADARS[i].id));
    }

    /// The switch for a modern processor. It shows only with a real radar that does not have all modes.
    fn modern_switch(&mut self, ui: &mut Ui) {
        let Some(r) = self.c.radar.map(|i| &RADARS[i]) else { return };
        if !r.maps {
            ui.horizontal(|ui| {
                tag(ui, "DSP");
                choice(ui, "", &mut self.c.modern, &[(false, "Original"), (true, "Modern")]);
            });
            self.c = self.c.fit();
        }
    }

    /// Band, diameter and feed.
    fn builder(&mut self, ui: &mut Ui) {
        let p = self.c.platform;
        choice(ui, "Antenna", &mut self.edit_track, &[(false, "SRC search"), (true, "TRK track")]);
        if self.edit_track {
            let mut own = self.c.track.is_some();
            choice(ui, "Track with", &mut own, &[(false, "SRC antenna"), (true, "Own antenna")]);
            if own != self.c.track.is_some() {
                let usual = if p == Platform::Ground { Antenna::new(p, Band::Ku, 1.0) } else { Antenna::new(p, Band::Ka, 0.4) };
                self.set_track(own.then_some(usual));
            }
            if !own {
                ui.label(RichText::new("The lock uses the SRC antenna with its pencil beam.").color(MUTED).size(11.0));
                return;
            }
        }
        let old = self.edited();
        let mut a = old;
        // A real radar keeps its own antenna. Only the power can change.
        let own = self.c.radar.is_none() || self.edit_track;
        if own {
        choice(ui, "Band", &mut a.band, &Band::ALL);
        let [lo, usual, hi] = a.band.ghz();
        if a.band != old.band {
            a.ghz = usual;
        }
        slide(ui, "Carrier", &mut a.ghz, lo..=hi, 0.05, " GHz");
        // Only the nose of an aircraft has a fixed array.
        choice(ui, "Type", &mut a.kind, &Kind::ALL[..3]);
        if p == Platform::Airborne {
            choice(ui, " ", &mut a.kind, &Kind::ALL[3..]);
        }
        a = a.fit(p);
        let (lo, hi) = a.limits(p);
        slide(ui, "Diameter", &mut a.size, lo..=hi, 0.05, " m");
        } else {
            ui.horizontal(|ui| {
                tag(ui, "");
                ui.label(RichText::new(format!("{} · {:.1} GHz · {:.2} m", a.kind.name(), a.ghz, a.size)).color(MUTED).small());
            });
        }
        let usual = a.usual_w(p);
        ui.horizontal(|ui| {
            tag(ui, "TX power");
            let mut w = a.power * usual;
            let s = egui::Slider::new(&mut w, usual * Antenna::POWER.0..=usual * Antenna::POWER.1).logarithmic(true);
            let s = s.custom_formatter(|v, _| watts(v)).custom_parser(parse_watts);
            if ui.add(s).on_hover_text("Peak power of the transmitter. 16 times the power doubles the range.").changed() {
                a.power = w / usual;
            }
            if self.select && own && a.power != 1.0 && ui.small_button("usual").clicked() {
                a.power = 1.0;
            }
        });
        if !self.select {
            ui.horizontal(|ui| {
                tag(ui, "");
                let hw = Hardware::new(p, &a, self.edit_track);
                let far = self.u.far(hw.reach());
                let mut text = format!("5 m² target to {far:.0} {}", self.u.dist);
                if hw.array {
                    let edge = self.c.gimbal();
                    // A short text: the column is narrow.
                    text = format!("5 m² to {far:.0} {} · {:.0} at {edge:.0}°", self.u.dist, self.u.far(hw.steered((edge - a.turn).to_radians(), 0.0).reach()));
                }
                ui.label(RichText::new(text).color(MUTED).small());
                if own && a.power != 1.0 && ui.small_button("usual").clicked() {
                    a.power = 1.0;
                }
            });
        }
        if p == Platform::Ground && !self.edit_track {
            choice(ui, "Feed", &mut a.feed, &[(Feed::Wide, "Wide search"), (Feed::Pencil, "Pencil")]);
        }
        if a != old {
            if self.edit_track { self.set_track(Some(a)) } else { self.set_antenna(p, a) }
        }
    }

    /// The dish selection screen.
    fn selection(&mut self, ui: &mut Ui) {
        let full = ui.available_rect_before_wrap();
        let t = self.started.elapsed().as_secs_f32();
        ui.add_space(4.0);
        ui.label(RichText::new(if self.edit_track { "SELECT THE TRACK ANTENNA" } else { "SELECT THE SEARCH ANTENNA" }).color(AMBER).strong().size(14.0));
        ui.add_space(4.0);
        let gap = 6.0;
        let (row, _) = ui.allocate_exact_size(vec2(full.width(), (full.height() * 0.42).clamp(250.0, 420.0)), Sense::hover());
        // The first row has the ground dishes, and the second row has the airborne antennas.
        let ground = DISHES.len() - 1;
        let tall = (row.height() - gap) / 2.0;
        let real = RADARS.iter().map(|r| (r.plane, Platform::Airborne, r.antenna()));
        let mut go = false;
        for (i, (name, p, a)) in DISHES.into_iter().map(|(n, p, b, s)| (n, p, Antenna::new(p, b, s))).chain(real).enumerate() {
            let radar = i.checked_sub(DISHES.len());
            let (band, size) = (a.band, a.size);
            let (line, k, n) = if i < ground { (0.0, i, ground) } else { (1.0, i - ground, CARDS - ground) };
            let w = (row.width() - gap * (n as f32 - 1.0)) / n as f32;
            let r = Rect::from_min_size(row.min + vec2(k as f32 * (w + gap), line * (tall + gap)), vec2(w, tall));
            let resp = ui.interact(r, ui.id().with(("dish", i)), Sense::click());
            let is = |a: Antenna| p == self.c.platform && band == a.band && (size - a.size).abs() < 1e-6;
            let is = |a: Antenna| is(a) && self.c.radar == radar;
            let (src, trk) = (is(self.c.antenna), self.c.track.is_some_and(is));
            let on = if self.edit_track { trk } else { src };
            ui.painter().rect_filled(r, 2.0, SCOPE);
            // A real radar has one more line: its modes.
            let foot = if i < ground { 30.0 } else { 45.0 };
            let pose = Pose { az: 2.2, el: if p == Platform::Ground { 0.62 } else { 0.1 }, mast: size > 1.5, plate: p == Platform::Airborne, kind: Kind::Dish };
            let pose = if pose.plate { Pose { az: -0.5, kind: a.kind, ..pose } } else { pose };
            self.draw_dish(ui, i, Rect::from_min_max(r.min + vec2(3.0, 3.0), r.max - vec2(3.0, foot + 14.0)), pose, if pose.plate { 1.0 } else { (6.0 / size as f32).powf(0.15) });
            let edge = if on { TRACE } else if resp.hovered() { MUTED } else { BORDER };
            ui.painter().rect_stroke(r, 2.0, Stroke::new(if on { 2.0 } else { 1.0 }, edge), StrokeKind::Inside);
            ui.painter().text(pos2(r.center().x, r.max.y - foot), Align2::CENTER_CENTER, name, font(13.0), Color32::WHITE);
            let text = match radar {
                Some(k) => RADARS[k].name.into(),
                None => format!("{} · {size} m", band.name()),
            };
            ui.painter().text(pos2(r.center().x, r.max.y - foot + 17.0), Align2::CENTER_CENTER, text, font(11.0), MUTED);
            if let Some(k) = radar {
                ui.painter().text(pos2(r.center().x, r.max.y - 13.0), Align2::CENTER_CENTER, modes(&RADARS[k]), font(11.0), MUTED);
            }
            for (mark, show, y) in [("SRC", src, 6.0), ("TRK", trk, 21.0)] {
                if show {
                    ui.painter().text(r.min + vec2(8.0, y), Align2::LEFT_TOP, mark, font(12.0), if mark == "SRC" { TRACE } else { OK });
                }
            }
            if let Some(k) = radar {
                if resp.clicked() || resp.double_clicked() {
                    self.set_radar(k);
                }
            } else if resp.clicked() || resp.double_clicked() {
                let a = Antenna { feed: self.c.antenna.feed, power: self.c.antenna.power, ..Antenna::new(p, band, size) };
                // The two antennas are on one mount: the track antenna goes on the same platform.
                if self.edit_track && p == self.c.platform { self.set_track(Some(a)) } else { self.set_antenna(p, a) }
            }
            go |= resp.double_clicked();
        }
        ui.add_space(10.0);
        let rest = ui.available_rect_before_wrap();
        let mid = rest.min.x + (rest.width() * 0.5).max(420.0);
        let mut left = ui.new_child(egui::UiBuilder::new().max_rect(Rect::from_min_max(rest.min, pos2(mid - 8.0, rest.max.y))));
        let ui2 = &mut left;
        ui2.spacing_mut().slider_width = 220.0;
        heading(ui2, if self.c.radar.is_some() { "REAL RADAR" } else { "BUILD YOUR OWN" });
        if self.c.radar.is_some() && ui2.button("Build your own").clicked() {
            self.set_antenna(Platform::Airborne, Antenna::of(Platform::Airborne));
        }
        self.builder(ui2);
        self.modern_switch(ui2);
        heading(ui2, "RESULT");
        let [hw, hw2] = self.c.beams();
        let line = |ui: &mut Ui, name: &str, v: String, unit: &str| {
            ui.horizontal(|ui| {
                tag(ui, name);
                ui.label(RichText::new(v).color(Color32::WHITE).size(15.0));
                ui.label(RichText::new(unit).color(MUTED).size(11.0));
            });
        };
        let deg = f64::to_degrees;
        for (name, range, hw) in [("SRC beam", "SRC range", &hw), ("TRK beam", "TRK range", &hw2)] {
            line(ui2, name, format!("{:.2}° × {:.2}°", deg(hw.bw_az), deg(hw.bw_el)), &format!("{:.2} cm wave · {:.1} dB gain", hw.lambda * 100.0, hw.gain_db));
            line(ui2, range, format!("{:.0} {}", self.u.far(hw.reach()), self.u.dist), &format!("5 m² target · {} peak", watts(hw.peak_w)));
        }
        if self.c.platform == Platform::Ground {
            line(ui2, "Motors", format!("{:.0}°/s", self.c.drive.speed), &format!("· {:.0}°/s²", self.c.drive.accel));
        }
        ui2.add_space(12.0);
        let word = if self.thread.is_some() { "CONTINUE" } else { "START RADAR" };
        let b = egui::Button::new(RichText::new(word).color(OK).size(14.0)).fill(OK_BG).stroke(Stroke::new(1.0, OK));
        go |= ui2.add_sized([150.0, 32.0], b).clicked() || ui2.input(|i| i.key_pressed(Key::Enter));
        // The large turning dish.
        let a = self.edited();
        let r = Rect::from_min_max(pos2(mid, rest.min.y), rest.max);
        ui.painter().rect_filled(r, 0.0, SCOPE);
        let plate = self.c.platform == Platform::Airborne;
        let pose = if plate {
            Pose { az: 0.9 * (t * 0.7).sin(), el: 0.2 * (t * 0.45).sin(), mast: false, plate, kind: a.kind }
        } else {
            Pose { az: (2.2 + t * 0.35).rem_euclid(std::f32::consts::TAU), el: 0.55 + 0.35 * (t * 0.5).sin(), mast: a.size > 1.5, plate, kind: a.kind }
        };
        self.draw_dish(ui, CARDS, r.shrink(4.0), pose, 1.0);
        ui.painter().rect_stroke(r, 0.0, Stroke::new(1.0, LINE), StrokeKind::Inside);
        ui.painter().text(r.min + vec2(8.0, 6.0), Align2::LEFT_TOP, format!("{} · {} · {:.2} GHz · {:.2} m · {:.2}°", if self.edit_track { "TRK" } else { "SRC" }, a.kind.name(), a.ghz, a.size, a.beam()), font(12.0), TEXT);
        if go {
            self.select = false;
            self.c.paused = self.held;
            self.launch();
        }
    }

    /// The small dish and its two motors, at the bottom left.
    fn small_dish(&mut self, ui: &mut Ui) {
        let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 176.0), Sense::hover());
        ui.painter().rect_filled(rect, 0.0, SCOPE);
        let Some((az, el, d0, d1)) = self.view.as_ref().map(|v| (v.az, v.el, v.dish.0, v.dish.1)) else { return };
        let ground = self.c.platform == Platform::Ground;
        let map = self.view.as_ref().and_then(|v| v.sar.map(|m| (m.0, -(v.own[2] / self.map_range(v)).min(1.0).asin())));
        let (az, el) = if ground { (d0.dish, d1.dish) } else { map.unwrap_or((az, el)) };
        // The antenna in use: the track antenna only after the lock changes to it.
        let narrow = self.view.as_ref().and_then(|v| v.stt).is_some_and(|s| s.narrow);
        let a = self.c.track.filter(|_| narrow).unwrap_or(self.c.antenna);
        let pose = Pose { az: crate::dsp::wrap(az) as f32, el: el as f32, mast: a.size > 1.5, plate: !ground, kind: a.kind };
        // Only the beam of an array jumps. Its plate is fixed, or turns slowly on a mount.
        let plate = self.view.as_ref().map_or(0.0, |v| v.plate) as f32;
        let pose = if a.kind == Kind::Array { Pose { az: plate, el: 0.0, ..pose } } else { pose };
        let split = if ground { rect.max.x - 74.0 } else { rect.max.x };
        self.draw_dish(ui, CARDS + 1, Rect::from_min_max(rect.min + vec2(2.0, 18.0), pos2(split, rect.max.y - 18.0)), pose, 1.0);
        let p = ui.painter();
        p.text(rect.min + vec2(6.0, 4.0), Align2::LEFT_TOP, format!("{} · {:.1} GHz · {:.2} m", if narrow { "TRK" } else { "SRC" }, a.ghz, a.size), font(11.0), MUTED);
        p.text(pos2(rect.min.x + 6.0, rect.max.y - 4.0), Align2::LEFT_BOTTOM, format!("az {:+.2}°", crate::dsp::wrap(az).to_degrees()), font(11.0), Color32::WHITE);
        p.text(pos2(split - 6.0, rect.max.y - 4.0), Align2::RIGHT_BOTTOM, format!("el {:+.2}°", el.to_degrees()), font(11.0), Color32::WHITE);
        if ground {
            for (axis, y, name) in [(d0, 0.27, "az motor"), (d1, 0.72, "el motor")] {
                let c = pos2(rect.max.x - 38.0, rect.min.y + rect.height() * y);
                let r = 21.0;
                p.circle(c, r, BAR, Stroke::new(1.0, MUTED));
                let shaft = axis.motor * self.c.drive.gear;
                let at = |t: f64, k: f32| c + vec2(t.sin() as f32, -t.cos() as f32) * k;
                for i in 0..10 {
                    let t = f64::from(i) * std::f64::consts::TAU / 10.0;
                    p.line_segment([at(t, r - 3.0), at(t, r)], Stroke::new(1.0, MUTED));
                }
                // A fast shaft is only a blur: one pointer in each picture would show a false speed.
                let turn = axis.rate.abs() * self.c.drive.gear / 60.0;
                if turn < 0.9 {
                    p.line_segment([at(shaft + std::f64::consts::PI, 5.0), at(shaft, r - 4.0)], Stroke::new(2.0, AMBER));
                } else {
                    p.circle_stroke(c, r * 0.55, Stroke::new(r * 0.5, AMBER.gamma_multiply(0.35)));
                }
                p.circle_filled(c, 2.5, AMBER);
                let rate = axis.rate.abs().to_degrees() * self.c.drive.gear / MOTOR_STEP;
                p.text(c + vec2(0.0, r + 3.0), Align2::CENTER_TOP, if rate < 1.0 { name.into() } else { format!("{rate:.0}/s") }, font(10.5), MUTED);
            }
        }
        p.rect_stroke(rect, 0.0, Stroke::new(1.0, LINE), StrokeKind::Inside);
    }

    /// The mode in use: Auto PRF can change it in a lock.
    fn shown(&self) -> Mode {
        self.view.as_ref().filter(|v| self.c.auto_prf && v.stt.is_some() && self.c.mode != Mode::Pulse).map_or(self.c.mode, |v| v.mode)
    }

    /// Select a mode by hand. In a lock, this stops Auto PRF.
    fn set_mode(&mut self, m: Mode) {
        if !self.c.allows(m) {
            return;
        }
        self.c.sar.on = false;
        self.c.mode = m;
        if self.view.as_ref().is_some_and(|v| v.stt.is_some()) {
            self.c.auto_prf = false;
        }
    }

    fn send(&self, c: Cmd) {
        self.sh.cmds.lock().unwrap().push(c);
    }

    fn colour(&self, db: f32, lo: f32, hi: f32) -> Color32 {
        self.pal[(((db + self.gain - lo) / (hi - lo)).clamp(0.0, 1.0) * 255.0) as usize]
    }

    /// The tabs of the settings column.
    fn settings(&mut self, ui: &mut Ui) {
        let ground = self.c.platform == Platform::Ground;
        if self.tab == Tab::Dish && !ground {
            self.tab = Tab::Radar;
        }
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 2.0;
            let tabs: Vec<_> = Tab::ALL.into_iter().filter(|t| t.0 != Tab::Dish || ground).collect();
            let w = (ui.available_width() + 2.0) / tabs.len() as f32 - 2.0;
            for (t, name) in tabs {
                let on = self.tab == t;
                let text = RichText::new(name).color(if on { Color32::WHITE } else { MUTED });
                if ui.add_sized([w, 24.0], egui::Button::new(text).fill(if on { SELECT } else { BAR })).clicked() {
                    self.tab = t;
                }
            }
        });
        ui.add_space(4.0);
        egui::ScrollArea::vertical().id_salt(self.tab).show(ui, |ui| {
            ui.set_min_width(262.0);
            match self.tab {
                Tab::Radar => self.radar_tab(ui),
                Tab::Dish => self.dish_tab(ui),
                Tab::Target => self.target_tab(ui),
                Tab::Sound => self.sound_tab(ui),
                Tab::View => self.view_tab(ui),
            }
        });
    }

    fn radar_tab(&mut self, ui: &mut Ui) {
        if self.c.mapping() {
            self.sar_settings(ui);
        } else {
            heading(ui, "SCAN");
            self.mode_state(ui);
            choice(ui, &format!("Scale {}", self.u.dist), &mut self.c.scale, &self.u.scales());
            let widest = format!("±{}°", self.c.gimbal());
            let widest = if self.c.platform == Platform::Airborne { (self.c.gimbal(), widest.as_str()) } else { (180.0, "360°") };
            choice(ui, "Scan", &mut self.c.scan, &[(20.0, "±20°"), (if widest.0 > 60.0 { 60.0 } else { 40.0 }, if widest.0 > 60.0 { "±60°" } else { "±40°" }), widest]);
            let mut manual = self.c.steer.is_some();
            choice(ui, "Steering", &mut manual, &[(false, "Scan"), (true, "Manual")]);
            if manual != self.c.steer.is_some() {
                self.set_steer(manual);
            }
            if self.c.scan < 180.0 && self.c.centre_limit() > 0.0 {
                let limit = self.c.centre_limit();
                self.c.centre = self.c.middle();
                slide(ui, "Centre", &mut self.c.centre, -limit..=limit, 1.0, "°");
            }
            if let Some((mut az, mut el)) = self.c.steer {
                let (lo, hi) = self.steer_limits();
                let span = self.c.scan;
                // The scope is around the middle of the scan.
                let mid = self.c.middle();
                az = mid + circ(az - mid, 360.0);
                slide(ui, "Azimuth", &mut az, mid - span..=mid + span, 0.1, "°");
                slide(ui, "Elevation", &mut el, lo..=hi, 0.1, "°");
                self.steer_to(az, el);
            } else {
                choice(ui, "Bars", &mut self.c.bars, &[(1, "1"), (2, "2"), (4, "4")]);
                if self.c.antenna.kind == Kind::Array && self.c.platform == Platform::Airborne && self.c.digital() {
                    choice(ui, "NCTR", &mut self.c.nctr, &[(false, "In a lock"), (true, "In the scan")]);
                }
                choice(ui, "Time-out", &mut self.c.timeout, &[(0.0, "Auto"), (8.0, "8 s"), (16.0, "16 s"), (32.0, "32 s")]);
                // The dish on the ground can look almost straight up.
                let tilt = if self.c.platform == Platform::Ground { -2.0..=85.0 } else { -15.0..=20.0 };
                slide(ui, "Tilt", &mut self.c.tilt, tilt, 0.5, "°");
            }
        }
        if self.c.platform == Platform::Airborne {
            heading(ui, "AIRCRAFT");
            let u = self.u;
            let metric = u == METRIC;
            slide_as(ui, "Altitude", &mut self.c.alt, u.high, if metric { 300.0..=13_700.0 } else { 1000.0..=45_000.0 }, if metric { 100.0 } else { 500.0 }, u.alt);
            slide_as(ui, "Speed", &mut self.c.speed, u.far, if metric { 190.0..=1660.0 } else { 100.0..=900.0 }, 10.0, u.speed);
        }
        heading(ui, "ANTENNA");
        let mut p = self.c.platform;
        ui.horizontal(|ui| {
            choice(ui, "", &mut p, &[(Platform::Airborne, "Airborne"), (Platform::Ground, "Ground dish")]);
            if ui.button("Select a dish").clicked() {
                self.select = true;
                self.held = self.c.paused;
                self.c.paused = true;
            }
        });
        if p != self.c.platform {
            self.c.sar.on = false;
            self.set_antenna(p, Antenna::of(p));
        }
        if p == Platform::Airborne {
            let mut r = self.c.radar;
            let mut list = vec![(None, "Own")];
            list.extend(RADARS.iter().enumerate().map(|(i, r)| (Some(i), r.short)));
            // Two rows, because one is too long for the column.
            let (first, second) = list.split_at(4);
            choice(ui, "Radar", &mut r, first);
            ui.horizontal(|ui| {
                tag(ui, "");
                choice(ui, "", &mut r, second);
            });
            if r != self.c.radar {
                match r {
                    Some(i) => self.set_radar(i),
                    None => {
                        self.set_antenna(p, Antenna::of(p));
                        self.c.modern = false;
                    }
                }
            }
            if let Some(i) = self.c.radar {
                ui.horizontal(|ui| {
                    tag(ui, "");
                    ui.label(RichText::new(modes(&RADARS[i])).color(MUTED).small());
                });
            }
            self.modern_switch(ui);
        }
        self.builder(ui);
    }

    /// The setting that belongs to the mode, and what the radar does with it.
    fn mode_state(&mut self, ui: &mut Ui) {
        if self.c.mode == Mode::Hprf {
            choice(ui, "Search", &mut self.c.velocity, &[(false, "Range (FM)"), (true, "Velocity")]);
        }
        let lock = self.view.as_ref().and_then(|v| v.stt.filter(|s| !s.hold).map(|s| (v, s)));
        let (name, text, c) = if self.c.mode == Mode::Pulse {
            ("MTI", if !self.c.mti { "off" } else if lock.is_some() { "steady echoes cancelled" } else { "last scan subtracted" }.to_string(), MUTED)
        } else {
            match lock {
                Some((v, s)) => {
                    let blind = v.wave.clear(v.wave.fold(s.range)) < 0.5;
                    let (t, c) = if blind { ("blind range", AMBER) } else if s.memory || s.notched { ("in clutter", AMBER) } else if s.coast > 0.15 { ("no echo", AMBER) } else { ("echo clear", OK) };
                    ("PRF", format!("{:.2} kHz · {t}", v.wave.prf() / 1e3), c)
                }
                None => ("Auto PRF", if self.c.auto_prf { "selects after the lock" } else { "off" }.into(), MUTED),
            }
        };
        ui.horizontal(|ui| {
            tag(ui, name);
            ui.label(RichText::new(text).color(c));
        });
    }

    fn dish_tab(&mut self, ui: &mut Ui) {
        heading(ui, "DISH STEPPERS");
        let d = &mut self.c.drive;
        choice(ui, "Gear", &mut d.gear, &[(18.0, "18:1"), (36.0, "36:1"), (72.0, "72:1")]);
        choice(ui, "Microstep", &mut d.micro, &[(1.0, "1"), (2.0, "2"), (8.0, "8")]);
        slide(ui, "Max speed", &mut d.speed, 5.0..=180.0, 1.0, "°/s");
        slide(ui, "Accel", &mut d.accel, 20.0..=800.0, 10.0, "°/s²");
        self.dish(ui);
    }

    fn target_tab(&mut self, ui: &mut Ui) {
        heading(ui, "SCENARIO");
        for (s, n) in Scenario::ALL {
            let on = self.c.scenario == s;
            let t = RichText::new(n).color(if on { Color32::WHITE } else { TEXT });
            if ui.add_sized([ui.available_width(), 20.0], egui::Button::new(t).fill(if on { SELECT } else { BAR })).clicked() {
                self.c.scenario = s;
            }
        }
        ui.checkbox(&mut self.c.traffic, "Civil traffic").on_hover_text("Airliners on the airways, and Cessnas at low altitude");
        heading(ui, "ORDER THE TARGET");
        ui.horizontal(|ui| {
            for (n, t) in [("Hot", Turn::Hot), ("Beam", Turn::Beam), ("Cold", Turn::Cold)] {
                if ui.button(n).clicked() {
                    self.send(Cmd::Turn(t));
                }
            }
            if ui.button("Add").clicked() {
                self.send(Cmd::AddTarget);
            }
            if ui.button("Restart").clicked() {
                self.send(Cmd::Reset);
            }
        });
        heading(ui, "A LOCKED TARGET");
        ui.horizontal(|ui| {
            for (r, n) in [(React::On, "Flies on"), (React::Away, "Turns away"), (React::Beam, "Beams")] {
                let on = self.c.react == r;
                let t = RichText::new(n).color(if on { Color32::WHITE } else { TEXT });
                if ui.add(egui::Button::new(t).fill(if on { SELECT } else { BAR })).on_hover_text("A military aircraft hears the lock and does this after 2 seconds. Civil aircraft fly on").clicked() {
                    self.c.react = r;
                }
            }
        });
        heading(ui, "NEW AIRCRAFT");
        for row in [0..4, 4..8, 8..12, 12..14] {
            let list: Vec<(usize, &str)> = row.map(|i| (i, TYPES[i].name)).collect();
            choice(ui, "", &mut self.kind, &list);
        }
        let u = self.u;
        let metric = u == METRIC;
        slide_as(ui, "Altitude", &mut self.fighter.0, u.high, if metric { 200.0..=18_200.0 } else { 500.0..=60_000.0 }, if metric { 100.0 } else { 500.0 }, u.alt);
        slide_as(ui, "Distance", &mut self.fighter.1, u.far, if metric { 4.0..=185.0 } else { 2.0..=100.0 }, 1.0, u.dist);
        choice(ui, "Flies", &mut self.way, &[(0, "To me"), (1, "Away"), (2, "Course"), (3, "Collide")]);
        if self.way == 2 {
            slide(ui, "Course", &mut self.course, 0.0..=359.0, 1.0, "°");
        }
        let b = ui.button(format!("Spawn {}", TYPES[self.kind].name)).on_hover_text("The aircraft appears in the direction of the beam. Course: 0° is north, which is the top of the map. Collide: it aims ahead of you and stays at one azimuth.");
        if b.clicked() {
            self.send(Cmd::Spawn(self.fighter.0 * FT, self.fighter.1 * NM, self.kind, self.way()));
        }
    }

    /// The direction of flight for a new aircraft.
    fn way(&self) -> Turn {
        match self.way {
            0 => Turn::Hot,
            1 => Turn::Cold,
            2 => Turn::Course(self.course.to_radians()),
            _ => Turn::Collide,
        }
    }

    fn sound_tab(&mut self, ui: &mut Ui) {
        heading(ui, "SOUND");
        level(ui, "Echo", &mut self.mix.echo);
        level(ui, "PRF tone", &mut self.mix.tone);
        if self.c.platform == Platform::Ground {
            level(ui, "Motors", &mut self.mix.motor);
        }
        let div = self.shown().tone_div();
        if div > 1.0 && !self.c.mapping() {
            ui.label(RichText::new(format!("PRF tone is PRF / {div:.0}")).color(MUTED).small());
        }
        if let Some(e) = &*self.sh.audio_error.lock().unwrap() {
            ui.label(RichText::new(e).color(FAULT).small());
        }
    }

    fn view_tab(&mut self, ui: &mut Ui) {
        heading(ui, "DISPLAY");
        let before = self.u;
        choice(ui, "Units", &mut self.u, &[(AVIATION, "nm ft kt"), (METRIC, "km m km/h")]);
        if self.u != before {
            self.c.scale = self.u.scale(self.c.scale);
        }
        ui.checkbox(&mut self.hint, "Hint: mark where the targets are");
        ui.checkbox(&mut self.truth, "Truth: red crosses");
        ui.checkbox(&mut self.c.clutter, "Clutter: echoes of the ground");
        ui.checkbox(&mut self.c.guard, "Guard: reject sidelobe echoes");
        choice(ui, "Waterfall", &mut self.wf_range, &[(false, "Doppler"), (true, "Range")]);
        choice(ui, "Side", &mut self.map_side, &[(true, "Map"), (false, "Height")]);
        choice(ui, "Scope", &mut self.sector, &[(false, "B-scope"), (true, "Sector")]);
        let mut skin = self.skin;
        choice(ui, "Skin", &mut skin, &Skin::ALL);
        if skin != self.skin {
            self.set_skin(skin);
        }
        if self.skin.mono() {
            choice(ui, "Ground map", &mut self.grey_maps, &[(false, "Skin colour"), (true, "B/W")]);
        }
        let mut g = f64::from(self.gain);
        slide(ui, "Gain", &mut g, -20.0..=20.0, 1.0, " dB");
        self.gain = g as f32;
        self.chain(ui);
    }

    /// The bar at the top: modes and the switches that are used most.
    fn bar(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.set_height(24.0);
            ui.label(RichText::new("DecRADAR").color(SALMON).strong().size(14.0));
            ui.label(RichText::new(concat!("v", env!("CARGO_PKG_VERSION"))).color(MUTED));
            let button = |ui: &mut Ui, name: &str, on: bool, w: f32, tip: &str| {
                let t = RichText::new(name).color(if on { Color32::WHITE } else { TEXT });
                ui.add_sized([w, 24.0], egui::Button::new(t).fill(if on { SELECT } else { BG })).on_hover_text(tip).clicked()
            };
            if self.select {
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if button(ui, "About", self.about, 50.0, "The version, GitHub and donations") {
                        self.about = !self.about;
                    }
                });
                return;
            }
            // The button of a mode that the real radar does not have.
            let none = self.c.radar.map(|i| format!("The {} does not have this mode. Modern DSP adds it", RADARS[i].name)).unwrap_or_default();
            let missing = |ui: &mut Ui, name: &str, w: f32| {
                let t = RichText::new(name).color(LINE);
                ui.add_sized([w, 24.0], egui::Button::new(t).fill(BAR).sense(Sense::hover())).on_hover_text(&none);
            };
            ui.add_space(10.0);
            let sar = self.c.mapping();
            for (i, (m, name)) in [(Mode::Pulse, "Pulse"), (Mode::Hprf, "HPRF"), (Mode::Mprf, "MPRF"), (Mode::Lprf, "LPRF")].into_iter().enumerate() {
                if !self.c.allows(m) {
                    missing(ui, name, 58.0);
                } else if button(ui, name, !sar && self.shown() == m, 58.0, &format!("{} (key {})", m.name(), i + 1)) {
                    self.set_mode(m);
                }
            }
            if !self.c.maps() {
                missing(ui, "SAR", 58.0);
            } else if button(ui, "SAR", sar, 58.0, "Map the ground with a synthetic aperture, airborne radar (key 5)") {
                self.set_sar();
            }
            ui.add_space(10.0);
            if !sar {
                if self.c.mode == Mode::Pulse {
                    if !self.c.digital() {
                        missing(ui, "MTI", 74.0);
                    } else if button(ui, "MTI", self.c.mti, 74.0, "Moving target indicator: subtract the last scan from the B-scope (I)") {
                        self.c.mti = !self.c.mti;
                    }
                } else if !self.c.can_change_prf() {
                    missing(ui, "Auto PRF", 74.0);
                } else if button(ui, "Auto PRF", self.c.auto_prf, 74.0, "After the lock, the radar selects the best mode for the target. In the notch, it can use Pulse mode (P)") {
                    self.c.auto_prf = !self.c.auto_prf;
                }
            }
            if let Some(r) = self.c.radar.map(|i| &RADARS[i]) {
                if !r.maps && button(ui, "Modern DSP", self.c.modern, 84.0, "Put a modern digital processor behind the old antenna: all modes, and SAR") {
                    self.c.modern = !self.c.modern;
                    self.c = self.c.fit();
                }
                ui.label(RichText::new(format!("{} · {}", r.plane, r.name)).color(MUTED));
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if button(ui, "About", self.about, 50.0, "The version, GitHub and donations") {
                    self.about = !self.about;
                }
                if button(ui, "Keys", self.help, 46.0, "Show the keys and the mouse actions (F1)") {
                    self.help = !self.help;
                }
                if button(ui, "Mute", self.mix.mute, 46.0, "No sound (M)") {
                    self.mix.mute = !self.mix.mute;
                }
                ui.allocate_ui_with_layout(vec2(184.0, 24.0), egui::Layout::left_to_right(egui::Align::Center), |ui| {
                    ui.add_space(8.0);
                    ui.label(RichText::new("Volume").color(MUTED));
                    let mut v = (f64::from(self.mix.volume) * 100.0).round();
                    ui.spacing_mut().slider_width = 74.0;
                    // The bar has the usual colour of the track.
                    ui.visuals_mut().widgets.inactive.bg_fill = LINE;
                    ui.visuals_mut().selection.bg_fill = SELECT;
                    ui.add(egui::Slider::new(&mut v, 0.0..=100.0).step_by(1.0).fixed_decimals(0).trailing_fill(true).suffix(" %")).on_hover_text("The level of all sounds together");
                    self.mix.volume = v as f32 / 100.0;
                });
                if button(ui, "Pause", self.c.paused, 50.0, "Stop the time (Space)") {
                    self.c.paused = !self.c.paused;
                }
                if button(ui, "Truth", self.truth, 50.0, "Red crosses at the true positions (T)") {
                    self.truth = !self.truth;
                }
                if button(ui, "Hint", self.hint, 46.0, "Mark where the targets are (H)") {
                    self.hint = !self.hint;
                }
            });
        });
    }

    /// Change to the ground map. Only the airborne radar has it.
    fn set_sar(&mut self) {
        if !self.c.maps() {
            return;
        }
        if self.c.platform == Platform::Ground {
            self.set_antenna(Platform::Airborne, Antenna::of(Platform::Airborne));
        }
        self.c.sar.on = true;
        self.c = self.c.fit();
    }

    fn keys_window(&mut self, ctx: &egui::Context) {
        let mut open = self.help;
        egui::Window::new("Keys").open(&mut open).collapsible(false).resizable(false).anchor(Align2::CENTER_CENTER, vec2(0.0, 0.0)).show(ctx, |ui| {
            egui::Grid::new("keys").num_columns(2).spacing(vec2(16.0, 4.0)).show(ui, |ui| {
                for (k, t) in [
                    ("Click", "lock the target there. SAR: a spotlight image of the place"),
                    ("Shift + click", "hold this place"),
                    ("Right click", "move the cursor"),
                    ("Drag on RANGE-DOPPLER or A-SCOPE", "lock the signal in the box"),
                    ("Arrows, Enter", "move the cursor, lock at the cursor"),
                    ("Ctrl + arrows", "move the scan centre and the tilt. SAR: the range"),
    ("Knobs", "SAR image: drag up or down. Double-click: usual value"),
    ("Wheel", "zoom the map or the SAR image at the pointer"),
    ("Middle button", "hold to move the map or the image. Double-click: reset"),
                    ("S", "manual steering: the arrows move the beam, Enter locks in it"),
                    ("1 2 3 4 5", "Pulse, HPRF, MPRF, LPRF, SAR"),
                    ("L", "lock the best track"),
                    ("Esc", "release the lock. SAR: back to the strip map"),
                    ("Space", "pause"),
                    ("I, P", "MTI, Auto PRF"),
                    ("N", "map or height display, in a lock also the type (ID)"),
                    ("Click", "select a track · double-click: STT lock"),
                    ("R", "ID of the target: the large ISAR page"),
                    ("H, T, M", "hint, truth, mute"),
                ] {
                    ui.label(RichText::new(k).color(Color32::WHITE));
                    ui.label(RichText::new(t).color(MUTED));
                    ui.end_row();
                }
            });
        });
        self.help = open;
    }

    /// Dish state: angles, lost steps and the pointing error on the locked target.
    fn dish(&mut self, ui: &mut Ui) {
        let Some(v) = &self.view else { return };
        let (a, e) = v.dish;
        let lost = a.lost + e.lost;
        let step = self.c.drive.step().to_degrees();
        ui.label(RichText::new(format!("Step {step:.4}° · {:.0} steps/s", a.rate.abs().to_degrees() / step)).color(MUTED));
        let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 54.0), Sense::hover());
        let p = ui.painter().with_clip_rect(rect);
        p.rect_filled(rect, 0.0, SCOPE);
        p.hline(rect.x_range(), rect.center().y, Stroke::new(1.0, GRID));
        // The scale is one half of the beam width in azimuth.
        let half = v.hw.bw_az.to_degrees() as f32 / 2.0;
        for (i, c) in [(1, MUTED), (0, TRACE)] {
            let pts: Vec<_> = v
                .errors
                .iter()
                .enumerate()
                .map(|(k, e)| {
                    let x = rect.max.x - (v.errors.len() - k) as f32 * rect.width() / 400.0;
                    pos2(x, rect.center().y - (e[i] / half).clamp(-1.0, 1.0) * (rect.height() / 2.0 - 2.0))
                })
                .collect();
            p.add(egui::Shape::line(pts, Stroke::new(1.0, c)));
        }
        let note = match v.errors.last() {
            Some(e) if v.stt.is_some() => format!("error az {:+.3}° el {:+.3}°", e[0], e[1]),
            _ => format!("pointing error, ±{half:.2}°"),
        };
        p.text(rect.min + vec2(4.0, 2.0), Align2::LEFT_TOP, note, font(10.5), MUTED);
        ui.horizontal(|ui| {
            let c = if lost == 0 { OK } else { FAULT };
            ui.label(RichText::new(format!("Lost steps {lost}")).color(c));
            if ui.button("Home").clicked() {
                self.send(Cmd::Home);
            }
        });
    }

    /// The processing stages, in signal order.
    fn chain(&self, ui: &mut Ui) {
        let Some(v) = &self.view else { return };
        heading(ui, "SIGNAL CHAIN");
        let w = v.wave;
        let row = |ui: &mut Ui, c: Color32, name: &str, text: String| {
            ui.horizontal(|ui| {
                let (r, _) = ui.allocate_exact_size(vec2(8.0, 14.0), Sense::hover());
                ui.painter().circle_filled(r.center(), 3.0, c);
                ui.label(name);
                ui.label(RichText::new(text).color(MUTED));
            });
        };
        let load = |ui: &mut Ui| {
            let c = if v.load < 0.6 { OK } else if v.load < 0.9 { AMBER } else { FAULT };
            row(ui, c, "Engine", format!("{:.0} % of real time", v.load * 100.0));
        };
        if self.c.mapping() {
            let Some(p) = self.ground.plan() else { return };
            row(ui, OK, "Pulses", format!("{:.0} Hz after presum", v.wf_span));
            if p.time > 0.0 {
                row(ui, OK, "Aperture", format!("{:.0} m · {:.1} s", p.aperture, p.time));
            }
            row(ui, if p.limited { AMBER } else { OK }, "Image", if p.across > 1.05 * p.res { format!("{:.1} m in range, {:.1} m along", p.res, p.across) } else if p.res > 0.0 { format!("{:.2} m · {} looks", p.res, p.looks) } else { format!("{:.0} m rows · 2 looks", p.px) });
            load(ui);
            return;
        }
        let prf = w.prf();
        row(ui, OK, "Pulse", format!("{:.2} kHz · {:.1} µs · {:.1} %", prf / 1e3, w.tx as f64 * w.tg * 1e6, 100.0 * w.tx as f64 / w.gates as f64));
        let ghost = |x: f64, unit: &str| format!("{x:.1} {unit}");
        row(ui, OK, "Clear", format!("{} · ±{}", ghost(self.u.far(w.ru()), self.u.dist), ghost(prf * v.hw.lambda / 4.0 / KT * self.u.far, self.u.speed)));
        if self.shown() == Mode::Pulse {
            row(ui, OK, "Sum", format!("{} pulses · no Doppler", w.pulses));
        } else {
            row(ui, OK, "FFT", format!("{} pts · {:.0} Hz", w.pulses, prf / w.pulses as f64));
        }
        row(ui, OK, "CFAR", format!("{} plots · {} tracks", v.plots.len(), v.tracks.len()));
        if v.hw.array {
            let beam = if v.shared { "lock + scan" } else if v.stt.is_some() { "lock" } else if v.visit && v.typing.is_some() { "type beam" } else if v.visit { "track beam" } else { "search beam" };
            row(ui, if v.visit { AMBER } else { OK }, "Array", format!("{:+.1} dB · {:.1}° wide · {beam}", 2.0 * v.hw.scan_db, v.hw.bw_az.to_degrees()));
        }
        load(ui);
    }

    /// Slant range of the ground map, metres. In a spotlight image it is the range to the middle.
    fn map_range(&self, v: &View) -> f64 {
        let plan = self.ground.plan().filter(|p| self.c.sar.kind == crate::sar::Type::Spot && p.kind == self.c.sar.kind);
        plan.map_or(self.c.sar.range * NM, |p| (p.origin.0 - v.own[0]).hypot(p.origin.1 - v.own[1]).hypot(v.own[2]))
    }

    /// One click selects a track. A double click locks it, and Shift holds the place.
    fn click(&mut self, ui: &Ui, resp: &egui::Response, az: f64, r: f64) {
        self.send(if ui.input(|i| i.modifiers.shift) {
            Cmd::Hold(az, r)
        } else if resp.double_clicked() {
            Cmd::Lock(az, r)
        } else {
            Cmd::Select(az, r)
        });
    }

    /// Release the lock, or the place of the spotlight.
    fn release(&mut self) {
        if self.isar_page && self.has_id() {
            self.isar_page = false;
            return;
        }
        if self.c.mapping() {
            if self.c.sar.kind == crate::sar::Type::Spot {
                (self.c.sar.kind, self.c.sar.spot, self.c.sar.res) = (crate::sar::Type::Strip, None, 3.0);
                self.c = self.c.fit();
            }
        } else {
            self.send(Cmd::Unlock);
        }
    }

    fn strip(&mut self, ui: &mut Ui) {
        self.read = self.view.as_ref().and_then(|v| v.stt.map(|s| Read::next(self.read, v.time, s.since, [s.az, s.el, Read::height(v.own[2], s.range, s.el), s.range, s.closure, f64::from(s.snr_db)])));
        let read = self.read;
        let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 52.0), Sense::hover());
        let p = ui.painter();
        let Some(v) = &self.view else { return };
        let sar = self.c.mapping();
        let kind = self.c.sar.kind;
        let mode = if sar { ["STRIP MAP", "SPOTLIGHT", "BEAM SHARPENING", "MOVING TARGETS", "BEAM SHARPENING 1", "BEAM SHARPENING 2"][kind as usize] } else { self.shown().name() };
        let (name, c, bg) = match &v.stt {
            Some(s) if s.hold => ("HOLD", TRACE, BAR),
            // A weak echo in Pulse mode is frequently absent for a short time.
            Some(s) if s.locked() && s.coast < if v.mode == Mode::Pulse { 0.4 } else { 0.15 } => ("LOCK", OK, OK_BG),
            Some(s) if s.locked() => (if s.memory { "MEMORY" } else if s.notched { "NOTCH" } else { "COAST" }, AMBER, Color32::from_rgb(0x4a, 0x3a, 0x1c)),
            Some(_) => ("ACQUIRE", AMBER, Color32::from_rgb(0x4a, 0x3a, 0x1c)),
            None if self.c.paused => ("PAUSED", AMBER, BAR),
            None if sar => ("MAP", TRACE, BAR),
            None if self.c.steer.is_some() => ("MANUAL", TRACE, BAR),
            None => ("SEARCH", TRACE, BAR),
        };
        p.rect(rect, 1.0, bg, Stroke::new(1.0, if v.stt.is_some() { c } else { BORDER }), StrokeKind::Inside);
        p.text(rect.min + vec2(10.0, 9.0), Align2::LEFT_TOP, name, font(16.0), c);
        p.text(rect.min + vec2(10.0, 30.0), Align2::LEFT_TOP, mode, font(11.0), TEXT);
        let mut x = rect.min.x + if sar { 124.0 } else { 100.0 };
        // The unlock button and a short message need the right end.
        let spot = sar && kind == crate::sar::Type::Spot;
        let end = rect.max.x - if v.stt.is_some() || spot { 94.0 } else { 10.0 };
        let mut item = |value: String, unit: &str, size: f32| {
            let v = p.layout_no_wrap(value, font(size), Color32::WHITE);
            let u = p.layout_no_wrap(unit.into(), font(11.0), MUTED);
            let (wide, y) = (v.size().x, rect.center().y);
            if x + wide + 5.0 + u.size().x > end {
                // No room in a small window: the first values are the important ones.
                x = f32::INFINITY;
                return;
            }
            let (vy, uy) = (y - v.size().y / 2.0, y + size * 0.32 - u.size().y / 2.0);
            let next = x + wide + 5.0 + u.size().x + 20.0;
            p.galley(pos2(x, vy), v, Color32::WHITE);
            p.galley(pos2(x + wide + 5.0, uy), u, MUTED);
            x = next;
        };
        // Scan angle and height come first, in large digits, at the same place in a scan and a lock.
        const BIG: f32 = 28.0;
        let u = self.u;
        let height = |r: f64, el: f64| format!("{:5.0}", u.height(Read::height(v.own[2], r, el).max(0.0)));
        // In a lock the numbers are averages, and they change three times a second.
        let (az, el) = read.map_or((v.az, v.el), |r| (r.shown[0], r.shown[1]));
        let (az, el) = v.sar.map_or((az, el), |m| (m.0, -(v.own[2] / self.map_range(v)).min(1.0).asin()));
        item(format!("{:+6.1}°", crate::dsp::wrap(az).to_degrees()), "az", BIG);
        item(format!("{:+5.1}°", el.to_degrees()), "el", BIG);
        match &v.stt {
            _ if sar => {
                item(format!("{:3.0} %", v.sar.map_or(0.0, |m| m.1) * 100.0), if kind.sector() { "sector" } else { "aperture" }, BIG);
                item(format!("{:.1}", u.far(self.map_range(v))), &format!("{} range", u.dist), 20.0);
                item(format!("{:.0}", v.own[2] / FT * u.high), u.alt, 20.0);
                item(format!("{:.0}", v.own_vel[1] / KT * u.far), u.speed, 20.0);
            }
            Some(_) => {
                let r = read.map_or([0.0; 6], |r| r.shown);
                item(format!("{:5.0}", u.height(r[2].max(0.0))), u.alt, BIG);
                item(format!("{:5.1}", u.far(r[3])), u.dist, 20.0);
                item(format!("{:+5.0}", r[4] / KT * u.far), &format!("{} closure", u.speed), 20.0);
                item(format!("{:4.1}", r[5]), "dB SNR", 20.0);
                if let Some(n) = v.id.as_ref().filter(|_| self.c.digital()).and_then(|i| i.name()) {
                    item(n.into(), "type", 20.0);
                }
            }
            None => {
                item(height(v.cursor.1, v.el), &format!("{} beam at {:.0} {}", u.alt, u.far(v.cursor.1), u.dist), BIG);
                if self.c.steer.is_none() {
                    item(format!("{}/{}", self.c.bars - v.bar.min(self.c.bars - 1), self.c.bars), "bar", 20.0);
                    item(format!("{:4.1}", v.frame_s), "s frame", 20.0);
                }
            }
        }
        let used = x;
        // An echo that moves with the ground is probably the ground.
        let still = self.c.mode == self.shown() && v.stt.is_some_and(|s| s.locked() && s.coast < 0.15 && (s.closure - v.vm).abs() < 12.0 * KT);
        let text = if v.message.is_empty() && still { "STATIONARY ECHO" } else { &v.message };
        let mut right = rect.max.x - 10.0;
        let mut release = false;
        if v.stt.is_some() || spot {
            let place = Rect::from_min_max(pos2(right - 70.0, rect.min.y + 14.0), pos2(right, rect.max.y - 14.0));
            right = place.min.x - 14.0;
            let b = egui::Button::new(RichText::new(if !spot { "Unlock" } else if self.c.sar.gimbal < 90.0 { "Release" } else { "Strip" }).color(Color32::WHITE)).fill(SELECT);
            // A child, so that the button does not move the displays below.
            let mut child = ui.new_child(egui::UiBuilder::new().max_rect(place));
            if child.put(place, b).on_hover_text(if spot { "End the image of this place (Esc)" } else { "Release the lock and scan again (Esc)" }).clicked() {
                release = true;
            }
        }
        let t = ui.painter().layout_no_wrap(text.into(), font(13.0), AMBER);
        // Do not write over the values: use the free line at the bottom of the strip.
        let y = if right - t.size().x < used { rect.max.y - t.size().y } else { rect.center().y - t.size().y / 2.0 };
        ui.painter().galley(pos2(right - t.size().x, y), t, AMBER);
        if release {
            self.release();
        }
    }

    fn b_scope(&mut self, ui: &mut Ui, rect: Rect) {
        let Some(v) = self.view.clone() else { return };
        let vs = self.c.mode == Mode::Hprf && self.c.velocity;
        // In a Doppler lock the range is clear, so the live echo can be drawn.
        let low = matches!(self.c.mode, Mode::Pulse | Mode::Lprf);
        let video = low || v.stt.is_some() && !vs;
        let note = if vs { "closure / azimuth" } else if video && self.c.mode == Mode::Pulse && self.c.mti { if v.stt.is_some() { "moving echoes" } else { "video - last scan" } } else if low { "video + plots" } else if video { "echo in the beam" } else { "plots + tracks" };
        let s = Scope::new(ui, rect, if self.sector && !vs { "SECTOR SCOPE" } else { "B-SCOPE" }, note);
        let span = self.c.scan;
        // A velocity search has no range, so it stays a B-scope.
        let fan = (self.sector && !vs).then(|| Fan::new(s.plot, span));
        // The middle of the scope is the middle of the scan.
        let (c, mid) = (self.c, self.c.middle());
        let ax = s.x(mid - span, mid + span);
        let at = |az: f64| ax.at(mid + c.from_middle(az).to_degrees());
        let ay = if vs { s.y(V_AXIS.0 / KT, V_AXIS.1 / KT) } else { s.y(0.0, self.c.scale) };
        // The place of an azimuth and a range (or a closure) on the display.
        let put = |az: f64, y: f64| match &fan {
            Some(f) => f.at(c.from_middle(az).to_degrees(), y / c.scale),
            None => pos2(at(az), ay.at(y)),
        };
        let shown = |y: f64| fan.is_none() || y <= c.scale;
        if let (true, Some(f)) = (video, &fan) {
            let top = if self.c.mode == Mode::Pulse && self.c.mti { 10.0 } else if self.c.mode == Mode::Pulse { 62.0 } else { 34.0 };
            // One point of the display for each pixel of the picture.
            let unit = s.plot.width() / s.w as f32;
            let rows = ((f.r / unit) as usize).max(1);
            let cols: Vec<Vec<f32>> = self.video.as_chunks::<VIDEO_R>().0.iter().map(|c| resample(c, rows)).collect();
            let key = (s.w, s.h, span.to_bits(), cols.len());
            if self.fan_map.0 != key {
                let n = cols.len() as f64;
                let col = |a: f64| (((a + span) / (2.0 * span) * n).max(0.0) as usize).min(cols.len() - 1) as u16;
                let mut map = Vec::with_capacity(s.w * s.h);
                for y in 0..s.h {
                    for x in 0..s.w {
                        let d = s.plot.min + vec2(x as f32 + 0.5, y as f32 + 0.5) * unit - f.apex;
                        let (a, far) = (f64::from(d.x.atan2(-d.y)).to_degrees(), d.length());
                        let row = (far / unit) as usize;
                        if a.abs() > span || row >= rows {
                            map.push([0, 0, u16::MAX]);
                            continue;
                        }
                        // Near the radar a pixel is as wide as many columns: it gets the strongest of them.
                        let half = f64::from(0.5 * unit / far.max(0.5 * unit)).to_degrees();
                        map.push([col(a - half), col(a + half), row as u16]);
                    }
                }
                self.fan_map = (key, map);
            }
            let px = self.fan_map.1.iter().map(|&[a, b, row]| {
                if row == u16::MAX {
                    return Color32::TRANSPARENT;
                }
                let d = cols[usize::from(a)..=usize::from(b)].iter().map(|c| c[usize::from(row)]).fold(f32::NEG_INFINITY, f32::max);
                self.colour(d, 1.0, top)
            });
            let px = px.collect();
            self.pics[0].set(ui, "b", s.w, s.h, px);
            self.pics[0].draw(&s.painter(), s.plot);
        } else if video {
            let top = if self.c.mode == Mode::Pulse && self.c.mti { 10.0 } else if self.c.mode == Mode::Pulse { 62.0 } else { 34.0 };
            // Azimuth columns, then range, both to whole pixels.
            let cols: Vec<Vec<f32>> = self.video.as_chunks::<VIDEO_R>().0.iter().map(|c| resample(c, s.h)).collect();
            let mut px = Vec::with_capacity(s.w * s.h);
            for y in 0..s.h {
                let line: Vec<f32> = cols.iter().map(|c| c[s.h - 1 - y]).collect();
                px.extend(resample(&line, s.w).into_iter().map(|d| self.colour(d, 1.0, top)));
            }
            self.pics[0].set(ui, "b", s.w, s.h, px);
            self.pics[0].draw(&s.painter(), s.plot);
        }
        let bearings = even(mid - span, mid + span, 4, |v| format!("{:+.0}°", if v.abs() > 180.0 { crate::dsp::circ(v, 360.0) } else { v }));
        if fan.is_none() {
            s.x_ticks(ax, &bearings, true);
        }
        let u = self.u;
        let marks = if vs {
            // Round numbers in the shown unit.
            let (a, b, n) = if u == METRIC { (-1000.0, 2000.0, 3) } else { (-500.0, 1500.0, 4) };
            even(a, b, n, |v| format!("{v:.0}")).into_iter().map(|(v, t)| (v / u.far, t)).collect()
        } else {
            even(0.0, self.c.scale, 4, |v| format!("{:.0}", v * u.far))
        };
        let p = s.painter();
        if let Some(f) = &fan {
            // Range arcs, with the range at the left edge of each one.
            let full = span > 179.0;
            for (v, t) in marks.iter().filter(|m| m.0 > 0.0) {
                let k = v / c.scale;
                let line = Stroke::new(1.0, if (k - 1.0).abs() < 1e-9 { LINE } else { GRID });
                if full {
                    p.circle_stroke(f.apex, f.r * k as f32, line);
                } else {
                    p.add(Shape::line(f.arc(k), line));
                }
                if span > 80.0 {
                    p.text(f.at(0.0, k) + vec2(3.0, 2.0), Align2::LEFT_TOP, t, font(10.5), MUTED);
                } else {
                    // A small distance in from the arc: the bearing of the edge is at the corner.
                    p.text(f.at(-span, k) + Fan::dir(-span - 90.0) * 5.0 - Fan::dir(-span) * 9.0, Align2::RIGHT_CENTER, t, font(10.5), MUTED);
                }
            }
            // Bearing lines, with the bearing outside the last arc.
            for (i, (v, t)) in bearings.iter().enumerate() {
                if full && i == 4 {
                    continue;
                }
                let a = v - mid;
                let edge = (i == 0 || i == 4) && !full;
                p.line_segment([f.apex, f.at(a, 1.0)], Stroke::new(1.0, if edge { LINE } else { GRID }));
                let q = f.at(a, 1.0) + Fan::dir(a) * 12.0;
                p.text(pos2(q.x.clamp(s.plot.min.x + 14.0, s.plot.max.x - 14.0), q.y.clamp(s.plot.min.y + 7.0, s.plot.max.y - 7.0)), Align2::CENTER_CENTER, t, font(10.5), MUTED);
            }
        } else {
            s.y_ticks(ay, &marks, true);
        }
        let deg = f64::to_degrees;
        // Plots fade with age.
        for q in &v.plots {
            let y = match (vs, q.range, q.closure) {
                (true, _, Some(c)) => ay.at(c / KT),
                (false, Some(r), _) => ay.at(r / NM),
                _ => continue,
            };
            let age = ((v.time - q.time) / q.life(v.frame_s)) as f32;
            let c = if video { Color32::from_rgb(120, 230, 255) } else { OK };
            // As wide as the angle error (two sigma each side), not as wide as the beam.
            let half = if video { 3.0 } else { (deg(spread(accuracy(q.bw, q.snr_db), q.el)) * 2.0) as f32 / (2.0 * span) as f32 * s.plot.width() };
            let c = c.gamma_multiply((1.0 - age).clamp(0.08, 1.0) * if video { 0.5 } else { 1.0 });
            if let (Some(f), Some(r)) = (&fan, q.range) {
                if !shown(r / NM) {
                    continue;
                }
                // A bar across the bearing line. Its width in degrees gets smaller near the radar.
                let (m, k) = (put(q.az, r / NM), (r / NM / self.c.scale) as f32);
                let side = Fan::dir(self.c.from_middle(q.az).to_degrees() + 90.0) * if video { 3.0 } else { (half * 2.0 * span.to_radians() as f32 * f.r * k / s.plot.width()).max(4.0) };
                p.line_segment([m - side, m + side], Stroke::new(4.0, c));
                continue;
            }
            let r = Rect::from_center_size(pos2(at(q.az), y), vec2(2.0 * half.max(4.0), 4.0));
            p.rect_filled(r, 0.0, c);
        }
        // An analogue tube shows the echoes only. A modern processor adds the track symbols.
        if !vs && (self.skin != Skin::Amber || self.c.modern) {
            for t in &v.tracks {
                let dt = v.time - t.last;
                let pos: [f64; 3] = std::array::from_fn(|i| t.pos[i] + t.vel[i] * dt - v.own[i]);
                let far = |q: [f64; 3]| q[0].hypot(q[1]).hypot(q[2]) / NM;
                let place = |q: [f64; 3]| put(q[0].atan2(q[1]), far(q));
                if !shown(far(pos)) {
                    continue;
                }
                let a = place(pos);
                // Where the target goes in 30 seconds, relative to the radar.
                let b = place(std::array::from_fn(|i| pos[i] + (t.vel[i] - v.own_vel[i]) * 30.0));
                // A colour display shows the class of a track that has a type: red is military.
                let class = match (self.skin, t.kind) {
                    (Skin::Colour, Some((name, _))) if TYPES.iter().position(|x| x.name == name).is_some_and(crate::world::military) => FAULT,
                    (Skin::Colour, Some(_)) => OK,
                    (Skin::Colour, None) => Color32::from_rgb(0xff, 0xd2, 0x3c),
                    _ => Color32::WHITE,
                };
                p.rect_stroke(Rect::from_center_size(a, vec2(12.0, 12.0)), 0.0, Stroke::new(1.0, class), StrokeKind::Middle);
                if v.picked == Some(t.id) {
                    p.rect_stroke(Rect::from_center_size(a, vec2(18.0, 18.0)), 0.0, Stroke::new(2.0, TRACE), StrokeKind::Middle);
                }
                if (a - b).length() < s.plot.width() / 2.0 {
                    p.line_segment([a, b], Stroke::new(1.0, class));
                }
                if v.tracks.len() < 30 {
                    let alt = (pos[2] + v.own[2]) / FT / 1000.0;
                    p.text(a + vec2(9.0, -9.0), Align2::LEFT_CENTER, u.tall(alt), font(10.5), TEXT);
                }
                // NCTR in the scan: the type, or a mark on the track that the radar examines now.
                if let Some((name, _)) = t.kind {
                    p.text(a + vec2(9.0, 4.0), Align2::LEFT_CENTER, name, font(10.5), OK);
                } else if v.typing == Some(t.id) {
                    p.text(a + vec2(9.0, 4.0), Align2::LEFT_CENTER, "?", font(10.5), AMBER);
                }
            }
        }
        if self.truth {
            for t in v.truth.iter().filter(|t| t.look.visible) {
                let y = if vs { t.look.closure / KT } else { t.look.range / NM };
                let q = put(t.look.az, y);
                if shown(y) {
                    cross(&p, q.x, q.y, FAULT);
                }
            }
        }
        if self.hint {
            let mut used = vec![];
            for t in &v.truth {
                let l = t.look;
                let y = if vs { l.closure / KT } else { l.range / NM };
                let place = if l.visible { format!("el {:+.1}°", deg(l.el)) } else { "below horizon".into() };
                hint(&p, s.plot, put(l.az, y), &format!("{} {:.0} {} {place}", t.name(), u.far(l.range), u.dist), &mut used);
            }
        }
        // The line of the beam, and the line of the dish when its motors lost steps.
        let lost = (v.dish.0.lost > 0).then_some((v.dish.0.dish, FAULT));
        for (az, col) in [(v.az, if v.visit { AMBER } else { TRACE })].into_iter().chain(lost) {
            match &fan {
                Some(f) => p.line_segment([f.apex, put(az, c.scale)], Stroke::new(1.0, col)),
                None => p.vline(at(az), s.plot.y_range(), Stroke::new(1.0, col)),
            };
        }
        if let Some(t) = &v.stt {
            let y = if vs { t.closure / KT } else { t.range / NM };
            let c = put(t.az, y);
            let col = if t.hold { TRACE } else if t.coast < 0.15 { OK } else { AMBER };
            p.circle_stroke(c, 9.0, Stroke::new(1.5, col));
            match &fan {
                // The range of the target is an arc.
                Some(f) => drop(p.add(Shape::line(f.arc((y / self.c.scale).min(1.0)), Stroke::new(1.0, col.gamma_multiply(0.35))))),
                None => drop(p.hline(s.plot.x_range(), c.y, Stroke::new(1.0, col.gamma_multiply(0.35)))),
            }
        } else if !vs {
            // Acquisition cursor: two bars.
            let c = put(v.cursor.0, v.cursor.1 / NM);
            // On the sector scope the bars point along the bearing line.
            let up = if fan.is_some() { Fan::dir(self.c.from_middle(v.cursor.0).to_degrees()) } else { vec2(0.0, -1.0) };
            for d in [-6.0, 6.0] {
                let m = c + up.rot90() * d;
                p.line_segment([m - up * 7.0, m + up * 7.0], Stroke::new(1.5, AMBER));
            }
        }
        // Elevation bar, on the right side: -30 to +30 degrees.
        let ey = s.y(-30.0, 30.0).at(deg(v.el));
        p.hline(s.plot.max.x - 8.0..=s.plot.max.x, ey, Stroke::new(2.0, TRACE));
        s.border();
        let plot = s.plot;
        let resp = ui.interact(plot, ui.id().with("b"), Sense::click());
        if let Some(q) = resp.interact_pointer_pos()
            && !vs
        {
            let (az, r) = match &fan {
                Some(f) => {
                    let (a, k) = f.inv(q);
                    (crate::dsp::wrap((mid + a).to_radians()), k * c.scale * NM)
                }
                None => (crate::dsp::wrap(ax.inv(q.x).to_radians()), ay.inv(q.y) * NM),
            };
            if resp.clicked() {
                self.click(ui, &resp, az, r);
            } else if resp.secondary_clicked() {
                self.send(Cmd::Cursor(az, r));
            }
        }
    }

    /// Read and draw a box on a display. It gives the box when the button goes up. A click makes
    /// a small box.
    fn read_box(&mut self, s: &Scope, map: Option<Arc<RdMap>>, az: f64) -> Option<(f64, Rect)> {
        let resp = s.ui.interact(s.plot, s.ui.id().with("box"), Sense::click_and_drag()).on_hover_cursor(egui::CursorIcon::Crosshair);
        let (down, origin, now) = s.ui.input(|i| (i.pointer.primary_down(), i.pointer.press_origin(), i.pointer.latest_pos()));
        let around = |a: egui::Pos2, b: egui::Pos2| {
            let r = Rect::from_two_pos(a, b);
            Rect::from_center_size(r.center(), r.size().max(vec2(16.0, 12.0))).intersect(s.plot)
        };
        if down && self.boxing.is_none() && resp.is_pointer_button_down_on() {
            self.boxing = origin.map(|p| (map, az, p, p));
        }
        let Some((_, az, from, to)) = self.boxing.as_mut() else {
            // A press and a release in one frame.
            return resp.interact_pointer_pos().filter(|_| resp.clicked()).map(|p| (az, around(p, p)));
        };
        // The pointer can leave the window: keep its last place.
        *to = now.unwrap_or(*to);
        let (az, area) = (*az, around(*from, *to));
        if down {
            s.painter().rect(area, 0.0, Color32::from_white_alpha(18), Stroke::new(1.5, Color32::WHITE), StrokeKind::Inside);
            return None;
        }
        self.boxing = None;
        Some((az, area))
    }

    fn range_doppler(&mut self, ui: &mut Ui, rect: Rect) {
        let Some(v) = self.view.clone() else { return };
        // The map stands still while the mouse draws a box on it.
        let shown = self.boxing.as_ref().map_or_else(|| v.rd.clone(), |b| b.0.clone());
        let Some(rd) = shown else {
            // Pulse mode has no Doppler: an A-scope (echo level against range).
            let s = Scope::new(ui, rect, "A-SCOPE", &format!("{}echo level dB / range {}", if rect.width() > 560.0 { "drag a box to lock an echo · " } else { "" }, self.u.dist));
            let (ax, ay) = (s.x(0.0, self.c.scale), s.y(-5.0, 60.0));
            s.x_ticks(ax, &even(0.0, self.c.scale, 4, |v| format!("{:.0}", v * self.u.far)), true);
            s.y_ticks(ay, &even(0.0, 60.0, 4, |v| format!("{v:.0}")), true);
            let line = resample(&v.profile, s.w);
            let step = s.plot.width() / s.w as f32;
            let pts = line.iter().enumerate().map(|(i, d)| pos2(s.plot.min.x + (i as f32 + 0.5) * step, ay.at(f64::from(*d)))).collect();
            s.painter().add(egui::Shape::line(pts, Stroke::new(1.0, TRACE)));
            if let Some(t) = &v.stt {
                s.painter().vline(ax.at(t.range / NM), s.plot.y_range(), Stroke::new(1.0, OK));
            }
            let mut used = vec![];
            // The A-scope shows one direction: mark only the targets that are in the beam.
            let near = |l: &Look| {
                let (across, up) = off_beam((v.az, v.el), l.az, l.el);
                across.abs() < v.hw.bw_az && up.abs() < v.hw.bw_el
            };
            for t in v.truth.iter().filter(|t| self.hint && t.look.visible && near(&t.look)) {
                hint(&s.painter(), s.plot, pos2(ax.at(t.look.range / NM), ay.at(50.0)), &t.name(), &mut used);
            }
            if let Some((az, b)) = self.read_box(&s, None, v.az) {
                let gate = |x: f32| ax.inv(x) * NM / v.wave.gate_m() - 0.5;
                self.send(Cmd::Pick(Box2 { wave: v.wave, az, gates: (gate(b.min.x), gate(b.max.x)), doppler: (0.0, 0.0) }));
            }
            s.border();
            return;
        };
        let w = rd.wave;
        let s = Scope::new(ui, rect, "RANGE-DOPPLER", &format!("{}{} · {} gates × {}", if rect.width() > 560.0 { "drag a box to lock a signal · " } else { "" }, if rd.gates > 200 { format!("{} / folded kHz", self.u.dist) } else { format!("folded {} / kHz", self.u.dist) }, rd.gates, rd.bins));
        // Low PRF: only the gates of the range scale.
        let gates = if rd.gates > 200 { ((self.c.scale * NM / w.gate_m()) as usize).min(rd.gates) } else { rd.gates };
        // LPRF lock: 10 nm around the target. The window moves when the target is 2 nm from its
        // middle, and it stands still while the mouse draws a box.
        let low = rd.gates > 200;
        if self.boxing.is_none() {
            let r = v.stt.filter(|_| low).map(|t| t.range / NM);
            let far = |r: f64| self.rd_middle.is_none_or(|m| (m - r).abs() > 2.0);
            self.rd_middle = r.map(|r| if far(r) { r.round() } else { self.rd_middle.unwrap_or(r) });
        }
        let (first, gates) = match self.rd_middle.filter(|_| low) {
            Some(m) => {
                let gate = |nm: f64| (nm * NM / w.gate_m()).round().max(0.0) as usize;
                let wide = gate(10.0).min(gates);
                let a = gate(m - 5.0).min(gates - wide);
                (a, a + wide)
            }
            None => (0, gates),
        };
        // HPRF: a wide PRF and slow targets, so show only the speeds that a target can have.
        let few = rd.gates < 40;
        let bin = w.prf() / w.pulses as f64;
        let half = if few { (hprf_span(v.hw.lambda) / 2.0).min(w.prf() / 2.0) } else { w.prf() / 2.0 };
        let cut = rd.bins / 2 - ((half / bin).round() as usize).clamp(8, rd.bins / 2);
        let half = (rd.bins / 2 - cut) as f64 * bin / 1e3;
        let old = self.rd_seen.as_ref().is_some_and(|(m, a, b, g, f)| Arc::ptr_eq(m, &rd) && (*a, *b, *g, *f) == (s.w, s.h, self.gain, first));
        if !old {
            let lines: Vec<Vec<f32>> = rd.db.chunks_exact(rd.bins).take(gates).skip(first).map(|r| resample(&r[cut..rd.bins - cut], s.w)).collect();
            let mut px = vec![SCOPE; s.w * s.h];
            let mut col = vec![0f32; gates - first];
            for x in 0..s.w {
                for (c, l) in col.iter_mut().zip(&lines) {
                    *c = l[x];
                }
                // The few HPRF gates are blocks, because there is nothing between them.
                let rows = if few { (0..s.h).map(|y| col[y * gates / s.h]).collect() } else { resample(&col, s.h) };
                for (y, d) in rows.into_iter().enumerate() {
                    px[(s.h - 1 - y) * s.w + x] = self.colour(d, 0.0, 48.0);
                }
            }
            self.pics[1].set(ui, "rd", s.w, s.h, px);
            self.rd_seen = Some((rd.clone(), s.w, s.h, self.gain, first));
        }
        self.pics[1].draw(&s.painter(), s.plot);
        let (bottom, top) = (first as f64 * w.gate_m() / NM, gates as f64 * w.gate_m() / NM);
        let (ax, ay) = (s.x(-half, half), s.y(bottom, top));
        s.x_ticks(ax, &even(-half, half, 4, |v| if half < 5.0 { format!("{v:+.2}") } else { format!("{v:+.0}") }), false);
        s.y_ticks(ay, &even(bottom, top, 4, |v| if top < 1.0 { format!("{:.2}", v * self.u.far) } else { format!("{:.1}", v * self.u.far) }), false);
        let p = s.painter();
        if few {
            for g in 1..gates {
                p.hline(s.plot.x_range(), ay.at(g as f64 * w.gate_m() / NM), Stroke::new(1.0, GRID));
            }
            // The receiver is off during the pulse.
            let y = ay.at(w.tx as f64 / 2.0 * w.gate_m() / NM);
            p.text(pos2(s.plot.min.x + 8.0, y), Align2::LEFT_CENTER, "transmitter on", font(10.5), MUTED);
        }
        let spot = |range: f64, rel: f64| {
            // The picture shows gate and filter n from n to n + 1.
            let f = (circ(2.0 * rel / v.hw.lambda, w.prf()) + bin / 2.0) / 1e3;
            pos2(ax.at(f), ay.at((w.fold(range) + 0.5) * w.gate_m() / NM))
        };
        if self.truth {
            for t in v.truth.iter().filter(|t| t.look.visible) {
                let c = spot(t.look.range, t.clutter_rel);
                p.circle_stroke(c, 6.0, Stroke::new(1.0, FAULT));
            }
        }
        if self.hint {
            let mut used = vec![];
            for t in v.truth.iter().filter(|t| t.look.visible) {
                hint(&p, s.plot, spot(t.look.range, t.clutter_rel), &t.name(), &mut used);
            }
        }
        // The live marker does not agree with a map that stands still.
        if let Some(t) = v.stt.as_ref().filter(|_| self.boxing.is_none()) {
            let r = Rect::from_center_size(spot(t.range, t.closure - v.vm), vec2(16.0, 12.0));
            p.rect_stroke(r, 0.0, Stroke::new(1.0, OK), StrokeKind::Middle);
        }
        for x in [-v.notch, v.notch] {
            // LPRF uses the notch only at the ranges where the beam sees the ground.
            for (a, b) in &v.notch_gates {
                let y = |g: usize| ay.at((g as f64 * w.gate_m() / NM).clamp(bottom, top));
                p.vline(ax.at(x / 1e3), y(*b)..=y(*a), Stroke::new(1.0, TRACE.gamma_multiply(0.5)));
            }
        }
        if let Some((az, b)) = self.read_box(&s, Some(rd.clone()), v.az) {
            let gate = |y: f32| ay.inv(y) * NM / w.gate_m() - 0.5;
            let hz = |x: f32| ax.inv(x) * 1e3 - bin / 2.0;
            self.send(Cmd::Pick(Box2 { wave: w, az, gates: (gate(b.max.y), gate(b.min.y)), doppler: (hz(b.min.x), hz(b.max.x)) }));
        }
        s.border();
    }

    /// Height against range: the beam, the hills below it, and the targets.
    fn height(&mut self, ui: &mut Ui, rect: Rect) {
        let Some(v) = self.view.clone() else { return };
        let ground = self.c.platform == Platform::Ground;
        // Where the radar believes that the beam is.
        let (az, el) = if ground { (v.dish.0.count, v.dish.1.count) } else { (v.az, v.el) };
        let deg = f64::to_degrees;
        let s = Scope::new(ui, rect, "", &format!("{} / distance {} · beam at {:+.0}°", if self.u == METRIC { "height km" } else { "thousand ft" }, self.u.dist, deg(crate::dsp::wrap(az))));
        self.side_titles(ui, rect);
        let scale = self.c.scale;
        let top = if scale <= 20.0 { 20.0 } else if scale <= 40.0 { 30.0 } else if scale <= 80.0 { 40.0 } else { 50.0 };
        // A high target or a steep beam needs a taller display.
        let tall = |h: f64| h / FT / 1000.0 > top;
        let steep = el > 30f64.to_radians() || v.tracks.iter().any(|t| tall(t.pos[2])) || v.stt.is_some_and(|t| tall(v.own[2] + t.range * t.el.sin()));
        let top = if steep { 70.0 } else { top };
        let (ax, ay) = (s.x(0.0, scale), s.y(-0.03 * top, top));
        let u = self.u;
        s.x_ticks(ax, &even(0.0, scale, 4, |v| format!("{:.0}", v * u.far)), true);
        let heights = if u == METRIC {
            let step = if top > 50.0 { 5.0 } else if top > 20.0 { 3.0 } else { 2.0 };
            (0..12).map(|i| f64::from(i) * step).map(|km| (km / u.high, format!("{km:.0}"))).filter(|t| t.0 <= top).collect()
        } else {
            even(0.0, top, (top / 10.0) as usize, |v| format!("{v:.0}"))
        };
        s.y_ticks(ay, &heights, true);
        let p = s.painter();
        // Height over the curved ground at a slant range and an elevation, thousand feet.
        let high = |r: f64, el: f64| (v.own[2] + r * el.sin() + (r * el.cos()).powi(2) / (2.0 * RE)) / FT / 1000.0;
        let n = 64;
        let range = |i: usize| scale * NM * i as f64 / n as f64;
        let half = v.hw.bw_el / 2.0;
        let mut beam = egui::Mesh::default();
        for i in 0..=n {
            for e in [el - half, el + half] {
                beam.colored_vertex(pos2(ax.at(range(i) * e.cos() / NM), ay.at(high(range(i), e))), TRACE.gamma_multiply(0.22));
            }
        }
        for i in 0..n as u32 {
            beam.add_triangle(2 * i, 2 * i + 1, 2 * i + 2);
            beam.add_triangle(2 * i + 1, 2 * i + 2, 2 * i + 3);
        }
        p.add(egui::Shape::mesh(beam));
        let centre = (0..=n).map(|i| pos2(ax.at(range(i) * el.cos() / NM), ay.at(high(range(i), el)))).collect();
        p.add(egui::Shape::line(centre, Stroke::new(1.0, TRACE)));
        // The ground in the direction of the beam, one column for each pixel.
        let px = s.plot.width() / s.w as f32;
        for i in 0..s.w {
            let x = s.plot.min.x + (i as f32 + 0.5) * px;
            let r = ax.inv(x) * NM;
            let h = if ground { crate::clutter::hill(v.own[0] + r * az.sin(), v.own[1] + r * az.cos()) / FT / 1000.0 } else { 0.0 };
            let y = ay.at(h);
            p.vline(x, y..=s.plot.max.y, Stroke::new(px, Color32::from_rgb(0x3a, 0x33, 0x22)));
            p.vline(x, y..=y + 1.5, Stroke::new(px, AMBER));
        }
        // Echoes of the last scan.
        if self.c.mode != Mode::Pulse {
            for q in &v.plots {
                if let Some(r) = q.range {
                    let age = ((v.time - q.time) / q.life(v.frame_s)) as f32;
                    p.circle_filled(pos2(ax.at(r * q.el.cos() / NM), ay.at(high(r, q.el))), 2.0, OK.gamma_multiply((1.0 - age).clamp(0.08, 1.0)));
                }
            }
        }
        for t in &v.tracks {
            let dt = v.time - t.last;
            let pos: [f64; 3] = std::array::from_fn(|i| t.pos[i] + t.vel[i] * dt);
            let (x, y) = (pos[0] - v.own[0], pos[1] - v.own[1]);
            // A track that is not in the direction of the beam is grey.
            let here = crate::dsp::wrap(x.atan2(y) - az).abs() < spread(v.hw.bw_az, el);
            let c = if here { Color32::WHITE } else { MUTED };
            let kft = pos[2] / FT / 1000.0;
            let at = pos2(ax.at(x.hypot(y) / NM), ay.at(kft));
            p.rect_stroke(Rect::from_center_size(at, vec2(12.0, 12.0)), 0.0, Stroke::new(1.0, c), StrokeKind::Middle);
            if v.tracks.len() < 30 && v.stt.is_none() {
                p.text(at + vec2(10.0, -9.0), Align2::LEFT_CENTER, format!("{:.1}", kft * u.high), font(10.5), c);
            }
        }
        if let Some(t) = &v.stt {
            let kft = high(t.range, t.el);
            let at = pos2(ax.at(t.range * t.el.cos() / NM), ay.at(kft));
            let c = if t.hold { TRACE } else if t.coast < 0.15 { OK } else { AMBER };
            p.vline(at.x, s.plot.y_range(), Stroke::new(1.0, c.gamma_multiply(0.35)));
            p.circle_stroke(at, 9.0, Stroke::new(1.5, c));
            p.text(at + vec2(13.0, -10.0), Align2::LEFT_CENTER, format!("{:.0} {}", u.height(kft * 1000.0 * FT), u.alt), font(11.0), Color32::WHITE);
        }
        let mut used = vec![];
        for t in v.truth.iter().filter(|t| t.look.visible) {
            let at = pos2(ax.at(t.look.range * t.look.el.cos() / NM), ay.at(high(t.look.range, t.look.el)));
            if self.truth {
                cross(&p, at.x, at.y, FAULT);
            }
            if self.hint {
                hint(&p, s.plot, at, &t.name(), &mut used);
            }
        }
        s.border();
    }

    fn waterfall(&mut self, ui: &mut Ui, rect: Rect, dt: f32) {
        let Some(v) = self.view.clone() else { return };
        let sar = self.c.mapping();
        let range = self.wf_range || self.shown() == Mode::Pulse && !sar;
        let low = matches!(self.shown(), Mode::Pulse | Mode::Lprf);
        let title = if range { "RANGE WATERFALL" } else { "DOPPLER WATERFALL" };
        let what = if sar { "after presum" } else if v.stt.is_some() && !range { "tracked gate" } else { "all gates" };
        let s = Scope::new(ui, rect, title, &format!("{} · {what}", if range { self.u.dist } else { "kHz" }));
        // Rows come in groups (one CPI): give them out at a steady rate.
        if !self.c.paused {
            let trim = 1.0 + (self.pending.len() as f32 - 9.0) * 0.02;
            self.owed += dt * 60.0 * trim.clamp(0.5, 2.0);
            while self.owed >= 1.0 {
                self.owed -= 1.0;
                if let Some(r) = self.pending.pop_front() {
                    self.rows.push_front(r);
                }
            }
        }
        self.rows.truncate(s.h);
        let mut px = Vec::with_capacity(s.w * s.h);
        // Near ground clutter is much stronger for the ground radar.
        let top = if sar { 36.0 } else if self.c.platform == Platform::Ground { 72.0 } else { 50.0 };
        let mut last: Option<(*const Vec<f32>, usize)> = None;
        for r in &self.rows {
            let d = if range { &r.range } else { &r.doppler };
            // The same CPI again: copy the pixels.
            if let Some((q, o)) = last
                && std::ptr::eq(q, Arc::as_ptr(d))
            {
                px.extend_from_within(o..o + s.w);
                continue;
            }
            last = Some((Arc::as_ptr(d), px.len()));
            px.extend(resample(d, s.w).into_iter().map(|d| self.colour(d, 3.0, top)));
        }
        px.resize(s.w * s.h, self.pal[0]);
        self.pics[2].set(ui, "wf", s.w, s.h, px);
        self.pics[2].draw(&s.painter(), s.plot);
        if range && sar {
            s.x_ticks(s.x(0.0, 1.0), &[(0.0, "near".into()), (0.96, "far".into())], false);
        } else if range {
            let top = if low { self.c.scale } else { v.wave.ru() / NM };
            s.x_ticks(s.x(0.0, top), &even(0.0, top, 4, |v| if top < 1.0 { format!("{:.2}", v * self.u.far) } else { format!("{:.0}", v * self.u.far) }), false);
        } else {
            let half = v.wf_span / 2e3;
            let ax = s.x(-half, half);
            s.x_ticks(ax, &even(-half, half, 4, |v| if half < 5.0 { format!("{v:+.2}") } else { format!("{v:+.0}") }), false);
            // A box around the line of the locked target, as on the range-Doppler map.
            if let Some(t) = v.stt.as_ref().filter(|t| !sar && !t.hold) {
                let f = circ(2.0 * (t.closure - v.vm) / v.hw.lambda, v.wave.prf()) / 1e3;
                if f.abs() < half {
                    let r = Rect::from_center_size(pos2(ax.at(f), s.plot.center().y), vec2(16.0, s.plot.height() - 1.0));
                    s.painter().rect_stroke(r, 0.0, Stroke::new(1.0, OK.gamma_multiply(0.7)), StrokeKind::Middle);
                }
            }
        }
        let secs = s.h as f64 / 60.0;
        s.y_ticks(Axis(0.0, secs, s.plot.min.y, s.plot.max.y), &even(0.0, secs, 2, |v| format!("{v:.1} s")), false);
        s.border();
    }

    /// Ctrl and the arrow keys move the middle of the scan and the tilt. SAR: the range.
    fn steer_boresight(&mut self, ui: &Ui, x: f64, y: f64, dt: f64) {
        if x == 0.0 && y == 0.0 {
            self.owed_move = (0.0, 0.0);
            return;
        }
        let c = &mut self.c;
        // The sliders round to their steps, so keep the rest for the next frame.
        let take = |owed: f64, speed: f64, step: f64| {
            let whole = ((owed + speed * dt) / step).trunc() * step;
            (whole, owed + speed * dt - whole)
        };
        let (mut a, mut b) = self.owed_move;
        if c.mapping() {
            let d;
            (d, b) = take(b, 6.0 * y, 0.5);
            c.sar.range = (c.sar.range + d).clamp(5.0, 40.0);
            if c.sar.kind.patch() {
                let (d, limit) = (take(a, 20.0 * x, 1.0), c.sar.kind.aim_limit(c.sar.gimbal));
                a = d.1;
                c.sar.aim = (c.sar.aim + d.0).clamp(-limit, limit);
            }
        } else {
            let (limit, ground) = (c.centre_limit(), c.platform == Platform::Ground);
            let (d, e);
            (d, a) = take(a, 30.0 * x, 1.0);
            (e, b) = take(b, 12.0 * y, 0.5);
            // A dish on the ground can go around.
            c.centre = if limit >= 180.0 { circ(c.middle() + d, 360.0) } else { (c.middle() + d).clamp(-limit, limit) };
            let (lo, hi) = if ground { (-2.0, 85.0) } else { (-15.0, 20.0) };
            c.tilt = (c.tilt + e).clamp(lo, hi);
        }
        self.owed_move = (a, b);
        ui.ctx().request_repaint();
    }

    /// Lowest and highest elevation of a beam that the user steers, degrees.
    fn steer_limits(&self) -> (f64, f64) {
        if self.c.platform == Platform::Ground { (-2.0, 85.0) } else { (-60.0, 60.0) }
    }

    /// Point the beam there, but not off the scope or past the gimbal limit.
    fn steer_to(&mut self, az: f64, el: f64) {
        let (lo, hi) = self.steer_limits();
        let c = &mut self.c;
        let az = if c.scan >= 180.0 { circ(az, 360.0) } else { c.middle() + circ(az - c.middle(), 360.0).clamp(-c.scan, c.scan) };
        let el = el.clamp(lo, hi);
        if !c.past_gimbal(az.to_radians(), el.to_radians()) {
            c.steer = Some((az, el));
        }
    }

    /// Manual steering starts where the beam is now.
    fn set_steer(&mut self, on: bool) {
        self.c.steer = None;
        if on {
            let (az, el) = self.view.as_ref().map_or((0.0, 0.0), |v| v.stt.map_or((v.az, v.el), |s| (s.az, s.el)));
            self.c.steer = Some((self.c.middle(), 0.0));
            self.steer_to(az.to_degrees(), el.to_degrees());
        }
    }

    /// Manual steering: the arrow keys move the beam, slowly with Shift. Enter locks the target in it.
    fn steer_beam(&mut self, ui: &Ui, (x, y): (f64, f64), slow: bool, enter: bool, dt: f64) {
        let Some((az, el)) = self.c.steer else { return };
        if let Some(s) = self.view.as_ref().and_then(|v| v.stt) {
            // After the lock, the beam stays where the target was.
            self.steer_to(s.az.to_degrees(), s.el.to_degrees());
            return;
        }
        if x != 0.0 || y != 0.0 {
            // Some beam widths in each second: a narrow beam must not jump over a target.
            let hw = self.c.beams()[0];
            let speed = |bw: f64| (5.0 * bw.to_degrees()).clamp(2.0, 25.0) * dt * if slow { 0.2 } else { 1.0 };
            let across = speed(hw.bw_az) / el.to_radians().cos().max(0.1);
            self.steer_to(az + x * across, el + y * speed(hw.bw_el));
            ui.ctx().request_repaint();
        }
        if enter {
            self.send(Cmd::LockBeam);
        }
    }

    /// The arrow keys move the cursor of the B-scope, slowly with Shift. Enter locks there.
    fn steer(&mut self, ui: &Ui) {
        let Some(v) = &self.view else { return };
        let (x, y, slow, enter, dt) = ui.input(|i| {
            let k = |a, b| f64::from(i8::from(i.key_down(a)) - i8::from(i.key_down(b)));
            let (x, y) = (k(Key::ArrowRight, Key::ArrowLeft), k(Key::ArrowUp, Key::ArrowDown));
            (x, y, i.modifiers.shift, i.key_pressed(Key::Enter), f64::from(i.stable_dt.min(0.1)))
        });
        if self.c.steer.is_some() && !self.c.mapping() {
            self.cursor = None;
            self.steer_beam(ui, (x, y), slow, enter, dt);
            return;
        }
        if ui.input(|i| i.modifiers.ctrl) {
            self.cursor = None;
            self.steer_boresight(ui, x, y, dt * if slow { 0.2 } else { 1.0 });
            return;
        }
        // The ground map has its own cursor.
        if self.c.mapping() {
            return;
        }
        // The view is late, so the keys work on their own copy.
        let (mut az, mut r) = self.cursor.unwrap_or(v.cursor);
        if x != 0.0 || y != 0.0 {
            // From one side to the other in four seconds.
            let k = dt * if slow { 0.05 } else { 0.25 };
            let span = self.c.scan.to_radians();
            az += x * k * 2.0 * span;
            az = if self.c.scan >= 180.0 { crate::dsp::wrap(az) } else { crate::dsp::wrap(self.c.middle().to_radians() + self.c.from_middle(az).clamp(-span, span)) };
            r = (r + y * k * self.c.scale * NM).clamp(0.2 * NM, self.c.scale * NM);
            self.cursor = Some((az, r));
            self.send(Cmd::Cursor(az, r));
            ui.ctx().request_repaint();
        } else {
            self.cursor = None;
        }
        if enter {
            self.send(if slow { Cmd::Hold(az, r) } else { Cmd::Lock(az, r) });
        }
    }

    fn keys(&mut self, ui: &Ui) {
        // A slider keeps the keyboard after a click. Give it back, but not from a text field.
        let ctx = ui.ctx();
        if ui.input(|i| i.pointer.any_released())
            && !ctx.text_edit_focused()
            && let Some(id) = ctx.memory(|m| m.focused())
        {
            ctx.memory_mut(|m| m.surrender_focus(id));
        }
        if ctx.egui_wants_keyboard_input() {
            return;
        }
        self.steer(ui);
        let hit = |k| ui.input(|i| i.key_pressed(k));
        for (k, m) in [(Key::Num1, Mode::Pulse), (Key::Num2, Mode::Hprf), (Key::Num3, Mode::Mprf), (Key::Num4, Mode::Lprf)] {
            if hit(k) {
                self.set_mode(m);
            }
        }
        if hit(Key::Num5) {
            self.set_sar();
        }
        if hit(Key::Escape) {
            self.release();
        }
        if hit(Key::N) {
            // ID, map, height, and again.
            if self.shows_id() {
                (self.id_side, self.map_side) = (false, true);
            } else if self.map_side {
                self.map_side = false;
            } else {
                (self.id_side, self.map_side) = (true, true);
            }
        }
        if hit(Key::R) && self.has_id() {
            self.isar_page = !self.isar_page;
        }
        if hit(Key::F1) {
            self.help = !self.help;
        }
        if hit(Key::L) {
            self.send(Cmd::LockBest);
        }
        if hit(Key::Space) {
            self.c.paused = !self.c.paused;
        }
        if hit(Key::M) {
            self.mix.mute = !self.mix.mute;
        }
        if hit(Key::T) {
            self.truth = !self.truth;
        }
        if hit(Key::I) {
            self.c.mti = !self.c.mti && self.c.digital();
        }
        if hit(Key::P) {
            self.c.auto_prf = !self.c.auto_prf && self.c.can_change_prf();
        }
        if hit(Key::S) && !self.c.mapping() {
            self.set_steer(self.c.steer.is_none());
        }
        if hit(Key::H) {
            self.hint = !self.hint;
        }
    }

    fn screenshot(&mut self, ctx: &egui::Context) {
        let Some(path) = self.opt.shot.clone() else { return };
        let image = ctx.input(|i| {
            i.raw.events.iter().find_map(|e| match e {
                egui::Event::Screenshot { image, .. } => Some(image.clone()),
                _ => None,
            })
        });
        if let Some(image) = image {
            let rgba: Vec<u8> = image.pixels.iter().flat_map(|c| c.to_array()).collect();
            if let Err(e) = image::save_buffer(&path, &rgba, image.size[0] as u32, image.size[1] as u32, image::ColorType::Rgba8) {
                eprintln!("cannot save {}: {e}", path.display());
            }
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        } else if self.asked.is_none() && self.started.elapsed().as_secs_f32() >= self.opt.after {
            ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(egui::UserData::default()));
            self.asked = Some(Instant::now());
        } else if self.asked.is_some_and(|t| t.elapsed().as_secs() > 3) {
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
    }
}

impl eframe::App for App {
    fn logic(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        if self.saved.1.elapsed().as_secs_f32() > 2.0 {
            self.keep();
        }
        if let Some(v) = self.sh.view.lock().unwrap().take() {
            self.view = Some(v);
            self.video.copy_from_slice(&self.sh.video.lock().unwrap());
        }
        // The HPRF axis changes with the band also.
        let span = self.view.as_ref().map_or(0.0, |v| v.wf_span);
        let key = (self.shown(), if self.c.mapping() { 1 + self.c.sar.kind as u64 } else { self.c.scale.to_bits() }, span.to_bits());
        if key != self.wf_mode {
            // The axis changes: start the waterfall again.
            self.wf_mode = key;
            self.rows.clear();
            self.pending.clear();
            self.sh.rows.lock().unwrap().clear();
        }
        let out = std::mem::take(&mut *self.sh.sar.lock().unwrap());
        self.ground.take(out);
        self.pending.extend(self.sh.rows.lock().unwrap().drain(..));
        if self.view.is_some()
            && let Some((ft, nm)) = self.opt.fighter.take()
        {
            self.send(Cmd::Spawn(ft * FT, nm * NM, self.kind, self.way()));
        }
        self.clock = ctx.input(|i| i.time);
        let picked = self.view.as_ref().and_then(|v| v.picked);
        if self.picked.0 != picked {
            // Wait for a possible second click: the ID display takes the place of the map.
            self.picked = (picked, self.clock + 0.4);
            self.id_side |= picked.is_some();
        }
        if let Some(t) = self.opt.lock
            && !self.locked
            && self.started.elapsed().as_secs_f32() > t
        {
            self.locked = true;
            self.send(self.opt.place.unwrap_or(Cmd::LockBest));
        }
        self.screenshot(ctx);
        ctx.request_repaint();
    }

    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        if !self.select {
            self.keys(ui);
        }
        let dt = ui.input(|i| i.stable_dt).min(0.1);
        let plain = |fill: Color32, m: i8| Frame::new().fill(fill).inner_margin(Margin::same(m));
        egui::Panel::top("top").frame(plain(BAR, 6)).show(ui, |ui| {
            self.bar(ui);
        });
        about::window(ui.ctx(), &mut self.about);
        if self.select {
            egui::CentralPanel::default().frame(plain(BG, 10)).show(ui, |ui| self.selection(ui));
            *self.sh.controls.lock().unwrap() = self.c;
            return;
        }
        egui::Panel::left("settings").frame(plain(BG, 8)).resizable(false).exact_size(286.0).show(ui, |ui| {
            egui::Panel::bottom("dish").frame(plain(BG, 0)).resizable(false).show_separator_line(false).show(ui, |ui| self.small_dish(ui));
            self.settings(ui);
        });
        egui::CentralPanel::default().frame(plain(BG, 6)).show(ui, |ui| {
            self.strip(ui);
            let r = ui.available_rect_before_wrap();
            self.skinned(ui, r, dt);
        });
        self.keys_window(ui.ctx());
        *self.sh.controls.lock().unwrap() = self.c;
        *self.sh.mix.lock().unwrap() = self.mix;
    }

    fn on_exit(&mut self, _gl: Option<&eframe::glow::Context>) {
        self.keep();
        self.sh.quit.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

impl App {
    /// The displays in `r`. It gives the place of each one, and if its bezel has buttons.
    fn scopes(&mut self, ui: &mut Ui, r: Rect, dt: f32) -> Vec<(Rect, bool)> {
        self.ground.keep = self.tint() == skin::KEEP;
        let mut frames = vec![];
        // A display with a bezel is smaller than its place.
        let mut cut = |app: &Self, outer: Rect, keys: bool| {
            if app.skin.bezel() {
                frames.push((outer, keys));
            }
            app.inside(outer, keys)
        };
        let c = r.center();
        let gap = 2.0;
        if self.c.mapping() {
            // A large image, with the map and the waterfall beside it.
            let x = (r.min.x + r.width() * 0.66).round();
            let q = cut(self, Rect::from_min_max(r.min, pos2(x - gap, r.max.y)), true);
            self.sar_image(ui, q, dt);
            let q = cut(self, Rect::from_min_max(pos2(x + gap, r.min.y), pos2(r.max.x, c.y - gap)), false);
            self.map(ui, q);
            let mut low = c.y + gap;
            if self.moving() {
                let y = (c.y + (r.max.y - c.y) * 0.5).round();
                let q = cut(self, Rect::from_min_max(pos2(x + gap, low), pos2(r.max.x, y - gap)), false);
                self.movers_panel(ui, q);
                low = y + gap;
            }
            let q = cut(self, Rect::from_min_max(pos2(x + gap, low), r.max), false);
            self.waterfall(ui, q, dt);
            return frames;
        }
        if self.isar_page && self.has_id() {
            let q = cut(self, r, false);
            self.id_page(ui, q);
            return frames;
        }
        let q = cut(self, Rect::from_min_max(r.min, c - vec2(gap, gap)), true);
        self.b_scope(ui, q);
        let q = cut(self, Rect::from_min_max(pos2(c.x + gap, r.min.y), pos2(r.max.x, c.y - gap)), false);
        self.range_doppler(ui, q);
        let side = cut(self, Rect::from_min_max(pos2(r.min.x, c.y + gap), pos2(c.x - gap, r.max.y)), false);
        if self.shows_id() {
            self.id_panel(ui, side);
        } else if self.map_side {
            self.map(ui, side);
        } else {
            self.height(ui, side);
        }
        let q = cut(self, Rect::from_min_max(c + vec2(gap, gap), r.max), false);
        self.waterfall(ui, q, dt);
        frames
    }
}

pub fn run(opt: Options) -> eframe::Result {
    let size = opt.size.unwrap_or([1440.0, 900.0]);
    let native = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size(size).with_min_inner_size([1060.0, 640.0]).with_title("DecRADAR"),
        ..Default::default()
    };
    eframe::run_native("DecRADAR", native, Box::new(|cc| Ok(Box::new(App::new(cc, opt)))))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn units_convert() {
        assert_eq!(METRIC.far(NM).to_string(), "1.852");
        assert_eq!((METRIC.height(20_000.0 * FT), AVIATION.height(20_000.0 * FT)), (6100.0, 20_000.0));
        // A change to metric and back gives the same scale, and no scale is above the aviation one.
        for (nm, _) in AVIATION.scales() {
            let m = METRIC.scale(nm);
            assert!(m <= nm && m > 0.9 * nm);
            assert_eq!(AVIATION.scale(m), nm);
        }
    }
}
