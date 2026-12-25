//! The window: settings, lock strip, B-scope, range-Doppler map, PRF blind zones and
//! waterfall. The look is the DecSAT look. Each picture has one texel for one physical
//! pixel (see `dsp::resample`), so nothing aliases.

use crate::dsp::{circ, resample};
use crate::engine::{Cmd, Controls, RdMap, VIDEO_AZ, VIDEO_R, View, WfRow};
use crate::sim::{Mix, Shared};
use crate::wave::{MPRF_NEED, Mode};
use crate::world::{FT, KT, NM, Platform, Scenario, Turn};
use eframe::egui::{
    self, Align2, Color32, ColorImage, CornerRadius, FontFamily, FontId, Frame, Key, Margin, Painter, Rect, RichText, Sense, Stroke,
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
/// Velocity axis of the B-scope (velocity search) and of the blind zone chart, m/s.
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
    pub shot: Option<PathBuf>,
    pub after: f32,
    /// Lock the best track after this time, seconds.
    pub lock: Option<f32>,
    pub seed: u64,
    pub size: Option<[f32; 2]>,
}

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
        if let Some(t) = &self.tex {
            p.image(t.id(), r, Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)), Color32::WHITE);
        }
    }
}

struct App {
    sh: Arc<Shared>,
    thread: Option<std::thread::JoinHandle<()>>,
    c: Controls,
    mix: Mix,
    truth: bool,
    gain: f32,
    wf_range: bool,
    view: Option<View>,
    video: Vec<f32>,
    pal: Vec<Color32>,
    rows: VecDeque<WfRow>,
    pending: VecDeque<WfRow>,
    owed: f32,
    wf_mode: (Mode, u64),
    pics: [Picture; 4],
    rd_seen: Option<(Arc<RdMap>, usize, usize, f32)>,
    opt: Options,
    started: Instant,
    asked: Option<Instant>,
    locked: bool,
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

fn even(a: f64, b: f64, n: usize, f: impl Fn(f64) -> String) -> Vec<(f64, String)> {
    (0..=n).map(|i| a + (b - a) * i as f64 / n as f64).map(|v| (v, f(v))).collect()
}

fn cross(p: &Painter, x: f32, y: f32, c: Color32) {
    let s = Stroke::new(1.0, c);
    p.line_segment([pos2(x - 4.0, y - 4.0), pos2(x + 4.0, y + 4.0)], s);
    p.line_segment([pos2(x - 4.0, y + 4.0), pos2(x + 4.0, y - 4.0)], s);
}

impl App {
    fn new(cc: &eframe::CreationContext, opt: Options) -> Self {
        style(&cc.egui_ctx);
        let sh = Shared::new(opt.controls, opt.mix);
        let s = sh.clone();
        let seed = opt.seed;
        let thread = std::thread::Builder::new().name("radar".into()).spawn(move || crate::sim::run(s, seed)).ok();
        Self {
            sh,
            thread,
            c: opt.controls,
            mix: opt.mix,
            truth: opt.truth,
            gain: 0.0,
            wf_range: false,
            view: None,
            video: vec![0.0; VIDEO_AZ * VIDEO_R],
            pal: palette(),
            rows: VecDeque::new(),
            pending: VecDeque::new(),
            owed: 0.0,
            wf_mode: (opt.controls.mode, 0),
            pics: Default::default(),
            rd_seen: None,
            opt,
            started: Instant::now(),
            asked: None,
            locked: false,
        }
    }

    fn send(&self, c: Cmd) {
        self.sh.cmds.lock().unwrap().push(c);
    }

    fn colour(&self, db: f32, lo: f32, hi: f32) -> Color32 {
        self.pal[(((db + self.gain - lo) / (hi - lo)).clamp(0.0, 1.0) * 255.0) as usize]
    }

    fn settings(&mut self, ui: &mut Ui) {
        heading(ui, "MODE");
        choice(ui, "", &mut self.c.mode, &[(Mode::Pulse, "Pulse"), (Mode::Hprf, "HPRF"), (Mode::Mprf, "MPRF"), (Mode::Lprf, "LPRF")]);
        if self.c.mode == Mode::Hprf {
            choice(ui, "Search", &mut self.c.velocity, &[(false, "Range (FM)"), (true, "Velocity")]);
        }
        heading(ui, "RADAR");
        let old = self.c.platform;
        choice(ui, "", &mut self.c.platform, &[(Platform::Airborne, "Airborne"), (Platform::Ground, "Ground dish")]);
        if old != self.c.platform {
            let ground = self.c.platform == Platform::Ground;
            self.c.tilt = if ground { 3.0 } else { 0.0 };
            self.c.scan = if ground { 180.0 } else { 60.0 };
            self.c.bars = if ground { 1 } else { 2 };
        }
        ui.horizontal(|ui| {
            tag(ui, "Scenario");
            let name = Scenario::ALL.iter().find(|s| s.0 == self.c.scenario).unwrap().1;
            egui::ComboBox::from_id_salt("scenario").width(150.0).selected_text(name).show_ui(ui, |ui| {
                for (s, n) in Scenario::ALL {
                    ui.selectable_value(&mut self.c.scenario, s, n);
                }
            });
        });
        choice(ui, "Scale nm", &mut self.c.scale, &[(20.0, "20"), (40.0, "40"), (80.0, "80"), (160.0, "160")]);
        choice(ui, "Scan", &mut self.c.scan, &[(20.0, "±20°"), (60.0, "±60°"), (180.0, "360°")]);
        choice(ui, "Bars", &mut self.c.bars, &[(1, "1"), (2, "2"), (4, "4")]);
        slide(ui, "Tilt", &mut self.c.tilt, -15.0..=20.0, 0.5, "°");
        if self.c.platform == Platform::Airborne {
            slide(ui, "Altitude", &mut self.c.alt, 1000.0..=45_000.0, 500.0, " ft");
            slide(ui, "Speed", &mut self.c.speed, 100.0..=900.0, 10.0, " kt");
        } else {
            heading(ui, "DISH STEPPERS");
            let d = &mut self.c.drive;
            choice(ui, "Gear", &mut d.gear, &[(18.0, "18:1"), (36.0, "36:1"), (72.0, "72:1")]);
            choice(ui, "Microstep", &mut d.micro, &[(1.0, "1"), (2.0, "2"), (8.0, "8")]);
            slide(ui, "Max speed", &mut d.speed, 5.0..=180.0, 1.0, "°/s");
            slide(ui, "Accel", &mut d.accel, 20.0..=800.0, 10.0, "°/s²");
            self.dish(ui);
        }
        heading(ui, "TARGET");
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
        heading(ui, "SOUND");
        let mut v = (f64::from(self.mix.volume) * 100.0).round();
        slide(ui, "Volume", &mut v, 0.0..=100.0, 1.0, " %");
        self.mix.volume = v as f32 / 100.0;
        level(ui, "Echo", &mut self.mix.echo);
        level(ui, "PRF tone", &mut self.mix.tone);
        if self.c.platform == Platform::Ground {
            level(ui, "Motors", &mut self.mix.motor);
        }
        let div = self.c.mode.tone_div();
        if div > 1.0 {
            ui.label(RichText::new(format!("PRF tone is PRF / {div:.0}")).color(MUTED).small());
        }
        if let Some(e) = &*self.sh.audio_error.lock().unwrap() {
            ui.label(RichText::new(e).color(FAULT).small());
        }
        heading(ui, "DISPLAY");
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.truth, "Truth");
            ui.checkbox(&mut self.c.clutter, "Clutter");
            ui.checkbox(&mut self.mix.mute, "Mute");
        });
        choice(ui, "Waterfall", &mut self.wf_range, &[(false, "Doppler"), (true, "Range")]);
        let mut g = f64::from(self.gain);
        slide(ui, "Gain", &mut g, -20.0..=20.0, 1.0, " dB");
        self.gain = g as f32;
        self.chain(ui);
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
        let prf = w.prf();
        row(ui, OK, "Pulse", format!("{:.2} kHz · {:.1} µs · {:.1} %", prf / 1e3, w.tx as f64 * w.tg * 1e6, 100.0 * w.tx as f64 / w.gates as f64));
        let ghost = |x: f64, unit: &str| format!("{x:.1} {unit}");
        row(ui, OK, "Clear", format!("{} · ±{}", ghost(w.ru() / NM, "nm"), ghost(prf * v.hw.lambda / 4.0 / KT, "kt")));
        if self.c.mode == Mode::Pulse {
            row(ui, OK, "Sum", format!("{} pulses · no Doppler", w.pulses));
        } else {
            row(ui, OK, "FFT", format!("{} pts · {:.0} Hz", w.pulses, prf / w.pulses as f64));
        }
        row(ui, OK, "CFAR", format!("{} plots · {} tracks", v.plots.len(), v.tracks.len()));
        let c = if v.load < 0.6 { OK } else if v.load < 0.9 { AMBER } else { FAULT };
        row(ui, c, "Engine", format!("{:.0} % of one core", v.load * 100.0));
    }

    fn strip(&self, ui: &mut Ui) {
        let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 44.0), Sense::hover());
        let p = ui.painter();
        let Some(v) = &self.view else { return };
        let mode = self.c.mode.name();
        let (name, c, bg) = match &v.stt {
            Some(s) if s.locked() && s.coast < 0.15 => ("LOCK", OK, OK_BG),
            Some(s) if s.locked() => (if s.notched { "NOTCH" } else { "COAST" }, AMBER, Color32::from_rgb(0x4a, 0x3a, 0x1c)),
            Some(_) => ("ACQUIRE", AMBER, Color32::from_rgb(0x4a, 0x3a, 0x1c)),
            None if self.c.paused => ("PAUSED", AMBER, BAR),
            None => ("SEARCH", TRACE, BAR),
        };
        p.rect(rect, 1.0, bg, Stroke::new(1.0, if v.stt.is_some() { c } else { BORDER }), StrokeKind::Inside);
        p.text(rect.min + vec2(10.0, 6.0), Align2::LEFT_TOP, name, font(16.0), c);
        p.text(rect.min + vec2(10.0, 26.0), Align2::LEFT_TOP, mode, font(11.0), TEXT);
        let mut x = rect.min.x + 110.0;
        let mut item = |value: String, unit: &str| {
            let r = p.text(pos2(x, rect.center().y), Align2::LEFT_CENTER, value, font(20.0), Color32::WHITE);
            let u = p.text(pos2(r.max.x + 4.0, rect.center().y + 3.0), Align2::LEFT_CENTER, unit, font(11.0), MUTED);
            x = u.max.x + 22.0;
        };
        match &v.stt {
            Some(s) => {
                item(format!("{:5.1}", s.range / NM), "nm");
                item(format!("{:+5.0}", s.closure / KT), "kt closure");
                item(format!("{:+6.1}°", s.az.to_degrees()), "az");
                item(format!("{:+5.1}°", s.el.to_degrees()), "el");
                item(format!("{:4.1}", s.snr_db), "dB SNR");
            }
            None => {
                item(format!("{:+6.1}°", v.az.to_degrees()), "az");
                item(format!("{:+5.1}°", v.el.to_degrees()), "el");
                item(format!("{}/{}", v.bar + 1, self.c.bars), "bar");
                item(format!("{:4.1}", v.frame_s), "s frame");
            }
        }
        p.text(pos2(rect.max.x - 10.0, rect.center().y), Align2::RIGHT_CENTER, &v.message, font(13.0), AMBER);
    }

    fn b_scope(&mut self, ui: &mut Ui, rect: Rect) {
        let Some(v) = self.view.clone() else { return };
        let vs = self.c.mode == Mode::Hprf && self.c.velocity;
        let video = matches!(self.c.mode, Mode::Pulse | Mode::Lprf);
        let note = if vs { "closure / azimuth" } else if video { "video + plots" } else { "plots + tracks" };
        let s = Scope::new(ui, rect, "B-SCOPE", note);
        let span = self.c.scan;
        let ax = s.x(-span, span);
        let ay = if vs { s.y(V_AXIS.0 / KT, V_AXIS.1 / KT) } else { s.y(0.0, self.c.scale) };
        if video {
            let top = if self.c.mode == Mode::Pulse { 62.0 } else { 34.0 };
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
        s.x_ticks(ax, &even(-span, span, 4, |v| format!("{v:+.0}°")), true);
        let marks = if vs { even(-500.0, 1500.0, 4, |v| format!("{v:.0}")) } else { even(0.0, self.c.scale, 4, |v| format!("{v:.0}")) };
        s.y_ticks(ay, &marks, true);
        let p = s.painter();
        let deg = f64::to_degrees;
        // Plots fade with age.
        for q in &v.plots {
            let y = match (vs, q.range, q.closure) {
                (true, _, Some(c)) => ay.at(c / KT),
                (false, Some(r), _) => ay.at(r / NM),
                _ => continue,
            };
            let age = ((v.time - q.time) / (2.2 * v.frame_s)) as f32;
            let c = if video { Color32::from_rgb(120, 230, 255) } else { OK };
            let half = if video { 3.0 } else { (deg(v.hw.bw_az) * 0.5) as f32 / (2.0 * span) as f32 * s.plot.width() };
            let r = Rect::from_center_size(pos2(ax.at(deg(q.az)), y), vec2(2.0 * half.max(3.0), 4.0));
            p.rect_filled(r, 0.0, c.gamma_multiply((1.0 - age).clamp(0.08, 1.0) * if video { 0.5 } else { 1.0 }));
        }
        if !vs {
            for t in &v.tracks {
                let dt = v.time - t.last;
                let pos: [f64; 3] = std::array::from_fn(|i| t.pos[i] + t.vel[i] * dt - v.own[i]);
                let place = |q: [f64; 3]| pos2(ax.at(deg(q[0].atan2(q[1]))), ay.at(q[0].hypot(q[1]) / NM));
                let a = place(pos);
                // Where the target goes in 30 seconds, relative to the radar.
                let b = place(std::array::from_fn(|i| pos[i] + (t.vel[i] - v.own_vel[i]) * 30.0));
                p.rect_stroke(Rect::from_center_size(a, vec2(12.0, 12.0)), 0.0, Stroke::new(1.0, Color32::WHITE), StrokeKind::Middle);
                if (a - b).length() < s.plot.width() / 2.0 {
                    p.line_segment([a, b], Stroke::new(1.0, Color32::WHITE));
                }
                if v.tracks.len() < 30 {
                    let alt = (pos[2] + v.own[2]) / FT / 1000.0;
                    p.text(a + vec2(9.0, -9.0), Align2::LEFT_CENTER, format!("{alt:.0}"), font(10.5), TEXT);
                }
            }
        }
        if self.truth {
            for t in v.truth.iter().filter(|t| t.look.visible) {
                let y = if vs { t.look.closure / KT } else { t.look.range / NM };
                cross(&p, ax.at(deg(t.look.az)), ay.at(y), FAULT);
            }
        }
        p.vline(ax.at(deg(v.az)), s.plot.y_range(), Stroke::new(1.0, TRACE));
        if v.dish.0.lost > 0 {
            // Where the dish really points.
            p.vline(ax.at(deg(crate::dsp::wrap(v.dish.0.dish))), s.plot.y_range(), Stroke::new(1.0, FAULT));
        }
        if let Some(t) = &v.stt {
            let y = if vs { t.closure / KT } else { t.range / NM };
            let c = pos2(ax.at(deg(t.az)), ay.at(y));
            let col = if t.coast < 0.15 { OK } else { AMBER };
            p.circle_stroke(c, 9.0, Stroke::new(1.5, col));
            p.hline(s.plot.x_range(), c.y, Stroke::new(1.0, col.gamma_multiply(0.35)));
        } else if !vs {
            // Acquisition cursor: two bars.
            let c = pos2(ax.at(deg(v.cursor.0)), ay.at(v.cursor.1 / NM));
            for d in [-6.0, 6.0] {
                p.vline(c.x + d, c.y - 7.0..=c.y + 7.0, Stroke::new(1.5, AMBER));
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
            let (az, r) = (ax.inv(q.x).to_radians(), ay.inv(q.y) * NM);
            if resp.clicked() {
                self.send(Cmd::Lock(az, r));
            } else if resp.secondary_clicked() {
                self.send(Cmd::Cursor(az, r));
            }
        }
    }

    fn range_doppler(&mut self, ui: &mut Ui, rect: Rect) {
        let Some(v) = self.view.clone() else { return };
        let Some(rd) = v.rd.clone() else {
            // Pulse mode has no Doppler: an A-scope (echo level against range).
            let s = Scope::new(ui, rect, "A-SCOPE", "echo level dB / range nm");
            let (ax, ay) = (s.x(0.0, self.c.scale), s.y(-5.0, 60.0));
            s.x_ticks(ax, &even(0.0, self.c.scale, 4, |v| format!("{v:.0}")), true);
            s.y_ticks(ay, &even(0.0, 60.0, 4, |v| format!("{v:.0}")), true);
            let line = resample(&v.profile, s.w);
            let step = s.plot.width() / s.w as f32;
            let pts = line.iter().enumerate().map(|(i, d)| pos2(s.plot.min.x + (i as f32 + 0.5) * step, ay.at(f64::from(*d)))).collect();
            s.painter().add(egui::Shape::line(pts, Stroke::new(1.0, TRACE)));
            if let Some(t) = &v.stt {
                s.painter().vline(ax.at(t.range / NM), s.plot.y_range(), Stroke::new(1.0, OK));
            }
            s.border();
            return;
        };
        let w = rd.wave;
        let s = Scope::new(ui, rect, "RANGE-DOPPLER", &format!("folded nm / kHz · {} gates × {}", rd.gates, rd.bins));
        // Low PRF: only the gates of the range scale.
        let gates = if rd.gates > 200 { ((self.c.scale * NM / w.gate_m()) as usize).min(rd.gates) } else { rd.gates };
        let old = self.rd_seen.as_ref().is_some_and(|(m, a, b, g)| Arc::ptr_eq(m, &rd) && (*a, *b, *g) == (s.w, s.h, self.gain));
        if !old {
            let lines: Vec<Vec<f32>> = rd.db.chunks_exact(rd.bins).take(gates).map(|r| resample(r, s.w)).collect();
            let mut px = vec![SCOPE; s.w * s.h];
            let mut col = vec![0f32; gates];
            for x in 0..s.w {
                for (c, l) in col.iter_mut().zip(&lines) {
                    *c = l[x];
                }
                for (y, d) in resample(&col, s.h).into_iter().enumerate() {
                    px[(s.h - 1 - y) * s.w + x] = self.colour(d, 0.0, 48.0);
                }
            }
            self.pics[1].set(ui, "rd", s.w, s.h, px);
            self.rd_seen = Some((rd.clone(), s.w, s.h, self.gain));
        }
        self.pics[1].draw(&s.painter(), s.plot);
        let half = w.prf() / 2e3;
        let top = gates as f64 * w.gate_m() / NM;
        let (ax, ay) = (s.x(-half, half), s.y(0.0, top));
        s.x_ticks(ax, &even(-half, half, 4, |v| if half < 5.0 { format!("{v:+.2}") } else { format!("{v:+.0}") }), false);
        s.y_ticks(ay, &even(0.0, top, 4, |v| if top < 1.0 { format!("{v:.2}") } else { format!("{v:.1}") }), false);
        let p = s.painter();
        let spot = |range: f64, rel: f64| {
            let f = circ(2.0 * rel / v.hw.lambda, w.prf()) / 1e3;
            pos2(ax.at(f), ay.at(w.fold(range) * w.gate_m() / NM))
        };
        if self.truth {
            for t in v.truth.iter().filter(|t| t.look.visible) {
                let c = spot(t.look.range, t.clutter_rel);
                p.circle_stroke(c, 6.0, Stroke::new(1.0, FAULT));
            }
        }
        if let Some(t) = &v.stt {
            let r = Rect::from_center_size(spot(t.range, t.closure - v.vm), vec2(16.0, 12.0));
            p.rect_stroke(r, 0.0, Stroke::new(1.0, OK), StrokeKind::Middle);
        }
        for x in [-v.notch, v.notch] {
            p.vline(ax.at(x / 1e3), s.plot.y_range(), Stroke::new(1.0, TRACE.gamma_multiply(0.5)));
        }
        s.border();
    }

    fn blind(&mut self, ui: &mut Ui, rect: Rect) {
        let Some(v) = &self.view else { return };
        let need = if v.waves.len() >= 8 { MPRF_NEED } else { 1 };
        let note = if v.stt.is_some() { "PRF of the track".into() } else { format!("{} PRFs, {need} needed", v.waves.len()) };
        let s = Scope::new(ui, rect, "PRF BLIND ZONES", &format!("closure kt / range nm · {note}"));
        let (ax, ay) = (s.x(0.0, self.c.scale), s.y(V_AXIS.0 / KT, V_AXIS.1 / KT));
        let pulse = self.c.mode == Mode::Pulse;
        // Range and Doppler are separate conditions: calculate each one time only. Four
        // samples in a pixel, because HPRF zones are smaller than a pixel.
        const SUB: usize = 4;
        let mut sum = vec![[0f32; 2]; s.w * s.h];
        for w in &v.waves {
            let r: Vec<f32> = (0..s.w)
                .map(|x| {
                    let ok = |k| {
                        let nm = (x as f64 + (k as f64 + 0.5) / SUB as f64) / s.w as f64 * self.c.scale;
                        w.clear(w.fold(nm * NM)) > 0.5
                    };
                    (0..SUB).filter(|k| ok(*k)).count() as f32 / SUB as f32
                })
                .collect();
            for y in 0..s.h {
                let vc = V_AXIS.1 - (y as f64 + 0.5) / s.h as f64 * (V_AXIS.1 - V_AXIS.0);
                let f = circ(2.0 * (vc - v.vm) / v.hw.lambda, w.prf()).abs();
                if pulse || f > v.notch {
                    for (o, r) in sum[y * s.w..(y + 1) * s.w].iter_mut().zip(&r) {
                        o[0] += r;
                        o[1] += 1.0;
                    }
                }
            }
        }
        let n = v.waves.len() as f32;
        let px = sum
            .iter()
            .map(|c| {
                let f = c[0] / n;
                if c[0] < need as f32 * if n < 4.0 { 0.25 } else { 1.0 } {
                    Color32::from_rgb(0x5a, 0x1c, 0x1c)
                } else {
                    let m = |a: f32, b: f32| (a + (b - a) * f) as u8;
                    Color32::from_rgb(m(16.0, 70.0), m(20.0, 125.0), m(24.0, 190.0))
                }
            })
            .collect();
        let v = v.clone();
        self.pics[2].set(ui, "blind", s.w, s.h, px);
        self.pics[2].draw(&s.painter(), s.plot);
        s.x_ticks(ax, &even(0.0, self.c.scale, 4, |v| format!("{v:.0}")), false);
        s.y_ticks(ay, &[(-500.0, "-500".into()), (0.0, "0".into()), (500.0, "500".into()), (1000.0, "1000".into()), (1500.0, "1500".into())], false);
        let p = s.painter();
        if self.truth {
            for t in v.truth.iter().filter(|t| t.look.visible) {
                cross(&p, ax.at(t.look.range / NM), ay.at(t.look.closure / KT), Color32::WHITE);
            }
        }
        if let Some(t) = &v.stt {
            p.circle_stroke(pos2(ax.at(t.range / NM), ay.at(t.closure / KT)), 7.0, Stroke::new(1.5, OK));
        }
        s.border();
    }

    fn waterfall(&mut self, ui: &mut Ui, rect: Rect, dt: f32) {
        let Some(v) = self.view.clone() else { return };
        let range = self.wf_range || self.c.mode == Mode::Pulse;
        let low = matches!(self.c.mode, Mode::Pulse | Mode::Lprf);
        let title = if range { "RANGE WATERFALL" } else { "DOPPLER WATERFALL" };
        let what = if v.stt.is_some() && !range { "tracked gate" } else { "all gates" };
        let s = Scope::new(ui, rect, title, &format!("{} · {what}", if range { "nm" } else { "kHz" }));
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
        let top = if self.c.platform == Platform::Ground { 72.0 } else { 50.0 };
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
        self.pics[3].set(ui, "wf", s.w, s.h, px);
        self.pics[3].draw(&s.painter(), s.plot);
        if range {
            let top = if low { self.c.scale } else { v.wave.ru() / NM };
            s.x_ticks(s.x(0.0, top), &even(0.0, top, 4, |v| if top < 1.0 { format!("{v:.2}") } else { format!("{v:.0}") }), false);
        } else {
            let half = v.wf_span / 2e3;
            s.x_ticks(s.x(-half, half), &even(-half, half, 4, |v| if half < 5.0 { format!("{v:+.2}") } else { format!("{v:+.0}") }), false);
        }
        let secs = s.h as f64 / 60.0;
        s.y_ticks(Axis(0.0, secs, s.plot.min.y, s.plot.max.y), &even(0.0, secs, 2, |v| format!("{v:.1} s")), false);
        s.border();
    }

    fn keys(&mut self, ui: &Ui) {
        if ui.ctx().egui_wants_keyboard_input() {
            return;
        }
        let hit = |k| ui.input(|i| i.key_pressed(k));
        for (k, m) in [(Key::Num1, Mode::Pulse), (Key::Num2, Mode::Hprf), (Key::Num3, Mode::Mprf), (Key::Num4, Mode::Lprf)] {
            if hit(k) {
                self.c.mode = m;
            }
        }
        if hit(Key::Escape) {
            self.send(Cmd::Unlock);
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
        if let Some(v) = self.sh.view.lock().unwrap().take() {
            self.view = Some(v);
            self.video.copy_from_slice(&self.sh.video.lock().unwrap());
        }
        let key = (self.c.mode, self.c.scale.to_bits());
        if key != self.wf_mode {
            // The axis changes: start the waterfall again.
            self.wf_mode = key;
            self.rows.clear();
            self.pending.clear();
            self.sh.rows.lock().unwrap().clear();
        }
        self.pending.extend(self.sh.rows.lock().unwrap().drain(..));
        if let Some(t) = self.opt.lock
            && !self.locked
            && self.started.elapsed().as_secs_f32() > t
        {
            self.locked = true;
            self.send(Cmd::LockBest);
        }
        self.screenshot(ctx);
        ctx.request_repaint();
    }

    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        self.keys(ui);
        let dt = ui.input(|i| i.stable_dt).min(0.1);
        let plain = |fill: Color32, m: i8| Frame::new().fill(fill).inner_margin(Margin::same(m));
        egui::Panel::top("top").frame(plain(BAR, 6)).show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(RichText::new("DecRADAR").color(SALMON).strong().size(14.0));
                ui.label(RichText::new(concat!("v", env!("CARGO_PKG_VERSION"))).color(MUTED));
                ui.add_space(12.0);
                ui.label(RichText::new("Click a track: lock · Right click: move the cursor · L: lock best · Esc: release · 1-4: mode · Space: pause · T: truth · M: mute").color(MUTED));
            });
        });
        egui::Panel::left("settings").frame(plain(BG, 8)).resizable(false).exact_size(286.0).show(ui, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                ui.set_min_width(262.0);
                self.settings(ui);
            });
        });
        egui::CentralPanel::default().frame(plain(BG, 6)).show(ui, |ui| {
            self.strip(ui);
            let r = ui.available_rect_before_wrap();
            let c = r.center();
            let gap = 2.0;
            self.b_scope(ui, Rect::from_min_max(r.min, c - vec2(gap, gap)));
            self.range_doppler(ui, Rect::from_min_max(pos2(c.x + gap, r.min.y), pos2(r.max.x, c.y - gap)));
            self.blind(ui, Rect::from_min_max(pos2(r.min.x, c.y + gap), pos2(c.x - gap, r.max.y)));
            self.waterfall(ui, Rect::from_min_max(c + vec2(gap, gap), r.max), dt);
        });
        *self.sh.controls.lock().unwrap() = self.c;
        *self.sh.mix.lock().unwrap() = self.mix;
    }

    fn on_exit(&mut self, _gl: Option<&eframe::glow::Context>) {
        self.sh.quit.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

pub fn run(opt: Options) -> eframe::Result {
    let size = opt.size.unwrap_or([1440.0, 900.0]);
    let native = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size(size).with_min_inner_size([1000.0, 640.0]).with_title("DecRADAR"),
        ..Default::default()
    };
    eframe::run_native("DecRADAR", native, Box::new(|cc| Ok(Box::new(App::new(cc, opt)))))
}
