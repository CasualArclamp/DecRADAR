//!The ground displays: the SAR image and the map.

use super::*;
use crate::dsp::wrap;
use crate::gmti::Found;
use crate::sar::{DBS_COLS, DBS_HALF, DBS_ROWS, Mark, Out, Plan, ROWS, Type};
use crate::scene;

/// dB of the black and the white end of the grey scale, sigma zero.
const GREY: (f32, f32) = (-33.0, 2.0);

/// Zoom and centre of a display. The centre is an image pixel, or metres north and east of the aircraft.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Look {
    zoom: f64,
    centre: (f64, f64),
}

/// Where the image is on the screen: pixel `from` is at `at`, and an image pixel has `zoom` screen pixels.
struct Place {
    from: (f64, f64),
    at: egui::Pos2,
    zoom: f64,
}

impl Look {
    /// The wheel zooms at the pointer, and the middle button moves the picture. `usual`: the look
    /// with no zoom. `unit`: how much one point is with no zoom, to the right and down.
    fn change(ui: &mut Ui, name: &str, resp: &egui::Response, now: Option<Look>, usual: (f64, f64), unit: (f64, f64), least: f64) -> Option<Look> {
        let plot = resp.rect;
        let mut l = now.unwrap_or(Look { zoom: 1.0, centre: usual });
        let wheel = if resp.hovered() { ui.input(|i| i.smooth_scroll_delta.y) } else { 0.0 };
        if let Some(q) = resp.hover_pos().filter(|_| wheel != 0.0) {
            let d = q - plot.center();
            let old = l.zoom;
            l.zoom = (old * (f64::from(wheel) * 0.004).exp()).clamp(least, 40.0);
            let k = 1.0 / old - 1.0 / l.zoom;
            l.centre.0 += f64::from(d.x) * unit.0 * k;
            l.centre.1 += f64::from(d.y) * unit.1 * k;
        }
        if resp.dragged_by(egui::PointerButton::Middle) {
            let d = resp.drag_delta();
            l.centre.0 -= f64::from(d.x) * unit.0 / l.zoom;
            l.centre.1 -= f64::from(d.y) * unit.1 / l.zoom;
        }
        let next = (now.is_some() || l != Look { zoom: 1.0, centre: usual }).then_some(l);
        let l = next?;
        // The way back to the usual picture.
        let at = pos2(plot.center().x, plot.max.y - 8.0);
        let text = format!("zoom {:.1} · reset", l.zoom);
        let field = Align2::CENTER_BOTTOM.anchor_size(at, vec2(110.0, 16.0));
        let reset = ui.interact(field, ui.id().with((name, "reset")), Sense::click());
        note(&ui.painter().with_clip_rect(plot), at, Align2::CENTER_BOTTOM, &text, if reset.hovered() { Color32::WHITE } else { AMBER });
        if reset.clicked() || resp.double_clicked_by(egui::PointerButton::Middle) || l.zoom <= 1.0 && least >= 1.0 && wheel < 0.0 { None } else { Some(l) }
    }
}

/// What the ground displays keep.
#[derive(Default)]
pub struct Ground {
    /// The pictures keep their grey levels in a skin with one colour.
    pub(super) keep: bool,
    /// Sector maps: the place on the ground of the cursor that the arrow keys move, metres.
    pub(super) slew: Option<(f64, f64)>,
    plan: Option<Arc<Plan>>,
    /// Columns that wait, so that the strip moves at a steady speed.
    pending: VecDeque<(usize, Vec<f32>)>,
    owed: f32,
    /// Strip: the newest columns, and the number of the next one.
    cols: VecDeque<Vec<f32>>,
    next: usize,
    /// Spotlight: all columns, and the part of the aperture in them.
    image: Option<(Arc<Vec<f32>>, f32)>,
    /// A new spotlight image that moves into the display from the left, and the part of the pass that is done.
    target: Option<Arc<Vec<f32>>>,
    wiped: f32,
    /// A newer image came in the middle of a pass: the columns at the left are of the older one.
    stale: bool,
    /// Beam sharpening: azimuth columns.
    polar: Vec<f32>,
    fresh: bool,
    marks: Vec<Mark>,
    pub found: Arc<Found>,
    /// Movers that the image shows in focus, and where.
    focus: Vec<(u32, (f64, f64))>,
    pic: Picture,
    /// Size, gain and image start for which the texture is correct.
    key: Option<(usize, usize, u32, usize)>,
    starts: usize,
    drawn: usize,
    /// Beam sharpening: first column, number of columns, and row of each pixel.
    table: Vec<[u16; 3]>,
    /// The look for which the table is correct.
    spread: Option<Look>,
    /// Width of the strip display, columns.
    shown: usize,
    /// A new image height, and the time since it is stable.
    want: Option<(usize, Instant)>,
    /// Zoom of the image, and the kind and place of the image that it belongs to.
    look: Option<Look>,
    looked: (Option<Type>, (f64, f64)),
    /// What the zoomed picture shows: the look, the next column and the gain.
    seen: Option<(Look, usize, u32, usize, usize)>,
    near: Picture,
    /// The part in fine detail: its plan, its pixels and the part of the aperture in them.
    fine: Option<(Arc<Plan>, Arc<Vec<f32>>, f32)>,
    fine_pic: Picture,
    fine_key: Option<[u64; 9]>,
    /// Width and height of the box, metres on the ground, and the corner at which its movement started.
    boxed: (f64, f64),
    corner: Option<egui::Pos2>,
    /// The knobs: gain in dB, and contrast in steps of two times.
    bright: f32,
    contrast: f32,
    /// Zoom of the map.
    map_look: Option<Look>,
    map: Picture,
    map_rows: VecDeque<Vec<Color32>>,
    /// Metres for each pixel, width, height, ground radar, and the top row of the map.
    map_key: Option<(u64, usize, usize, bool, u32)>,
    map_top: i64,
}

impl Ground {
    pub fn plan(&self) -> Option<&Plan> {
        self.plan.as_deref()
    }

    pub fn take(&mut self, out: Vec<Out>) {
        for o in out {
            match o {
                Out::Start(p) => {
                    self.pending.clear();
                    self.cols.clear();
                    self.marks.clear();
                    self.focus.clear();
                    // A new spotlight image moves in across the last one: the display does not go dark.
                    if p.kind != Type::Spot || self.image.as_ref().is_none_or(|i| i.0.len() != p.rows * p.rows) {
                        (self.image, self.target) = (None, None);
                    }
                    self.next = 0;
                    self.drawn = 0;
                    self.starts += 1;
                    if p.kind.sector() {
                        self.polar = vec![f32::NEG_INFINITY; DBS_COLS * DBS_ROWS];
                    }
                    self.fresh = true;
                    self.plan = Some(p);
                }
                Out::Column(i, c) if self.plan.as_ref().is_some_and(|p| p.kind.sector()) => {
                    self.polar[i * DBS_ROWS..(i + 1) * DBS_ROWS].copy_from_slice(&c);
                    self.fresh = true;
                }
                // The radar can send a column again, with an object that it put in focus.
                Out::Column(i, c) => {
                    let start = self.next - self.cols.len();
                    if let Some(p) = self.pending.iter_mut().find(|p| p.0 == i) {
                        p.1 = c;
                    } else if i >= start && i < self.next {
                        self.cols[i - start] = c;
                        self.drawn = self.drawn.min(i);
                    } else if i >= self.next || self.cols.is_empty() {
                        self.pending.push_back((i, c));
                    }
                }
                Out::Image(v, part) => {
                    let old = self.image.take().map(|i| i.0).filter(|o| o.len() == v.len());
                    // In the middle of a pass, the pass continues with the newer image.
                    let busy = old.is_some() && self.target.as_ref().is_some_and(|t| t.len() == v.len());
                    self.image = Some((old.unwrap_or_else(|| Arc::new(vec![f32::NEG_INFINITY; v.len()])), part));
                    (self.target, self.stale) = (Some(v), busy);
                    if !busy {
                        self.wiped = 0.0;
                    }
                }
                Out::Detail(p, v, part) => self.fine = Some((p, v, part)),
                Out::Mark(m) => self.marks.push(m),
                Out::Movers(f) => self.found = f,
                Out::Focus(id, at) => self.focus.push((id, at)),
            }
        }
        let n = self.marks.len();
        self.marks.drain(..n.saturating_sub(200));
    }
}

/// Grey from 0 to 1. `tone`: gain in dB, and contrast around the middle grey.
fn level(db: f32, tone: (f32, f32)) -> f32 {
    (((db + tone.0 - GREY.0) / (GREY.1 - GREY.0) - 0.5) * tone.1 + 0.5).clamp(0.0, 1.0)
}

fn grey(db: f32, tone: (f32, f32)) -> Color32 {
    Color32::from_gray((level(db, tone) * 255.0) as u8)
}

/// A knob: drag up or down, or use the wheel. A double-click sets the usual value.
fn knob(ui: &mut Ui, at: egui::Pos2, name: &str, v: &mut f32, r: (f32, f32), usual: f32, text: &str) {
    const R: f32 = 15.0;
    let field = Rect::from_center_size(at, vec2(58.0, 64.0));
    let resp = ui.interact(field, ui.id().with(name), Sense::click_and_drag());
    let wheel = if resp.hovered() { ui.input(|i| i.smooth_scroll_delta.y) } else { 0.0 };
    *v = (*v + (wheel * 0.3 - resp.drag_delta().y) * (r.1 - r.0) / 150.0).clamp(r.0, r.1);
    if resp.double_clicked() {
        *v = usual;
    }
    let p = ui.painter();
    p.rect_filled(field, 0.0, SCOPE.gamma_multiply(0.85));
    p.text(at - vec2(0.0, 30.0), Align2::CENTER_TOP, name, font(10.5), MUTED);
    p.text(at + vec2(0.0, 30.0), Align2::CENTER_BOTTOM, text, font(10.5), TEXT);
    // The scale goes from lower left to lower right.
    let turn = |x: f32| {
        let a = (-135.0 + 270.0 * (x - r.0) / (r.1 - r.0)).to_radians();
        vec2(a.sin(), -a.cos())
    };
    let arc = |a: f32, b: f32| (0..=24).map(|i| at + turn(a + (b - a) * i as f32 / 24.0) * R).collect::<Vec<_>>();
    p.line(arc(r.0, r.1), Stroke::new(2.0, LINE));
    p.line(arc(usual, *v), Stroke::new(2.0, TRACE));
    p.circle_filled(at, R - 4.0, if resp.hovered() || resp.dragged() { SELECT } else { LINE });
    p.circle_stroke(at, R - 4.0, Stroke::new(1.0, MUTED));
    p.line_segment([at + turn(*v) * 3.0, at + turn(*v) * (R - 4.0)], Stroke::new(2.0, Color32::WHITE));
}

/// Colour of a mover: red goes away, blue comes nearer.
fn way(away: f64) -> Color32 {
    if away > 0.0 { FAULT } else { TRACE }
}

fn nice(x: f64) -> f64 {
    let p = 10f64.powf(x.log10().floor());
    [5.0, 2.0, 1.0].iter().map(|k| k * p).find(|v| *v <= x).unwrap_or(p)
}

/// Text on a dark field, so that it is clear on the image.
fn note(p: &Painter, at: egui::Pos2, align: Align2, text: &str, c: Color32) {
    let g = p.layout_no_wrap(text.into(), font(11.0), c);
    let r = align.anchor_size(at, g.size());
    p.rect_filled(r.expand2(vec2(4.0, 2.0)), 0.0, Color32::from_rgba_unmultiplied(0x10, 0x14, 0x18, 210));
    p.galley(r.min, g, c);
}

impl App {
    /// Spotlight on a place. The next image starts there.
    pub(super) fn spotlight(&mut self, x: f64, y: f64) {
        let s = &mut self.c.sar;
        if s.kind != Type::Spot {
            s.res = s.res.min(1.0);
        }
        s.kind = Type::Spot;
        s.right = x >= 0.0;
        s.spot = Some((x, y));
        s.detail = None;
    }

    /// The box on a spotlight image, with the fine detail in it. The image around it stays as it is.
    fn draw_detail(&mut self, s: &mut Scope, plan: &Plan, place: &Place, own: [f64; 3]) {
        let Some((middle, _)) = self.c.sar.detail else { return };
        let ppp = s.ui.ctx().pixels_per_point();
        let (c, r) = plan.pixel(middle.0, middle.1);
        let half = (self.ground.boxed.0 / plan.px / 2.0, self.ground.boxed.1 / plan.px / 2.0);
        // The box and the part of it on the display, in physical pixels from the corner of the display.
        let at = (place.at - s.plot.min) * ppp;
        let x = |c: f64| (f64::from(at.x) + (c - place.from.0) * place.zoom).round();
        let y = |r: f64| (f64::from(at.y) + (r - place.from.1) * place.zoom).round();
        let point = |a: f64, b: f64| s.plot.min + vec2(a as f32, b as f32) / ppp;
        let all = Rect::from_min_max(point(x(c - half.0), y(r - half.1)), point(x(c + half.0), y(r + half.1)));
        let (x0, x1) = (x(c - half.0).clamp(0.0, s.w as f64), x(c + half.0).clamp(0.0, s.w as f64));
        let (y0, y1) = (y(r - half.1).clamp(0.0, s.h as f64), y(r + half.1).clamp(0.0, s.h as f64));
        let (w, h) = ((x1 - x0) as usize, (y1 - y0) as usize);
        let (tone, mark) = (self.tone(), self.tone_mark());
        let g = &mut self.ground;
        // The box of another place, or no result yet.
        let near = |p: &Plan| (p.origin.0 - middle.0).hypot(p.origin.1 - middle.1) < 1.0;
        let fine = g.fine.as_ref().filter(|f| near(&f.0));
        let mut text = "waits for the image".to_string();
        if let Some((p, v, part)) = fine {
            let now = p.across / f64::from(part.max(0.01));
            text = if *part < 1.0 { format!("scan {:.0} %", part * 100.0) } else { format!("{:.2} m", p.across) };
            // One pixel of the display must not be larger than one pixel of the fine image.
            if *part == 1.0 && plan.px / place.zoom > 1.2 * p.px {
                text += " · zoom in to see it";
            }
            if now < plan.across && w > 0 && h > 0 {
                let key = [Arc::as_ptr(v) as *const u8 as u64, place.from.0.to_bits(), place.from.1.to_bits(), place.zoom.to_bits(), u64::from(mark), x0 as u64, y0 as u64, w as u64, h as u64];
                if g.fine_key != Some(key) {
                    g.fine_key = Some(key);
                    // The aircraft moved, so the fine image has another direction: turn it.
                    let find = |i: f64, j: f64| {
                        let q = ((x0 + i - f64::from(at.x)) / place.zoom + place.from.0, (y0 + j - f64::from(at.y)) / place.zoom + place.from.1);
                        let q = plan.world(q.0, q.1, own);
                        p.pixel(q.0, q.1)
                    };
                    let o = find(0.5, 0.5);
                    let (a, b) = (find(1.5, 0.5), find(0.5, 1.5));
                    let (a, b) = ((a.0 - o.0, a.1 - o.1), (b.0 - o.0, b.1 - o.1));
                    let n = p.rows;
                    // A screen pixel can cover more than one fine pixel: use the mean power.
                    let many = (plan.px / place.zoom / p.px).ceil().clamp(1.0, 12.0) as usize;
                    let power: Vec<f32> = v.iter().map(|d| 10f32.powf(d / 10.0)).collect();
                    let get = |c: f64, r: f64| if c < 0.0 || r < 0.0 || c >= n as f64 || r >= n as f64 { None } else { Some(c as usize * n + r as usize) };
                    let mut px = vec![Color32::TRANSPARENT; w * h];
                    for (k, o2) in px.iter_mut().enumerate() {
                        let (i, j) = ((k % w) as f64, (k / w) as f64);
                        let q = (o.0 + a.0 * i + b.0 * j, o.1 + a.1 * i + b.1 * j);
                        if many > 1 {
                            let (mut sum, mut c) = (0.0, 0);
                            for m in 0..many * many {
                                let (e, f) = (((m % many) as f64 + 0.5) / many as f64 - 0.5, ((m / many) as f64 + 0.5) / many as f64 - 0.5);
                                if let Some(k) = get(q.0 + a.0 * e + b.0 * f, q.1 + a.1 * e + b.1 * f) {
                                    sum += power[k];
                                    c += 1;
                                }
                            }
                            if c > 0 {
                                *o2 = grey(crate::dsp::db(sum / c as f32), tone);
                            }
                            continue;
                        }
                        let (c, r) = (q.0 - 0.5, q.1 - 0.5);
                        let (e, f) = ((c - c.floor()) as f32, (r - r.floor()) as f32);
                        let v = [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0)].map(|d| get(c.floor() + d.0, r.floor() + d.1).map(|k| level(v[k], tone)));
                        if let [Some(a), Some(b), Some(c), Some(d)] = v {
                            *o2 = Color32::from_gray((((a * (1.0 - e) + b * e) * (1.0 - f) + (c * (1.0 - e) + d * e) * f) * 255.0) as u8);
                        }
                    }
                    g.fine_pic.set(s.ui, "fine", w, h, px);
                }
                g.fine_pic.draw_as(&s.painter(), Rect::from_min_size(point(x0, y0), vec2(w as f32, h as f32) / ppp), g.tint());
            }
        }
        let p = s.painter();
        p.rect_stroke(all, 0.0, Stroke::new(1.0, Color32::WHITE), StrokeKind::Outside);
        let at = pos2(all.min.x.max(s.plot.min.x + 2.0), (all.min.y - 3.0).max(s.plot.min.y + 40.0));
        let field = Align2::LEFT_BOTTOM.anchor_size(at, vec2(150.0, 16.0));
        let resp = s.ui.interact(field, s.ui.id().with("unbox"), Sense::click());
        note(&p, at + vec2(4.0, 0.0), Align2::LEFT_BOTTOM, &format!("{text} · remove"), if resp.hovered() { AMBER } else { Color32::WHITE });
        if resp.clicked() {
            self.c.sar.detail = None;
        }
    }

    /// Gain and contrast of the image.
    fn tone(&self) -> (f32, f32) {
        (self.gain + self.ground.bright, 2f32.powf(self.ground.contrast))
    }
    /// A number that changes with the tone.
    fn tone_mark(&self) -> u32 {
        let t = self.tone();
        t.0.to_bits() ^ t.1.to_bits().rotate_left(11)
    }

    pub(super) fn sar_image(&mut self, ui: &mut Ui, rect: Rect, dt: f32) {
        let Some(v) = self.view.clone() else { return };
        self.ground.wipe(dt, v.sar.map_or(0.0, |m| m.0));
        let plan = self.ground.plan.clone();
        let kind = self.c.sar.kind;
        let text = plan.as_ref().filter(|p| p.kind == kind).map_or(String::new(), |p| match kind {
            Type::Dbs1 | Type::Dbs2 => format!("{:.0} m range rows · {:.0}° sector · click, or arrows and Enter: spotlight", p.px, 2.0 * p.half.to_degrees()),
            Type::Dbs => format!("{:.0} m range rows · click, or arrows and Enter: spotlight", p.px),
            Type::Gmti => format!("{:.0} m range rows · click an object for a spotlight image", p.px),
            Type::Spot if p.across > 1.05 * p.res => format!("DBS spotlight · {:.1} m in range, {:.1} m along · limited by the flight path", p.res, p.across),
            _ => format!("{:.1} m · {} look{}{} · {}", p.res, p.looks, if p.looks > 1 { "s" } else { "" }, if p.limited && kind == Type::Spot { " · limited by the aperture time" } else if p.limited { " · limited by the antenna" } else { "" }, if kind == Type::Spot { "drag a box for fine detail" } else { "click, or arrows and Enter: spotlight" }),
        });
        let title = ["SAR STRIP MAP", "SAR SPOTLIGHT", "DOPPLER BEAM SHARPENING", "GMTI WIDE AREA", "DOPPLER BEAM SHARPENING 1", "DOPPLER BEAM SHARPENING 2"][kind as usize];
        let mut s = Scope::new(ui, rect, title, &text);
        self.ask_height(if kind == Type::Spot { s.h.min(s.w) } else { s.h });
        let Some(plan) = plan.filter(|p| p.kind == kind) else {
            s.border();
            return;
        };
        let ppp = ui.ctx().pixels_per_point();
        // An image of another place ends the zoom. A spotlight makes a new image of the same place.
        let now = (Some(kind), match kind {
            Type::Strip => (self.ground.starts as f64, 0.0),
            Type::Spot => plan.origin,
            _ => (0.0, 0.0),
        });
        let old = self.ground.looked;
        // Without a click, the middle of a spotlight moves a small distance from image to image.
        let play = if kind == Type::Spot { plan.rows as f64 * plan.px / 4.0 } else { 0.5 };
        if old.0 != now.0 || (old.1.0 - now.1.0).hypot(old.1.1 - now.1.1) > play {
            self.ground.look = None;
        }
        self.ground.looked = now;
        let look = self.ground.look;
        let mut sector = egui::Pos2::ZERO;
        let place = match kind {
            Type::Strip => self.draw_strip(&s, &plan, v.own_vel[1], dt),
            Type::Spot => self.draw_spot(&s, &plan),
            _ => {
                sector = self.draw_dbs(&s, &plan, v.own);
                Place { from: (0.0, 0.0), at: s.plot.min, zoom: 1.0 }
            }
        };
        if kind != Type::Spot || self.c.sar.spot.is_none() {
            self.c.sar.detail = None;
        }
        self.draw_detail(&mut s, &plan, &place, v.own);
        let p = s.painter();
        // Screen place of an image pixel, and the opposite.
        let to_screen = |c: f64, r: f64| place.at + vec2(((c - place.from.0) * place.zoom) as f32, ((r - place.from.1) * place.zoom) as f32) / ppp;
        let to_image = |q: egui::Pos2| {
            let d = (q - place.at) * ppp;
            (place.from.0 + f64::from(d.x) / place.zoom, place.from.1 + f64::from(d.y) / place.zoom)
        };
        let base = plan.from(v.own);
        let per_px = if kind.sector() { Self::sector_view(&s, &plan, v.own, look).0 } else { plan.px / place.zoom };
        if !kind.sector() {
            if self.hint {
                self.draw_marks(&p, &plan, to_screen);
            }
            if self.c.sar.gmti {
                self.draw_movers(&p, &plan, &v, to_screen);
            }
            let up = plan.right;
            note(&p, s.plot.min + vec2(8.0, 6.0), Align2::LEFT_TOP, if up { "near range" } else { "far range" }, TEXT);
            note(&p, pos2(s.plot.min.x + 8.0, s.plot.max.y - 6.0), Align2::LEFT_BOTTOM, if up { "far range" } else { "near range" }, TEXT);
            // A spotlight image near the flight path goes from east to west, not along the flight.
            let (x, y) = plan.along();
            let point = (x.atan2(y).to_degrees() / 45.0).round().rem_euclid(8.0) as usize;
            let name = ["flight north", "north-east", "east", "south-east", "south", "south-west", "west", "north-west"][point];
            note(&p, pos2(s.plot.max.x - 8.0, s.plot.min.y + 6.0), Align2::RIGHT_TOP, &format!("{name} >"), TEXT);
        }
        // Scale bar.
        let metres = nice(per_px * f64::from(ppp) * 130.0);
        let long = (metres / per_px) as f32 / ppp;
        let end = s.plot.max - vec2(144.0, 14.0);
        let label = if metres >= 1000.0 { format!("{:.0} km", metres / 1000.0) } else { format!("{metres:.0} m") };
        note(&p, end - vec2(long / 2.0, 8.0), Align2::CENTER_BOTTOM, &label, Color32::WHITE);
        p.rect_filled(Rect::from_min_max(end - vec2(long, 2.0), end), 0.0, Color32::WHITE);
        match kind {
            Type::Strip => {
                let near = plan.near / NM;
                let far = near + plan.rows as f64 * plan.px / NM;
                let n = plan.rows as f64;
                // The rows that the display shows.
                let (top, end) = (to_image(s.plot.min).1.clamp(0.0, n), to_image(s.plot.max).1.clamp(0.0, n));
                let at = |r: f64| if plan.right { near + (far - near) * r / n } else { far - (far - near) * r / n };
                let a = Axis(at(top), at(end), to_screen(0.0, top).y, to_screen(0.0, end).y);
                let fine = usize::from(place.zoom > 2.0) + 1;
                if end - top > 1.0 {
                    s.y_ticks(a, &even(at(top).min(at(end)), at(top).max(at(end)), 4, |v| format!("{:.fine$}", v * self.u.far)), false);
                }
                let (first, wide) = (to_image(s.plot.min).0, s.w as f64 / place.zoom);
                let a = s.x(first * plan.px / 1000.0, (first + wide) * plan.px / 1000.0);
                let step = nice(wide * plan.px / 4000.0);
                let digits = (-step.log10().floor()).max(0.0) as usize;
                let ticks: Vec<_> = (0..60).map(|i| ((a.0 / step).ceil() + f64::from(i)) * step).filter(|v| *v <= a.1).map(|v| (v, format!("{v:.digits$} km"))).collect();
                s.x_ticks(a, &ticks, false);
            }
            Type::Spot => {
                let part = self.ground.image.as_ref().map_or(0.0, |i| i.1);
                if part < 1.0 {
                    note(&p, pos2(s.plot.center().x, s.plot.min.y + 6.0), Align2::CENTER_TOP, &format!("resolution now {:.1} m", (plan.across / f64::from(part.max(0.01))).min(999.0)), AMBER);
                }
            }
            _ => {
                let own = sector;
                let far = (plan.near + DBS_ROWS as f64 * plan.px) / NM;
                let near = if kind.patch() { plan.near / NM } else { 0.0 };
                let u = self.u;
                let shown = nice((far - near) / 3.0 * u.far);
                let step = shown / u.far;
                for r in (1..=8).map(|i| ((near / step).floor() + f64::from(i)) * step).filter(|r| *r < far) {
                    let q = (r * NM / per_px) as f32 / ppp;
                    let arc = (0..=48).map(|k| plan.mid + (f64::from(k) / 24.0 - 1.0) * plan.half).map(|a| own + vec2(a.sin() as f32, -a.cos() as f32) * q).collect();
                    p.add(egui::Shape::line(arc, Stroke::new(1.0, TRACE.gamma_multiply(0.35))));
                    note(&p, own + vec2((plan.mid + plan.half).sin() as f32, -(plan.mid + plan.half).cos() as f32) * q - vec2(6.0, 0.0), Align2::RIGHT_BOTTOM, &if shown < 1.0 { format!("{:.1} {}", r * u.far, u.dist) } else { format!("{:.0} {}", r * u.far, u.dist) }, TEXT);
                }
                if kind == Type::Gmti {
                    let at = |q: (f64, f64)| own + vec2((q.0 - v.own[0]) as f32, -(q.1 - v.own[1]) as f32) / (per_px as f32 * ppp);
                    let one = 1.0 / ppp;
                    for m in &self.ground.found.movers {
                        let c = way(m.away);
                        // The trail fades: the oldest place is dark.
                        for (i, q) in m.trail.iter().enumerate().skip(1).rev() {
                            p.rect_filled(Rect::from_center_size(at(*q), vec2(2.0, 2.0) * one), 0.0, c.gamma_multiply(0.7 / i as f32));
                        }
                        p.rect_filled(Rect::from_center_size(at(m.pos), vec2(4.0, 4.0) * one), 0.0, c);
                    }
                    if self.hint {
                        for q in &self.ground.found.truth {
                            p.circle_stroke(at(*q), 4.0, Stroke::new(one, OK.gamma_multiply(0.8)));
                        }
                    }
                }
                if let Some((az, _)) = v.sar {
                    // During the sweep of a patch, the aircraft moves on.
                    let own = own + vec2((v.own[0] - base[0]) as f32, -(v.own[1] - base[1]) as f32) / (per_px as f32 * ppp);
                    p.line_segment([own, own + vec2(az.sin() as f32, -az.cos() as f32) * ((far * NM / per_px) as f32 / ppp)], Stroke::new(1.0, TRACE));
                }
            }
        }
        // Sector maps: a cursor that the arrow keys move. Enter makes a spotlight image of its place.
        let mut chosen = None;
        if kind.sector() {
            let (x, y, slow, enter, ctrl, step) = ui.input(|i| {
                let k = |a, b| f64::from(i8::from(i.key_down(a)) - i8::from(i.key_down(b)));
                (k(Key::ArrowRight, Key::ArrowLeft), k(Key::ArrowUp, Key::ArrowDown), i.modifiers.shift, i.key_pressed(Key::Enter), i.modifiers.ctrl, f64::from(i.stable_dt.min(0.1)))
            });
            let free = !ctrl && !ui.ctx().egui_wants_keyboard_input();
            if free && (x != 0.0 || y != 0.0) {
                let d = (s.plot.center() - sector) * ppp;
                let (cx, cy) = self.ground.slew.unwrap_or((base[0] + f64::from(d.x) * per_px, base[1] - f64::from(d.y) * per_px));
                // From one side to the other in four seconds.
                let k = per_px * s.w as f64 * step * if slow { 0.05 } else { 0.25 };
                self.ground.slew = Some((cx + x * k, cy + y * k));
                ui.ctx().request_repaint();
            }
            if let Some((cx, cy)) = self.ground.slew {
                let q = sector + vec2(((cx - base[0]) / per_px) as f32, ((base[1] - cy) / per_px) as f32) / ppp;
                let line = Stroke::new(1.0, Color32::WHITE);
                p.hline(s.plot.min.x..=q.x - 9.0, q.y, line);
                p.hline(q.x + 9.0..=s.plot.max.x, q.y, line);
                p.vline(q.x, s.plot.min.y..=q.y - 9.0, line);
                p.vline(q.x, q.y + 9.0..=s.plot.max.y, line);
                let (dx, dy) = (cx - base[0], cy - base[1]);
                let text = format!("{:.1} {} · {:03.0}° · Enter: spotlight", self.u.far(dx.hypot(dy)), self.u.dist, dx.atan2(dy).to_degrees().rem_euclid(360.0));
                // The text stays in the display.
                if q.x < s.plot.center().x {
                    note(&p, q + vec2(12.0, -10.0), Align2::LEFT_BOTTOM, &text, Color32::WHITE);
                } else {
                    note(&p, q + vec2(-12.0, -10.0), Align2::RIGHT_BOTTOM, &text, Color32::WHITE);
                }
                if free && enter {
                    chosen = self.ground.slew.take();
                }
            }
        } else {
            self.ground.slew = None;
        }
        s.border();
        let plot = s.plot;
        let resp = ui.interact(plot, ui.id().with("sar"), Sense::click_and_drag());
        let (centre, unit) = if kind.sector() {
            let (m, ox, oy) = Self::sector_view(&s, &plan, v.own, None);
            let m1 = m * f64::from(ppp);
            (((s.w as f64 / 2.0 - ox) * m, (oy - s.h as f64 / 2.0) * m), (m1, -m1))
        } else {
            (to_image(plot.center()), (f64::from(ppp), f64::from(ppp)))
        };
        let at = plot.max - vec2(98.0, 38.0);
        let g = &mut self.ground;
        let (b, c) = (format!("{:+.0} dB", g.bright + 0.0), format!("× {:.1}", 2f32.powf(g.contrast)));
        knob(ui, at, "Bright", &mut g.bright, (-20.0, 20.0), 0.0, &b);
        knob(ui, at + vec2(62.0, 0.0), "Contrast", &mut g.contrast, (-2.0, 2.0), 0.0, &c);
        self.ground.look = Look::change(ui, "sar", &resp, look, centre, unit, 1.0);
        // A box: fine detail in a spotlight image, or a spotlight on its middle in the other images.
        if resp.drag_started_by(egui::PointerButton::Primary) {
            self.ground.corner = ui.input(|i| i.pointer.press_origin());
        }
        let mut made = None;
        if let (Some(a), Some(b)) = (self.ground.corner, resp.interact_pointer_pos()) {
            let r = Rect::from_two_pos(a, b).intersect(plot);
            ui.painter().with_clip_rect(plot).rect(r, 0.0, Color32::from_white_alpha(18), Stroke::new(1.5, Color32::WHITE), StrokeKind::Inside);
            if resp.drag_stopped_by(egui::PointerButton::Primary) {
                made = Some(r).filter(|r| r.width() > 6.0 && r.height() > 6.0);
                self.ground.corner = None;
            }
        }
        if let Some(r) = made.filter(|_| kind == Type::Spot) {
            let (a, b) = (to_image(r.min), to_image(r.max));
            // The middle of the box stays, and its size has limits.
            let size = |x: f64| (x.abs() * plan.px).clamp(8.0, 300.0);
            self.ground.boxed = (size(b.0 - a.0), size(b.1 - a.1));
            let side = 1.08 * self.ground.boxed.0.max(self.ground.boxed.1);
            let middle = plan.world((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0, v.own);
            self.ground.fine = None;
            self.c.sar.spot = Some(self.c.sar.spot.unwrap_or(plan.origin));
            self.c.sar.detail = Some((middle, side));
        }
        if let Some(q) = resp.interact_pointer_pos().filter(|_| resp.clicked_by(egui::PointerButton::Primary)).or(made.filter(|_| kind != Type::Spot).map(|r| r.center())) {
            let at = if kind.sector() {
                let d = (q - sector) * ppp;
                (base[0] + f64::from(d.x) * per_px, base[1] - f64::from(d.y) * per_px)
            } else {
                let (c, r) = to_image(q);
                plan.world(c, r, v.own)
            };
            self.spotlight(at.0, at.1);
        }
        if let Some((x, y)) = chosen {
            self.spotlight(x, y);
        }
    }

    /// GMTI is on, alone or beside an image.
    pub(super) fn moving(&self) -> bool {
        self.c.mapping() && (self.c.sar.kind == Type::Gmti || self.c.sar.gmti && !self.c.sar.kind.sector())
    }

    /// The movers on a flat image: a symbol at the measured true place, with an arrow for the
    /// direction to or from the radar, and a thin line to the place where the image shows it.
    fn draw_movers(&self, p: &Painter, plan: &Plan, v: &View, at: impl Fn(f64, f64) -> egui::Pos2) {
        let mut used: Vec<Rect> = vec![];
        // A spotlight image can be smaller than its display.
        let side = plan.rows as f64;
        let area = if plan.kind == Type::Spot { Rect::from_two_pos(at(0.0, 0.0), at(side, side)) } else { p.clip_rect() };
        let p = &p.with_clip_rect(area.intersect(p.clip_rect()));
        let own = v.own_vel[1];
        for m in &self.ground.found.movers {
            let place = |q: (f64, f64)| {
                let q = plan.pixel(q.0, q.1);
                at(q.0, q.1)
            };
            // The place at the time at which the strip shows it.
            let mut m = m.clone();
            if plan.kind == Type::Strip {
                let then = v.own[1] - own * (v.time - m.last);
                let dt = (m.pos.1 - m.away * m.range / own - then) / own;
                m.pos = (m.pos.0 + m.away * m.az.sin() * dt, m.pos.1 + m.away * m.az.cos() * dt);
            }
            let focus = self.ground.focus.iter().find(|f| f.0 == m.id);
            if let Some(f) = focus {
                m.pos = f.1;
            }
            let q = place(m.pos);
            if !p.clip_rect().contains(q) {
                continue;
            }
            // The image puts an object where the ground has the same Doppler shift.
            let shift = if plan.kind == Type::Strip { -m.away * m.range / own } else { -m.away / (own * m.az.sin().abs()) * m.range };
            let along = if plan.kind == Type::Strip { (0.0, 1.0) } else { (-m.az.sin().signum() * m.az.cos(), m.az.sin().abs()) };
            let wrong = place((m.pos.0 + along.0 * shift, m.pos.1 + along.1 * shift));
            let c = way(m.away);
            // An object in focus is at its true place in the image.
            if focus.is_none() {
                p.line_segment([q, wrong], Stroke::new(1.0, c.gamma_multiply(0.35)));
            }
            p.rect_stroke(Rect::from_center_size(q, vec2(9.0, 9.0)), 0.0, Stroke::new(1.5, c), StrokeKind::Middle);
            let u = (m.az.sin() * m.away.signum(), m.az.cos() * m.away.signum());
            let tip = place((m.pos.0 + u.0 * plan.px, m.pos.1 + u.1 * plan.px)) - q;
            let u = tip / tip.length().max(1e-3);
            let end = q + u * (10.0 + 2.0 * m.away.abs() as f32);
            p.line_segment([q + u * 5.0, end], Stroke::new(1.5, c));
            let side = vec2(-u.y, u.x) * 3.0;
            p.line_segment([end, end - u * 5.0 + side], Stroke::new(1.5, c));
            p.line_segment([end, end - u * 5.0 - side], Stroke::new(1.5, c));
            let field = Rect::from_min_size(q + vec2(7.0, -20.0), vec2(56.0, 15.0));
            if p.clip_rect().contains_rect(field) && !used.iter().any(|u| u.intersects(field)) {
                used.push(field);
                note(p, q + vec2(11.0, -13.0), Align2::LEFT_CENTER, &format!("{:.0} km/h", m.away.abs() * 3.6), c);
            }
        }
    }

    /// The list of the objects that move: the nearest to the middle of the image first.
    pub(super) fn movers_panel(&self, ui: &mut Ui, rect: Rect) {
        let f = &self.ground.found;
        let s = Scope::new(ui, rect, "MOVERS", "speed to or from the radar");
        let p = s.painter();
        let out = f.movers.iter().filter(|m| m.away > 0.0).count();
        let (x, mut y) = (s.plot.min.x + 10.0, s.plot.min.y + 6.0);
        let mut line = |cols: [(&str, Color32); 5], size: f32| {
            for ((t, c), at) in cols.iter().zip([0.0, 50.0, 118.0, 186.0, 266.0]) {
                p.text(pos2(x + at, y), Align2::LEFT_TOP, t, font(size), *c);
            }
            y += size + 5.0;
        };
        let none = ("", TEXT);
        line([(&format!("{} found", f.movers.len()), Color32::WHITE), none, (&format!("{out} away"), way(1.0)), (&format!("{} nearer", f.movers.len() - out), way(-1.0)), none], 13.0);
        line([("No.", MUTED), (self.u.dist, MUTED), ("azimuth", MUTED), ("km/h", MUTED), ("error m", MUTED)], 11.0);
        let mut list: Vec<_> = f.movers.iter().collect();
        list.sort_by(|a, b| b.last.total_cmp(&a.last).then(b.snr_db.total_cmp(&a.snr_db)));
        for m in list.iter().take((s.plot.height() / 16.0) as usize) {
            line([
                (&m.id.to_string(), MUTED),
                (&format!("{:.2}", self.u.far(m.range)), TEXT),
                (&format!("{:+.1}°", m.az.to_degrees()), TEXT),
                (&format!("{:.0} {}", m.away.abs() * 3.6, if m.away > 0.0 { "away" } else { "near" }), way(m.away)),
                (&format!("{:.0}", m.sigma), MUTED),
            ], 11.0);
        }
        s.border();
    }

    /// Ask for an image that has the height of its display, when the window keeps its size.
    fn ask_height(&mut self, h: usize) {
        let h = h.clamp(ROWS.0, ROWS.1);
        if h == self.c.sar.rows {
            self.ground.want = None;
            return;
        }
        match self.ground.want {
            Some((w, t)) if w == h => {
                if t.elapsed().as_millis() > 300 || self.ground.starts == 0 {
                    self.c.sar.rows = h;
                }
            }
            _ => self.ground.want = Some((h, Instant::now())),
        }
    }

    /// Draw a zoomed part of an image on the processor, with smooth steps between the image pixels.
    fn draw_near(&mut self, s: &Scope, look: Look, size: (usize, usize), rows: usize, at: impl Fn(&Ground, usize, usize) -> Option<f32>) -> Place {
        let (tone, mark) = (self.tone(), self.tone_mark());
        let g = &mut self.ground;
        let z = look.zoom;
        let from = (look.centre.0 - s.w as f64 / 2.0 / z, look.centre.1 - s.h as f64 / 2.0 / z);
        // With no zoom, the pixels stay whole.
        let from = if z == 1.0 { (from.0.round(), from.1.round()) } else { from };
        let key = (look, if size.0 == 0 { g.next } else { g.drawn }, mark, s.w, s.h);
        if g.seen != Some(key) {
            let split = |i: usize, f: f64| {
                let x = f + (i as f64 + 0.5) / z - 0.5;
                (x.floor(), (x - x.floor()) as f32)
            };
            let across: Vec<_> = (0..s.w).map(|i| split(i, from.0)).collect();
            // The image columns that show, in grey, one time only.
            let first = across[0].0.max(0.0) as usize;
            let last = across[s.w - 1].0.max(0.0) as usize + 1;
            let part: Vec<f32> = (first..=last).flat_map(|c| (0..rows).map(move |r| (c, r))).map(|(c, r)| at(g, c, r).map_or(-1.0, |d| level(d, tone))).collect();
            let get = |c: f64, r: f64| if c < first as f64 || c > last as f64 || r < 0.0 || r >= rows as f64 { -1.0 } else { part[(c as usize - first) * rows + r as usize] };
            let mut px = Vec::with_capacity(s.w * s.h);
            for j in 0..s.h {
                let (r, b) = split(j, from.1);
                px.extend(across.iter().map(|&(c, a)| {
                    let q = [get(c, r), get(c + 1.0, r), get(c, r + 1.0), get(c + 1.0, r + 1.0)];
                    if q.iter().any(|v| *v < 0.0) {
                        return SCOPE;
                    }
                    Color32::from_gray((((q[0] * (1.0 - a) + q[1] * a) * (1.0 - b) + (q[2] * (1.0 - a) + q[3] * a) * b) * 255.0) as u8)
                }));
            }
            g.near.set(s.ui, "near", s.w, s.h, px);
            g.seen = Some(key);
        }
        g.near.draw_as(&s.painter(), s.plot, g.tint());
        Place { from, at: s.plot.min, zoom: z }
    }

    fn draw_strip(&mut self, s: &Scope, plan: &Plan, speed: f64, dt: f32) -> Place {
        let (tone, mark) = (self.tone(), self.tone_mark());
        let g = &mut self.ground;
        // Columns come in groups: give them out at the speed of the flight.
        if !self.c.paused {
            let rate = (speed / plan.px) as f32;
            let trim = 1.0 + (g.pending.len() as f32 / (0.4 * rate) - 1.0) * 0.3;
            g.owed = (g.owed + dt * rate * trim.clamp(0.3, 2.5)).min(200.0);
            while g.owed >= 1.0 {
                g.owed -= 1.0;
                if let Some((i, c)) = g.pending.pop_front() {
                    if g.cols.is_empty() {
                        // The first columns have no full aperture, so the image starts later.
                        g.next = 0;
                        g.drawn = 0;
                    }
                    g.cols.push_back(c);
                    g.next = i + 1;
                    if g.cols.len() == 1 {
                        g.drawn = i;
                    }
                }
            }
            // Old columns stay for some time: a zoomed picture can move back to them.
            while g.cols.len() > 4 * s.w {
                g.cols.pop_front();
            }
        }
        g.shown = s.w;
        if let Some(l) = g.look {
            // The picture stays on one place of the ground. The columns of the last seconds can change.
            return self.draw_near(s, l, (0, 0), plan.rows, |g, c, r| {
                let start = g.next - g.cols.len();
                g.cols.get(c.checked_sub(start)?)?.get(r).copied()
            });
        }
        let g = &mut self.ground;
        let (w, h) = (s.w, plan.rows);
        let key = (w, h, mark, g.starts);
        let start = g.next - g.cols.len();
        // The texture is a ring: column i is always at i modulo the width.
        if g.key != Some(key) {
            g.key = Some(key);
            g.pic.set(s.ui, "sar", w, h, vec![SCOPE; w * h]);
            g.drawn = start;
        }
        g.drawn = g.drawn.max(start).max(g.next.saturating_sub(w));
        while g.drawn < g.next {
            let x = g.drawn % w;
            let n = (g.next - g.drawn).min(w - x);
            let mut px = vec![SCOPE; n * h];
            for i in 0..n {
                for (r, v) in g.cols[g.drawn + i - start].iter().enumerate() {
                    px[r * n + i] = grey(*v, tone);
                }
            }
            if let Some(t) = &mut g.pic.tex {
                t.set_partial([x, 0], ColorImage::new([n, h], px), TextureOptions::NEAREST);
            }
            g.drawn += n;
        }
        let ppp = s.ui.ctx().pixels_per_point();
        let top = ((s.h.saturating_sub(h)) / 2) as f32 / ppp;
        let place = Rect::from_min_size(s.plot.min + vec2(0.0, top), vec2(w as f32, h as f32) / ppp);
        let cut = if g.next > w { g.next % w } else { 0 };
        if let Some(t) = &g.pic.tex {
            let u = cut as f32 / w as f32;
            let x = place.min.x + (w - cut) as f32 / ppp;
            let p = s.painter();
            p.image(t.id(), Rect::from_min_max(place.min, pos2(x, place.max.y)), Rect::from_min_max(pos2(u, 0.0), pos2(1.0, 1.0)), Color32::WHITE);
            if cut > 0 {
                p.image(t.id(), Rect::from_min_max(pos2(x, place.min.y), place.max), Rect::from_min_max(pos2(0.0, 0.0), pos2(u, 1.0)), Color32::WHITE);
            }
        }
        Place { from: (g.next.saturating_sub(w) as f64, 0.0), at: place.min, zoom: 1.0 }
    }

    fn draw_spot(&mut self, s: &Scope, plan: &Plan) -> Place {
        let n = plan.rows;
        if let Some(l) = self.ground.look {
            if self.ground.fresh {
                (self.ground.fresh, self.ground.seen, self.ground.key) = (false, None, None);
            }
            return self.draw_near(s, l, (n, n), n, |g, c, r| g.image.as_ref().filter(|i| c < n && i.0.len() == n * n).map(|i| i.0[c * n + r]));
        }
        let ppp = s.ui.ctx().pixels_per_point();
        let off = |a: usize| ((a as f32 - n as f32) / 2.0).floor() / ppp;
        let place = Rect::from_min_size(s.plot.min + vec2(off(s.w), off(s.h)), vec2(n as f32, n as f32) / ppp);
        let (tone, mark) = (self.tone(), self.tone_mark());
        let g = &mut self.ground;
        let key = (n, n, mark, g.starts);
        if let Some((v, _)) = g.image.as_ref().filter(|i| i.0.len() == n * n) {
            if g.fresh || g.key != Some(key) {
                g.key = Some(key);
                g.fresh = false;
                let px = (0..n * n).map(|i| grey(v[i % n * n + i / n], tone)).collect();
                g.pic.set(s.ui, "sar", n, n, px);
            }
            g.pic.draw_as(&s.painter(), place, g.tint());
        }
        Place { from: (0.0, 0.0), at: place.min, zoom: 1.0 }
    }

    /// Metres on the ground for each pixel of a sector, and the pixel of the aircraft: x and y.
    fn sector_view(s: &Scope, plan: &Plan, own: [f64; 3], look: Option<Look>) -> (f64, f64, f64) {
        if let Some(l) = look {
            let m = Self::sector_view(s, plan, own, None).0 / l.zoom;
            return (m, s.w as f64 / 2.0 - l.centre.0 / m, s.h as f64 / 2.0 + l.centre.1 / m);
        }
        let ground = |r: f64| (r * r - own[2] * own[2]).max(1.0).sqrt();
        let (w, h) = (s.w as f64, s.h as f64);
        let far = ground(plan.near + DBS_ROWS as f64 * plan.px);
        if !plan.kind.patch() {
            let m = (far / (0.95 * h)).max(far * DBS_HALF.sin() * 2.0 / (0.98 * w));
            return (m, w / 2.0, h - ((h - far / m) / 2.0).max(0.0).floor());
        }
        // A patch fills the display, and the aircraft is usually below it.
        let mut b = [f64::MAX, f64::MIN, f64::MAX, f64::MIN];
        for d in [ground(plan.near), far] {
            for i in -12..=12 {
                let a = plan.mid + f64::from(i) / 12.0 * plan.half;
                let (x, y) = (d * a.sin(), d * a.cos());
                b = [b[0].min(x), b[1].max(x), b[2].min(y), b[3].max(y)];
            }
        }
        let m = ((b[1] - b[0]) / (0.98 * w)).max((b[3] - b[2]) / (0.95 * h));
        (m, w / 2.0 - (b[0] + b[1]) / 2.0 / m, h / 2.0 + (b[2] + b[3]) / 2.0 / m)
    }

    fn draw_dbs(&mut self, s: &Scope, plan: &Plan, own: [f64; 3]) -> egui::Pos2 {
        let look = self.ground.look;
        let (m, ox, oy) = Self::sector_view(s, plan, own, look);
        let (w, h) = (s.w, s.h);
        // The ground is dim below the movers.
        let gain = self.tone().0 - if plan.kind == Type::Gmti { 9.0 } else { 0.0 };
        let (tone, mark) = (self.tone(), self.tone_mark());
        let g = &mut self.ground;
        let key = (w, h, mark, g.starts);
        if g.key.map(|k| (k.0, k.1, k.3)) != Some((w, h, g.starts)) || g.table.len() != w * h || g.spread != look {
            g.spread = look;
            let across = DBS_COLS as f64 / (2.0 * plan.half);
            g.table = (0..w * h)
                .map(|i| {
                    let (x, y) = (((i % w) as f64 + 0.5 - ox) * m, (oy - (i / w) as f64 - 0.5) * m);
                    let (a, d) = (crate::dsp::wrap(x.atan2(y) - plan.mid), x.hypot(y).max(1.0));
                    let row = (d.hypot(own[2]) - plan.near) / plan.px;
                    if a.abs() >= plan.half || row < 0.0 || row >= DBS_ROWS as f64 {
                        return [0; 3];
                    }
                    // Near the aircraft, a pixel covers more than one azimuth column.
                    let n = (across * m / d).ceil().clamp(1.0, 40.0);
                    let c = ((a + plan.half) * across - n / 2.0 + 0.5).clamp(0.0, DBS_COLS as f64 - n);
                    [c as u16, n as u16, row as u16]
                })
                .collect();
            g.fresh = true;
        }
        if g.fresh || g.key != Some(key) {
            g.key = Some(key);
            g.fresh = false;
            let polar = &g.polar;
            // Power of each cell one time only: the mean of some columns must use power.
            let power: Vec<f32> = polar.iter().map(|d| 10f32.powf(d / 10.0)).collect();
            let px = g.table.iter().map(|&[c, n, r]| {
                if n == 0 {
                    return SCOPE;
                }
                let i = c as usize * DBS_ROWS + r as usize;
                let v = if n == 1 { polar[i] } else { crate::dsp::db((0..n as usize).map(|k| power[i + k * DBS_ROWS]).sum::<f32>() / f32::from(n)) };
                if polar[i] == f32::NEG_INFINITY { SCOPE } else { grey(v, (gain, tone.1)) }
            });
            let px = px.collect();
            g.pic.set(s.ui, "sar", w, h, px);
        }
        g.pic.draw_as(&s.painter(), s.plot, g.tint());
        // The place of the aircraft.
        s.plot.min + vec2(ox as f32, oy as f32) / s.ui.ctx().pixels_per_point()
    }

    /// Objects that move: a square where the image shows them, and a line to their true place.
    fn draw_marks(&self, p: &Painter, plan: &Plan, at: impl Fn(f64, f64) -> egui::Pos2) {
        // One label for a group: labels must not cover each other.
        let mut used: Vec<Rect> = vec![];
        for m in &self.ground.marks {
            let (a, b) = (plan.pixel(m.image.0, m.image.1), plan.pixel(m.real.0, m.real.1));
            let (a, b) = (at(a.0, a.1), at(b.0, b.1));
            p.line_segment([a, b], Stroke::new(1.0, OK.gamma_multiply(0.6)));
            p.rect_stroke(Rect::from_center_size(a, vec2(16.0, 16.0)), 0.0, Stroke::new(1.0, OK), StrokeKind::Middle);
            cross(p, b.x, b.y, FAULT);
            let field = Rect::from_min_size(a + vec2(8.0, -18.0), vec2(100.0, 16.0));
            if p.clip_rect().contains_rect(field) && !used.iter().any(|u| u.intersects(field)) {
                used.push(field);
                note(p, a + vec2(12.0, -10.0), Align2::LEFT_CENTER, &format!("{} {:.0} m/s", m.kind.name(), m.speed), OK);
            }
        }
    }

    /// The map: the ground, the beam, the tracks and the area of the SAR image. North is up,
    /// and that is also the direction of flight.
    pub(super) fn map(&mut self, ui: &mut Ui, rect: Rect) {
        let Some(v) = self.view.clone() else { return };
        let ground = self.c.platform == Platform::Ground;
        let sar = self.c.mapping();
        let s = Scope::new(ui, rect, "", &format!("north up · {}{}", self.u.dist, if sar { " · click: spotlight" } else { "" }));
        self.side_titles(ui, rect);
        let full = !sar && self.c.scan >= 180.0;
        let scale = if sar { 1.2 * self.c.sar.range } else { self.c.scale };
        let below = if ground || full { 0.5 } else if sar { 0.3 } else { 0.12 };
        let mut own = pos2(s.plot.center().x, s.plot.max.y - s.plot.height() * below);
        let ppp = ui.ctx().pixels_per_point();
        // Points for one nautical mile. The range circle must fit.
        let up = (own.y - s.plot.min.y).min(if full || ground || sar { s.plot.width() / 2.0 } else { f32::MAX });
        let mut k = 0.95 * up / scale as f32;
        // Metres to the right and down for one point, and the middle of the map, with no zoom.
        let unit = (NM / f64::from(k), -NM / f64::from(k));
        let usual = (0.0, f64::from(s.plot.center().y - own.y) * unit.1);
        let look = self.ground.map_look;
        let zoom = look.map_or(1.0, |l| l.zoom);
        if let Some(l) = look {
            k *= zoom as f32;
            own = s.plot.center() - vec2((l.centre.0 * zoom / unit.0) as f32, (l.centre.1 * zoom / unit.1) as f32);
            // Whole pixels, so that the ground does not change its shape.
            own = pos2((own.x * ppp).round() / ppp, (own.y * ppp).round() / ppp);
        }
        self.map_ground(&s, NM / f64::from(k * ppp), ((own.x - s.plot.min.x) * ppp, f64::from((s.plot.max.y - own.y) * ppp)), v.own, ground);
        let p = s.painter();
        let at = |x: f64, y: f64| own + vec2(((x - v.own[0]) / NM) as f32 * k, -((y - v.own[1]) / NM) as f32 * k);
        let shown = nice(scale * self.u.far / 2.5 / zoom);
        let step = shown / self.u.far;
        let digits = (-shown.log10().floor()).max(0.0) as usize;
        if look.is_some() {
            // The rings that cross the display. A part of a large ring is a line with many corners.
            let to = [s.plot.left_top(), s.plot.right_top(), s.plot.left_bottom(), s.plot.right_bottom()].map(|q| (q - own).length());
            let far = f64::from(to.iter().copied().fold(0.0, f32::max) / k);
            let near = f64::from((s.plot.clamp(own) - own).length() / k);
            let away = s.plot.center() - own;
            let (mid, half) = if s.plot.contains(own) { (0.0, std::f32::consts::PI) } else { (away.x.atan2(-away.y), 1.7) };
            for i in ((near / step).ceil().max(1.0) as i64..=(far / step) as i64).take(60) {
                let r = (step * i as f64) as f32 * k;
                let arc = (-240..=240).map(|j| mid + half * j as f32 / 240.0).map(|a| own + vec2(a.sin(), -a.cos()) * r).collect();
                p.add(egui::Shape::line(arc, Stroke::new(1.0, GRID.gamma_multiply(1.4))));
                let x = own.x.clamp(s.plot.min.x + 2.0, s.plot.max.x - 34.0);
                let up = (r * r - (x - own.x).powi(2)).max(0.0).sqrt();
                for y in [own.y - up, own.y + up] {
                    p.text(pos2(x + 4.0, y), Align2::LEFT_TOP, format!("{:.digits$}", step * i as f64 * self.u.far), font(10.5), MUTED);
                }
            }
        }
        for i in 1..=8 {
            let r = step * f64::from(i);
            if look.is_none() && r <= scale * 1.6 {
                p.circle_stroke(own, r as f32 * k, Stroke::new(1.0, GRID.gamma_multiply(1.4)));
                p.text(own + vec2(4.0, -(r as f32) * k), Align2::LEFT_TOP, format!("{:.0}", r * self.u.far), font(10.5), MUTED);
            }
        }
        let ray = |az: f64, r: f64| own + vec2(az.sin() as f32, -az.cos() as f32) * (r as f32 * k);
        let wedge = |az: f64, half: f64, r: f64, c: Color32| {
            let mut pts = vec![own];
            pts.extend((0..=6).map(|i| ray(az + (f64::from(i) / 3.0 - 1.0) * half, r)));
            p.add(egui::Shape::convex_polygon(pts, c, Stroke::NONE));
        };
        // Airways and their waypoints.
        for [a, b] in if sar { &[][..] } else { &v.airways[..] } {
            let (a, b) = (at(a.0, a.1), at(b.0, b.1));
            p.line_segment([a, b], Stroke::new(1.0, TRACE.gamma_multiply(0.28)));
            for q in [a, b] {
                p.add(egui::Shape::closed_line(vec![q + vec2(0.0, -4.0), q + vec2(3.5, 2.5), q + vec2(-3.5, 2.5)], Stroke::new(1.0, TRACE.gamma_multiply(0.5))));
            }
        }
        let az = v.sar.map_or(v.az, |x| x.0);
        wedge(az, spread(v.hw.bw_az / 2.0, v.el.abs()).clamp(0.006, 0.7), 2.0 * scale, TRACE.gamma_multiply(0.30));
        if let Some(plan) = self.ground.plan.as_ref().filter(|p| sar && p.kind == self.c.sar.kind) {
            let n = plan.rows as f64;
            let corners: Vec<egui::Pos2> = match plan.kind {
                Type::Strip => {
                    let (a, b) = (self.ground.next.saturating_sub(self.ground.cols.len().min(self.ground.shown)) as f64, self.ground.next as f64);
                    [(a, 0.0), (b, 0.0), (b, n), (a, n)].iter().map(|q| plan.world(q.0, q.1, v.own)).map(|q| at(q.0, q.1)).collect()
                }
                Type::Spot => [(0.0, 0.0), (n, 0.0), (n, n), (0.0, n)].iter().map(|q| plan.world(q.0, q.1, v.own)).map(|q| at(q.0, q.1)).collect(),
                _ => {
                    let g = |c: f64, r: f64| {
                        let q = plan.world(c, r, v.own);
                        at(q.0, q.1)
                    };
                    let c = |i: i32| f64::from(i) / 24.0 * DBS_COLS as f64;
                    (0..=24).map(|i| g(c(i), DBS_ROWS as f64)).chain((0..=24).rev().map(|i| g(c(i), 0.0))).collect()
                }
            };
            let mut line = corners.clone();
            line.push(corners[0]);
            if !plan.kind.sector() {
                p.add(egui::Shape::convex_polygon(corners.clone(), AMBER.gamma_multiply(0.18), Stroke::NONE));
            }
            p.add(egui::Shape::line(line, Stroke::new(1.0, AMBER)));
            if plan.kind == Type::Spot {
                // The area is small on the map.
                p.circle_stroke(at(plan.origin.0, plan.origin.1), 9.0, Stroke::new(1.5, AMBER));
            }
        } else if !sar && !full {
            let mid = self.c.middle().to_radians();
            for a in [-1.0, 1.0] {
                p.line_segment([own, ray(mid + a * self.c.scan.to_radians(), 2.0 * scale)], Stroke::new(1.0, LINE));
            }
        }
        if !sar {
            for t in &v.tracks {
                let dt = v.time - t.last;
                let q = at(t.pos[0] + t.vel[0] * dt, t.pos[1] + t.vel[1] * dt);
                p.rect_stroke(Rect::from_center_size(q, vec2(10.0, 10.0)), 0.0, Stroke::new(1.0, Color32::WHITE), StrokeKind::Middle);
                p.line_segment([q, q + vec2(t.vel[0] as f32, -t.vel[1] as f32) * (60.0 / NM as f32 * k)], Stroke::new(1.0, Color32::WHITE));
            }
            if let Some(t) = &v.stt {
                let q = ray(t.az, t.range * t.el.cos() / NM);
                p.circle_stroke(q, 9.0, Stroke::new(1.5, if t.hold { TRACE } else if t.coast < 0.15 { OK } else { AMBER }));
            }
            let mut used = vec![];
            for t in v.truth.iter().filter(|t| t.look.visible) {
                let q = ray(t.look.az, t.look.range * t.look.el.cos() / NM);
                if self.truth {
                    cross(&p, q.x, q.y, FAULT);
                }
                if self.hint {
                    hint(&p, s.plot, q, &t.name(), &mut used);
                }
            }
        }
        if ground {
            p.circle_filled(own, 4.0, Color32::WHITE);
        } else {
            p.add(egui::Shape::convex_polygon(vec![own + vec2(0.0, -8.0), own + vec2(6.0, 7.0), own + vec2(-6.0, 7.0)], Color32::WHITE, Stroke::NONE));
        }
        s.border();
        let plot = s.plot;
        let resp = ui.interact(plot, ui.id().with("map"), Sense::click_and_drag());
        self.ground.map_look = Look::change(ui, "map", &resp, look, usual, unit, 0.25);
        if let Some(q) = resp.interact_pointer_pos()
            && resp.clicked()
        {
            let d = (q - own) / k;
            let (x, y) = (f64::from(d.x) * NM, -f64::from(d.y) * NM);
            if sar {
                self.spotlight(v.own[0] + x, v.own[1] + y);
            } else {
                let (az, r) = (wrap(x.atan2(y)), x.hypot(y));
                self.click(ui, &resp, az, r);
            }
        }
    }

    /// The ground below the map: sea, land, woods and towns, or hills for the ground radar.
    /// `m`: metres for each pixel. `below`: pixels below the radar.
    fn map_ground(&mut self, s: &Scope, m: f64, (left, below): (f32, f64), own: [f64; 3], ground: bool) {
        let g = &mut self.ground;
        let key = (m.to_bits(), s.w, s.h, ground, left.to_bits());
        // The rows have fixed places on the ground, so the picture moves by whole pixels.
        let top = (own[1] / m - below).floor() as i64 + s.h as i64;
        let same = g.map_key == Some(key);
        if same && top == g.map_top {
            g.map.draw(&s.painter(), s.plot);
            return;
        }
        let row = |j: i64| -> Vec<Color32> {
            (0..s.w)
                .map(|i| {
                    let (x, y) = (own[0] + (i as f64 + 0.5 - f64::from(left)) * m, (j as f64 + 0.5) * m);
                    let rgb = |r: f64, g: f64, b: f64| Color32::from_rgb(r as u8, g as u8, b as u8);
                    if ground {
                        let h = (crate::clutter::hill(x, y) / 300.0).min(1.0);
                        return rgb(20.0 + 58.0 * h, 24.0 + 44.0 * h, 24.0 + 16.0 * h);
                    }
                    let q = scene::coarse(x, y);
                    match q {
                        q if q < 0.01 => rgb(14.0, 26.0, 40.0),
                        q if q > 0.4 => rgb(92.0, 84.0, 72.0),
                        q if q > 0.12 => rgb(24.0, 50.0, 32.0),
                        q if q < 0.02 => rgb(70.0, 74.0, 80.0),
                        q => rgb(30.0 + 160.0 * q, 36.0 + 160.0 * q, 26.0 + 80.0 * q),
                    }
                })
                .collect()
        };
        let new = top - g.map_top;
        if !same || !(0..s.h as i64).contains(&new) {
            g.map_rows = (0..s.h as i64).map(|i| row(top - 1 - i)).collect();
        } else {
            for i in 0..new {
                g.map_rows.push_front(row(g.map_top + i));
            }
            g.map_rows.truncate(s.h);
        }
        g.map_key = Some(key);
        g.map_top = top;
        let px = g.map_rows.iter().flatten().copied().collect();
        g.map.set(s.ui, "map", s.w, s.h, px);
        g.map.draw(&s.painter(), s.plot);
    }

    /// The titles of the side display: the map, the height, and the type in a lock.
    pub(super) fn side_titles(&mut self, ui: &Ui, rect: Rect) {
        let mut x = rect.min.x + 4.0;
        let now = if self.shows_id() { "ID" } else if self.map_side { "MAP" } else { "HEIGHT" };
        for name in ["ID", "MAP", "HEIGHT"] {
            if name == "ID" && !self.has_id() || name == "HEIGHT" && self.c.mapping() {
                continue;
            }
            let on = name == now;
            let g = ui.painter().layout_no_wrap(name.into(), font(12.0), Color32::PLACEHOLDER);
            let r = Rect::from_min_size(pos2(x, rect.min.y + 3.0), g.size());
            let resp = ui.interact(r.expand2(vec2(4.0, 2.0)), ui.id().with(name), Sense::click());
            let c = if on { AMBER } else if resp.hovered() { Color32::WHITE } else { MUTED };
            ui.painter().galley(r.min, g, c);
            if !on {
                ui.painter().hline(r.x_range(), r.max.y, Stroke::new(1.0, c));
            }
            if resp.on_hover_text("Show this display here (N)").clicked() {
                self.id_side = name == "ID";
                if name != "ID" {
                    self.map_side = name == "MAP";
                }
            }
            x = r.max.x + 14.0;
        }
    }

    /// The settings of the ground map modes.
    pub(super) fn sar_settings(&mut self, ui: &mut Ui) {
        heading(ui, "GROUND MAP");
        let s = &mut self.c.sar;
        let old = s.kind;
        // The three types of beam sharpening have one button here, and their own line below it.
        let mut kind = if s.kind.patch() { Type::Dbs } else { s.kind };
        let shown = kind;
        choice(ui, "Type", &mut kind, &[(Type::Strip, "Strip"), (Type::Spot, "Spotlight"), (Type::Dbs, "DBS"), (Type::Gmti, "GMTI")][usize::from(s.gimbal < 90.0)..]);
        if kind != shown {
            s.kind = kind;
        }
        if s.kind.dbs() {
            choice(ui, "Sharpness", &mut s.kind, &[(Type::Dbs, "DBS"), (Type::Dbs1, "DBS1"), (Type::Dbs2, "DBS2")]);
        }
        if s.kind.patch() {
            let limit = s.kind.aim_limit(s.gimbal);
            s.aim = s.aim.clamp(-limit, limit);
            slide(ui, "Centre", &mut s.aim, -limit..=limit, 1.0, "°");
        }
        if s.kind != old {
            s.spot = None;
            s.res = if s.kind == Type::Spot { 1.0 } else { s.res.max(3.0) };
        }
        match s.kind {
            Type::Strip => {
                choice(ui, "Detail", &mut s.res, &[(10.0, "10 m"), (3.0, "3 m"), (1.0, "1 m")]);
                choice(ui, "Looks", &mut s.looks, &[(1, "1"), (2, "2"), (3, "3"), (4, "4")]);
            }
            Type::Spot => choice(ui, "Detail", &mut s.res, &[(3.0, "3 m"), (1.0, "1 m"), (0.3, "0.3 m")]),
            _ => {}
        }
        if !s.kind.sector() {
            let side = s.right;
            choice(ui, "Look", &mut s.right, &[(false, "Left, sea"), (true, "Right, land")]);
            if side != s.right {
                s.spot = None;
            }
            choice(ui, "Movers", &mut s.gmti, &[(false, "Off"), (true, "GMTI")]);
        }
        let metric = self.u == METRIC;
        slide_as(ui, "Range", &mut s.range, self.u.far, if metric { 10.0..=74.0 } else { 5.0..=40.0 }, if metric { 1.0 } else { 0.5 }, self.u.dist);
        if s.kind == Type::Spot && ui.button("Next place").on_hover_text("Make an image of the next airfield, town, depot or lake").clicked() {
            s.spot = None;
            let v = self.view.as_ref().map(|v| v.own);
            if let Some(own) = v {
                s.spot = Some(s.landmark(own, 20.0));
                s.detail = None;
            }
        }
    }
}

impl Ground {
    /// A new spotlight image goes across the display in this time, seconds.
    const WIPE: f32 = 0.6;

    /// Move the next part of a new spotlight image into the display. The edge of the new part is a
    /// line at the azimuth of the antenna `az`, as on a display with the nose of the aircraft up.
    pub(super) fn wipe(&mut self, dt: f32, az: f64) {
        let (Some(new), Some((img, _))) = (&self.target, &mut self.image) else { return };
        let n = (new.len() as f64).sqrt().round() as usize;
        // Across the line, to the right. The pass goes from one corner of the image to the other.
        let (mx, my) = (az.cos().abs() as f32, (az.sin() * az.cos().signum()) as f32);
        let half = (mx + my.abs()) / 2.0;
        let edge = |part: f32| if part <= 0.0 { f32::NEG_INFINITY } else if part >= 1.0 { f32::INFINITY } else { (2.0 * part - 1.0) * half };
        let from = edge(self.wiped);
        self.wiped += dt / Self::WIPE;
        let to = edge(self.wiped);
        let img = Arc::make_mut(img);
        for c in 0..n {
            let x = ((c as f32 + 0.5) / n as f32 - 0.5) * mx;
            for r in 0..n {
                let u = x + ((r as f32 + 0.5) / n as f32 - 0.5) * my;
                if u > from && u <= to {
                    img[c * n + r] = new[c * n + r];
                }
            }
        }
        self.fresh = true;
        let to = if self.wiped >= 1.0 { n } else { 0 };
        if to == n && self.stale {
            // One more pass puts the newest image in all columns.
            (self.stale, self.wiped) = (false, 0.0);
        } else if to == n {
            self.image.as_mut().expect("an image").0 = self.target.take().expect("a new image");
        }
    }

    /// The tint of a radar picture: `KEEP` holds its grey levels in a skin with one colour.
    fn tint(&self) -> Color32 {
        if self.keep { super::skin::KEEP } else { Color32::WHITE }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A new spotlight image moves in from the left, column after column.
    #[test]
    fn wipe() {
        let mut g = Ground::default();
        g.take(vec![Out::Image(Arc::new(vec![1.0; 16]), 0.5)]);
        g.wipe(Ground::WIPE, 0.0);
        assert_eq!(*g.image.as_ref().unwrap().0, vec![1.0; 16]);
        g.take(vec![Out::Image(Arc::new(vec![2.0; 16]), 1.0)]);
        g.wipe(Ground::WIPE / 2.0, 0.0);
        let v = g.image.as_ref().unwrap();
        assert_eq!((&v.0[..8], &v.0[8..], v.1), (&[2.0; 8][..], &[1.0; 8][..], 1.0));
        // A newer image in the middle of the pass: the pass continues, and one more pass follows.
        g.take(vec![Out::Image(Arc::new(vec![3.0; 16]), 1.0)]);
        g.wipe(Ground::WIPE, 0.0);
        assert_eq!((&g.image.as_ref().unwrap().0[..8], &g.image.as_ref().unwrap().0[8..]), (&[2.0; 8][..], &[3.0; 8][..]));
        g.wipe(Ground::WIPE, 0.0);
        assert!(g.target.is_none() && *g.image.as_ref().unwrap().0 == vec![3.0; 16]);
        // The antenna at 45 degrees to the right: the edge is a line at 45 degrees.
        g.take(vec![Out::Image(Arc::new(vec![4.0; 16]), 1.0)]);
        g.wipe(Ground::WIPE / 2.0, std::f64::consts::FRAC_PI_4);
        let v = &g.image.as_ref().unwrap().0;
        let new: Vec<(usize, usize)> = (0..16).filter(|i| v[*i] == 4.0).map(|i| (i / 4, i % 4)).collect();
        assert!(new.len() == 10 && new.iter().all(|(c, r)| c + r <= 3));
    }
}
