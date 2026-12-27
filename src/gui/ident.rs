//! The displays for the type of the locked target: the ID panel and the large ISAR page.

use super::*;
use crate::ident::{BURST_PRF, Id};

/// Darkest level of an ISAR image, dB from the peak.
const DARK: f32 = -38.0;

/// Colour of the decision: green when it is safe.
fn sure(id: &Id) -> Color32 {
    if id.name().is_some() { OK } else { AMBER }
}

impl App {
    /// The ID display is on the screen: in a lock, until the user selects another one.
    pub(super) fn shows_id(&self) -> bool {
        self.id_side && self.has_id()
    }

    /// There is a target for the ID display: a lock, or a selected track.
    pub(super) fn has_id(&self) -> bool {
        let selected = self.picked.0.is_some() && self.clock >= self.picked.1 && self.view.as_ref().is_some_and(|v| v.stt.is_none());
        self.locked_on() || selected && !self.c.mapping()
    }

    /// The ID display with no ID: the data of the selected track, and what the radar needs.
    fn no_id(&self, p: &Painter, r: Rect, v: &View) {
        let c = r.center();
        let Some(t) = v.tracks.iter().find(|t| v.stt.is_none() && v.picked == Some(t.id)) else {
            let text = if v.stt.is_some_and(|s| s.locked()) { "no ID: the lock is not on a clear aircraft echo" } else { "wait for a steady lock on a target" };
            p.text(c, Align2::CENTER_CENTER, text, font(12.0), MUTED);
            return;
        };
        let pos: [f64; 3] = std::array::from_fn(|i| t.pos[i] + t.vel[i] * (v.time - t.last) - v.own[i]);
        let range = pos[0].hypot(pos[1]).hypot(pos[2]);
        let course = t.vel[0].atan2(t.vel[1]).to_degrees().rem_euclid(360.0);
        let u = self.u;
        p.text(c - vec2(0.0, 34.0), Align2::CENTER_CENTER, t.kind.map_or("SELECTED TRACK", |k| k.0), font(20.0), if t.kind.is_some() { OK } else { TRACE });
        let data = format!("{:.1} {} · {:.0} {} · {:.0} {} · course {course:.0}°", u.far(range), u.dist, u.height(pos[2] + v.own[2]), u.alt, t.vel[0].hypot(t.vel[1]) / KT * u.far, u.speed);
        p.text(c - vec2(0.0, 6.0), Align2::CENTER_CENTER, data, font(12.0), TEXT);
        let beams = v.hw.array && v.mode != Mode::Pulse;
        let text = if beams { "track beams measure this target now" } else { "double-click the track for an STT lock: this antenna needs it for the ID" };
        p.text(c + vec2(0.0, 18.0), Align2::CENTER_CENTER, text, font(12.0), MUTED);
    }

    pub(super) fn locked_on(&self) -> bool {
        !self.c.mapping() && self.c.digital() && self.view.as_ref().and_then(|v| v.stt.as_ref()).is_some_and(|s| !s.hold)
    }

    /// The small display: image, type, engine lines and range profile.
    pub(super) fn id_panel(&mut self, ui: &mut Ui, rect: Rect) {
        let Some(v) = self.view.clone() else { return };
        let s = Scope::new(ui, rect, "", "click: large ISAR page");
        self.side_titles(ui, rect);
        let p = s.painter();
        let size = s.plot.height().min(s.plot.width() * 0.45);
        let left = Rect::from_min_size(s.plot.min, vec2(size, s.plot.height()));
        let right = Rect::from_min_max(pos2(left.max.x + 12.0, s.plot.min.y + 6.0), s.plot.max - vec2(8.0, 6.0));
        match v.id.as_deref() {
            Some(id) => {
                self.isar(ui, &p, left, id);
                p.vline(left.max.x, s.plot.y_range(), Stroke::new(1.0, LINE));
                name(&p, right.min, id, 26.0);
                bars(&p, Rect::from_min_size(right.min + vec2(0.0, 36.0), vec2(right.width(), 0.0)), id, 3);
                let y = right.min.y + 92.0;
                let half = (right.max.y - y - 8.0) / 2.0;
                if half > 24.0 {
                    let all = Rect::from_min_size(pos2(right.min.x, y), vec2(right.width(), half));
                    let cut = (all.min.x + all.width() * if id.zoom.is_some() { 0.6 } else { 1.0 }).round();
                    lines(&p, Rect::from_min_max(all.min, pos2(cut, all.max.y)), id);
                    if let Some(z) = id.zoom {
                        sideband(&p, Rect::from_min_max(pos2(cut + 4.0, all.min.y), all.max), id, z);
                    }
                    profile(&p, Rect::from_min_size(pos2(right.min.x, y + half + 8.0), vec2(right.width(), half)), id);
                }
            }
            None => {
                self.no_id(&p, s.plot, &v);
            }
        }
        s.border();
        if ui.interact(s.plot, ui.id().with("id"), Sense::click()).on_hover_text("Show the large ISAR page (R)").clicked() {
            self.isar_page = true;
        }
        // After the click area of the panel, so that the button is on top.
        self.hear(ui, right.right_top(), v.id.as_deref());
    }

    /// The button for the sound of the engine sideband. `at`: its right top corner.
    fn hear(&mut self, ui: &mut Ui, at: egui::Pos2, id: Option<&Id>) {
        let Some(id) = id.filter(|i| !i.simple && self.locked_on()) else { return };
        let on = self.c.hear;
        let text = if !on { "Hear" } else if id.zoom.is_none() { "no lines" } else if self.mix.mute { "muted" } else { "Hearing" };
        let b = egui::Button::new(RichText::new(text).color(if on { Color32::WHITE } else { TEXT })).fill(if on { SELECT } else { BAR });
        let r = Rect::from_min_size(at - vec2(72.0, 0.0), vec2(72.0, 22.0));
        if ui.put(r, b).on_hover_text("Hear the engine sideband, moved to the audio band. The PRF tone stops.").clicked() {
            self.c.hear = !on;
        }
    }

    /// The large display: ISAR at the left, and NCTR at the right.
    pub(super) fn id_page(&mut self, ui: &mut Ui, r: Rect) {
        let Some(v) = self.view.clone() else { return };
        let x = (r.min.x + r.width() * 0.6).round();
        let gap = 2.0;
        let id = v.id.as_deref();
        let note = id.and_then(|i| i.image.as_ref()).map_or(String::new(), |m| format!("{:.2} m along · {:.2} m across · click: back to the scopes", m.res, m.across));
        let s = Scope::new(ui, Rect::from_min_max(r.min, pos2(x - gap, r.max.y)), "ISAR", if note.is_empty() { "click: back to the scopes" } else { &note });
        let p = s.painter();
        if let Some(id) = id {
            self.isar(ui, &p, s.plot, id);
        } else {
            self.no_id(&p, s.plot, &v);
        }
        s.border();
        let back = ui.interact(s.plot, ui.id().with("isar"), Sense::click()).clicked();
        let h = r.height();
        let part = |a: f32, b: f32| Rect::from_min_max(pos2(x + gap, (r.min.y + a * h).round() + if a > 0.0 { gap } else { 0.0 }), pos2(r.max.x, (r.min.y + b * h).round() - if b < 1.0 { gap } else { 0.0 }));
        let s = Scope::new(ui, part(0.0, 0.42), "NCTR", "type of the target");
        if let Some(id) = id {
            let p = s.painter();
            let at = s.plot.min + vec2(12.0, 8.0);
            name(&p, at, id, 36.0);
            let mut facts = vec![format!("aspect {:.0}°", id.aspect)];
            if id.length > 0.0 {
                facts.push(format!("length {:.0} m", id.length));
            }
            if let Some(f) = id.blade_rate {
                facts.push(format!("blade rate {f:.0} Hz"));
            }
            facts.push(format!("{:.0} s", id.time));
            p.text(at + vec2(0.0, 46.0), Align2::LEFT_TOP, facts.join(" · "), font(11.0), MUTED);
            let n = ((s.plot.height() - 84.0) / 18.0).clamp(0.0, 11.0) as usize;
            bars(&p, Rect::from_min_size(at + vec2(0.0, 72.0), vec2(s.plot.width() - 24.0, 0.0)), id, n);
        }
        s.border();
        let corner = s.plot.right_top();
        self.hear(ui, corner + vec2(-10.0, 8.0), id);
        let s = Scope::new(ui, part(0.42, 0.71), "RANGE PROFILE", "blue: measured · amber: library");
        if let Some(id) = id {
            profile(&s.painter(), s.plot, id);
            let w = id.window / 2.0;
            s.x_ticks(s.x(-w, w), &even(-w, w, 4, |v| format!("{v:+.0} m")), false);
        }
        s.border();
        let s = Scope::new(ui, part(0.71, 1.0), "ENGINE LINES", "kHz from the body line · boxes: the lines of the type");
        if let Some(id) = id {
            // The marked sideband has its own part at the right.
            let cut = (s.plot.min.x + s.plot.width() * if id.zoom.is_some() { 0.58 } else { 1.0 }).round();
            let full = Rect::from_min_max(s.plot.min, pos2(cut, s.plot.max.y));
            lines(&s.painter(), full, id);
            let w = BURST_PRF / 2e3;
            s.x_ticks(Axis(-w, w, full.min.x, full.max.x), &[-8.0, -4.0, 0.0, 4.0, 8.0].map(|v| (v, format!("{v:+.0}"))), false);
            if let Some((lo, hi)) = id.zoom {
                let part = Rect::from_min_max(pos2(cut + 4.0, s.plot.min.y), s.plot.max);
                sideband(&s.painter(), part, id, (lo, hi));
                let (a, b) = (lo / 1e3, hi / 1e3);
                s.x_ticks(Axis(a, b, part.min.x, part.max.x), &[0.2, 0.5, 0.8].map(|k| (a + (b - a) * k, format!("{:+.2}", a + (b - a) * k))), false);
            }
        }
        s.border();
        if back {
            self.isar_page = false;
        }
    }

    /// The ISAR image in the middle of a place, or why there is none.
    fn isar(&mut self, ui: &Ui, p: &Painter, place: Rect, id: &Id) {
        let Some(m) = &id.image else {
            let text: [&str; 2] = if id.simple { ["no ISAR in Pulse:", "the mode has no Doppler"] } else { ["ISAR needs another view angle:", "a turn, or a flight across"] };
            let c = place.center();
            p.text(c - vec2(0.0, 16.0), Align2::CENTER_CENTER, text[0], font(12.0), MUTED);
            p.text(c, Align2::CENTER_CENTER, text[1], font(12.0), MUTED);
            if !id.simple {
                p.text(c + vec2(0.0, 20.0), Align2::CENTER_CENTER, format!("{:.2}° of {:.1}°", id.turned, id.need), font(12.0), AMBER);
            }
            return;
        };
        let ppp = ui.ctx().pixels_per_point();
        let n = (place.width().min(place.height()) * ppp).floor() as usize;
        if n < 16 {
            return;
        }
        let key = (Arc::as_ptr(m) as usize, n);
        if self.isar_key != key {
            self.isar_key = key;
            // Make the picture in the size of the display: one value for each pixel.
            let v: Vec<f32> = m.db.iter().map(|d| 10f32.powf(d.max(-60.0) / 20.0)).collect();
            let k = m.n as f32 / n as f32;
            let at: Vec<(usize, f32)> = (0..n).map(|i| ((i as f32 + 0.5) * k - 0.5).clamp(0.0, m.n as f32 - 1.001)).map(|x| (x as usize, x.fract())).collect();
            let px = (0..n * n)
                .map(|i| {
                    let ((x, a), (y, b)) = (at[i % n], at[i / n]);
                    let q = |x: usize, y: usize| v[y * m.n + x];
                    let e = (q(x, y) * (1.0 - a) + q(x + 1, y) * a) * (1.0 - b) + (q(x, y + 1) * (1.0 - a) + q(x + 1, y + 1) * a) * b;
                    Color32::from_gray(((20.0 * e.max(1e-6).log10() - DARK) / -DARK * 255.0).clamp(16.0, 255.0) as u8)
                })
                .collect();
            self.isar_pic.set(ui, "isar", n, n, px);
        }
        let side = n as f32 / ppp;
        let snap = |v: f32| (v * ppp).round() / ppp;
        let min = place.min + vec2(snap((place.width() - side) / 2.0), snap((place.height() - side) / 2.0));
        self.isar_pic.draw_as(p, Rect::from_min_size(pos2(snap(min.x), snap(min.y)), vec2(side, side)), self.tint());
        // The direction of the nose, at the edge of the image.
        let c = place.center();
        let u = vec2(m.nose.0 as f32, -m.nose.1 as f32);
        let tip = c + u * (side / 2.0 - 10.0);
        let across = vec2(-u.y, u.x) * 5.0;
        p.add(egui::Shape::convex_polygon(vec![tip, tip - u * 11.0 + across, tip - u * 11.0 - across], AMBER, Stroke::NONE));
        let old = self.view.as_ref().map_or(0.0, |v| v.time - id.image_time);
        let (a, b) = (place.min + vec2(6.0, 4.0), pos2(place.min.x + 6.0, place.max.y - 4.0));
        p.text(a, Align2::LEFT_TOP, "far", font(10.5), MUTED);
        p.text(b, Align2::LEFT_BOTTOM, "radar side", font(10.5), MUTED);
        p.text(pos2(place.max.x - 6.0, place.max.y - 4.0), Align2::RIGHT_BOTTOM, if old > 1.0 { format!("{old:.0} s old") } else { format!("{:.1}° of {:.1}°", id.turned, id.need) }, font(10.5), if old <= 1.0 && id.turned > 0.9 * id.need { OK } else { AMBER });
        // Scale.
        let long = 10.0 / (m.n as f64 * m.px) as f32 * side;
        let e = pos2(place.max.x - 8.0, place.min.y + 20.0);
        p.line_segment([e - vec2(long, 0.0), e], Stroke::new(2.0, Color32::WHITE));
        p.text(e - vec2(long / 2.0, 3.0), Align2::CENTER_BOTTOM, "10 m", font(10.5), TEXT);
    }
}

/// The type in large letters, with its probability.
fn name(p: &Painter, at: egui::Pos2, id: &Id, size: f32) {
    let c = sure(id);
    let Some(best) = id.guesses.first() else {
        p.text(at, Align2::LEFT_TOP, "ID ...", font(size), AMBER);
        return;
    };
    let r = p.text(at, Align2::LEFT_TOP, id.name().unwrap_or("UNKNOWN"), font(size), c);
    p.text(pos2(r.max.x + 12.0, r.max.y - 3.0), Align2::LEFT_BOTTOM, format!("{:.0} %", best.1 * 100.0), font(size * 0.6), c);
}

/// Bars for the best types.
fn bars(p: &Painter, r: Rect, id: &Id, n: usize) {
    for (i, (name, v)) in id.guesses.iter().take(n).enumerate() {
        let y = r.min.y + i as f32 * 18.0;
        let c = if i == 0 { sure(id) } else { MUTED };
        p.text(pos2(r.min.x, y), Align2::LEFT_TOP, name, font(12.0), c);
        let b = Rect::from_min_max(pos2(r.min.x + 56.0, y + 4.0), pos2(r.max.x - 46.0, y + 12.0));
        p.rect_filled(b, 1.0, Color32::from_gray(0x33));
        p.rect_filled(Rect::from_min_size(b.min, vec2(b.width() * v, b.height())), 1.0, if i == 0 { c } else { SELECT });
        p.text(pos2(r.max.x, y), Align2::RIGHT_TOP, format!("{:.0} %", v * 100.0), font(12.0), c);
    }
}

/// A line that shows the largest value for each pixel, so that no narrow line disappears.
fn trace(p: &Painter, r: Rect, v: &[f32], lo: f32, hi: f32, c: Color32) {
    if v.is_empty() || r.width() < 8.0 {
        return;
    }
    let w = r.width() as usize;
    let pts = (0..w)
        .map(|i| {
            let (a, b) = (i * v.len() / w, ((i + 1) * v.len() / w).max(i * v.len() / w + 1).min(v.len()));
            let top = v[a..b].iter().copied().fold(f32::MIN, f32::max);
            pos2(r.min.x + i as f32 + 0.5, r.max.y - 1.0 - ((top - lo) / (hi - lo)).clamp(0.0, 1.0) * (r.height() - 2.0))
        })
        .collect();
    p.add(egui::Shape::line(pts, Stroke::new(1.0, c)));
}

fn profile(p: &Painter, r: Rect, id: &Id) {
    trace(p, r, &id.library, -30.0, 2.0, AMBER.gamma_multiply(0.7));
    trace(p, r, &id.profile, -30.0, 2.0, TRACE);
}

fn lines(p: &Painter, r: Rect, id: &Id) {
    if id.lines.is_empty() {
        p.text(r.center(), Align2::CENTER_CENTER, "no engine lines in Pulse", font(11.0), MUTED);
        return;
    }
    // The groups of lines that the decision used, each in a box.
    let x = |f: f64| r.min.x + ((f / BURST_PRF + 0.5) as f32 * r.width()).round();
    for b in &id.bands {
        let c = if !b.found { MUTED.gamma_multiply(0.6) } else if b.folded { AMBER } else { OK };
        let (lo, hi) = (x(b.lo) - 2.0, x(b.hi) + 2.0);
        // The names of folded groups are one row lower, so that they do not touch the others.
        let row = if b.folded { 13.0 } else { 0.0 };
        let q = Rect::from_min_max(pos2(lo, r.min.y + 28.0), pos2(hi.max(lo + 6.0), r.max.y - 1.0));
        p.rect_filled(q, 0.0, c.gamma_multiply(0.10));
        p.rect_stroke(q, 0.0, Stroke::new(1.0, c), StrokeKind::Inside);
        let name = match (b.order, b.folded) {
            (0, _) => "blades".to_string(),
            (m, false) => format!("{m}x"),
            (m, true) => format!("{m}x fold"),
        };
        p.text(pos2(q.center().x.clamp(r.min.x + 20.0, r.max.x - 26.0), r.min.y + 2.0 + row), Align2::CENTER_TOP, name, font(10.5), c);
    }
    trace(p, r, &id.lines, -2.0, 40.0, TRACE);
    if !id.engine {
        p.text(pos2(r.max.x - 4.0, r.min.y + 2.0), Align2::RIGHT_TOP, "no engine lines", font(10.5), AMBER);
    }
}

/// One group of engine lines, cut out and made wide. Ticks: where the type must have lines.
fn sideband(p: &Painter, r: Rect, id: &Id, (lo, hi): (f64, f64)) {
    let n = id.lines.len() as f64;
    let at = |f: f64| ((f / BURST_PRF + 0.5) * n).round().clamp(0.0, n) as usize;
    let (a, b) = (at(lo), at(hi).max(at(lo) + 2).min(id.lines.len()));
    p.rect_filled(r, 0.0, OK.gamma_multiply(0.05));
    for m in &id.marks {
        let x = r.min.x + ((m - lo) / (hi - lo)) as f32 * r.width();
        p.vline(x.round(), r.min.y + 15.0..=r.max.y, Stroke::new(1.0, OK.gamma_multiply(0.35)));
    }
    trace(p, r, &id.lines[a..b], -2.0, 40.0, TRACE);
    p.rect_stroke(r, 0.0, Stroke::new(1.0, OK), StrokeKind::Inside);
    p.text(r.min + vec2(4.0, 2.0), Align2::LEFT_TOP, "sideband", font(10.5), OK);
}
