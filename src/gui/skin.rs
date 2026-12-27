//! Skins for the radar displays: the look of the display of each radar era. A skin changes the
//! colours of all shapes of the scopes after they are drawn, and can put a bezel with buttons
//! around each display.

use super::*;
use crate::sar::Type;
use eframe::egui::layers::ShapeIdx;
use eframe::epaint::shape_transform::adjust_colors;

/// The look of the four scopes.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[derive(serde::Serialize, serde::Deserialize)]
pub enum Skin {
    /// The DecSAT look.
    #[default]
    Plain,
    /// An analogue tube with amber phosphor: raw echoes and no track symbols.
    Amber,
    /// A green raster display with a bezel and buttons.
    Green,
    /// A colour display with a bezel and buttons. The colour of a track shows its class.
    Colour,
}

/// The tint of a picture that keeps its own colours in a skin with one colour.
pub(super) const KEEP: Color32 = Color32::from_rgb(255, 255, 254);

const BEZEL: Color32 = Color32::from_rgb(0x34, 0x37, 0x3a);
const BEZEL_EDGE: Color32 = Color32::from_rgb(0x1e, 0x20, 0x22);
const KEY: Color32 = Color32::from_rgb(0xb9, 0xbd, 0xc0);
/// The width of the bezel, and of the label strips inside the display (top or bottom, and sides).
const FRAME: f32 = 22.0;
const LABELS: (f32, f32) = (15.0, 36.0);

/// One colour: the brightness of the shape selects a level between the background and the tint.
fn mono(c: &mut Color32, back: [f32; 3], tint: [f32; 3]) {
    if *c == KEEP {
        *c = Color32::WHITE;
        return;
    }
    let [r, g, b, a] = c.to_array();
    if a == 0 {
        return;
    }
    // The colour has its alpha in it already.
    let k = f32::from(a) / 255.0;
    let l = (0.299 * f32::from(r) + 0.587 * f32::from(g) + 0.114 * f32::from(b)) / (255.0 * k);
    let l = ((l - 0.11) / 0.89).clamp(0.0, 1.0).powf(0.8);
    let v = |i: usize| ((back[i] + (tint[i] - back[i]) * l) * k * 255.0).round() as u8;
    *c = Color32::from_rgba_premultiplied(v(0), v(1), v(2), a);
}

fn amber(c: &mut Color32) {
    mono(c, [0.045, 0.026, 0.0], [1.0, 0.63, 0.12]);
}

fn green(c: &mut Color32) {
    mono(c, [0.008, 0.04, 0.016], [0.10, 0.96, 0.30]);
}

/// A black display with a blue-green grid. The other colours stay.
fn colour(c: &mut Color32) {
    *c = match *c {
        x if x == SCOPE => Color32::BLACK,
        x if x == BG => Color32::from_rgb(0x04, 0x06, 0x08),
        x if x == GRID => Color32::from_rgb(0x1d, 0x4f, 0x63),
        x if x == TRACE => Color32::from_rgb(0x35, 0xd6, 0xff),
        x if x == AMBER => Color32::WHITE,
        x => x,
    };
}

impl Skin {
    pub const ALL: [(Skin, &'static str); 4] = [(Skin::Plain, "DecSAT"), (Skin::Amber, "Amber"), (Skin::Green, "Green"), (Skin::Colour, "Colour")];

    /// The skin from its name on the command line.
    pub fn named(s: &str) -> Option<Skin> {
        Self::ALL.iter().find(|x| x.1.eq_ignore_ascii_case(s) || s.eq_ignore_ascii_case("plain") && x.0 == Skin::Plain).map(|x| x.0)
    }

    /// The display of the time of a real radar. The times are estimates.
    pub fn of_radar(id: &str) -> Skin {
        match id {
            "f4" => Skin::Amber,
            "f14" | "f14d" | "f15" | "f16" => Skin::Green,
            _ => Skin::Colour,
        }
    }

    /// One colour only.
    pub fn mono(self) -> bool {
        matches!(self, Skin::Amber | Skin::Green)
    }

    pub fn bezel(self) -> bool {
        matches!(self, Skin::Green | Skin::Colour)
    }

    fn change(self) -> Option<fn(&mut Color32)> {
        match self {
            Skin::Plain => None,
            Skin::Amber => Some(amber),
            Skin::Green => Some(green),
            Skin::Colour => Some(colour),
        }
    }

    /// The colours of the signal levels. A skin with one colour gets grey levels, and the skin
    /// then gives them its colour.
    pub fn palette(self) -> Vec<Color32> {
        if self.mono() { (0..=255u8).map(|i| Color32::from_gray((255.0 * (f32::from(i) / 255.0).powf(0.85)) as u8)).collect() } else { palette() }
    }

    /// The colour of text and lines on the display, for the labels of the bezel buttons.
    fn ink(self) -> Color32 {
        match self {
            Skin::Green => Color32::from_rgb(26, 245, 77),
            Skin::Amber => Color32::from_rgb(255, 161, 31),
            _ => Color32::WHITE,
        }
    }
}

/// What a bezel button does.
#[derive(Clone, Copy, PartialEq)]
enum Act {
    Mode(Mode),
    Sar,
    Auto,
    Lock,
    Unlock,
    Id,
    Manual,
    Hint,
    Freeze,
    Scale(i32),
    Scan,
    Bars,
    Tilt(f64),
    Gain(f32),
    /// Ground map: the type, the detail, the look side, the movers, the next place and the range.
    Map(Type),
    Detail,
    Look,
    Movers,
    Next,
    Far(f64),
    /// Make a spotlight image at the cursor of a sector map.
    Mark,
}

impl App {
    pub(super) fn set_skin(&mut self, s: Skin) {
        self.skin = s;
        self.pal = s.palette();
        // All pictures get the new colours.
        self.rd_seen = None;
    }

    /// The tint of a ground map or an ISAR image: its own grey levels, or the colour of the skin.
    pub(super) fn tint(&self) -> Color32 {
        if self.skin.mono() && self.grey_maps { KEEP } else { Color32::WHITE }
    }

    /// The four scopes, in the skin.
    pub(super) fn skinned(&mut self, ui: &mut Ui, r: Rect, dt: f32) {
        let first = ui.painter().add(Shape::Noop);
        let frames = self.scopes(ui, r, dt);
        let last = ui.painter().add(Shape::Noop);
        if let Some(f) = self.skin.change() {
            let layer = ui.layer_id();
            ui.ctx().graphics_mut(|g| {
                let list = g.entry(layer);
                for i in first.0..last.0 {
                    list.mutate_shape(ShapeIdx(i), |s| adjust_colors(&mut s.shape, f));
                }
            });
        }
        for (i, (outer, keys)) in frames.into_iter().enumerate() {
            self.bezel(ui, outer, keys, i);
        }
    }

    /// The space for a display in `outer`: all of it, or the part inside the bezel and the labels.
    pub(super) fn inside(&self, outer: Rect, keys: bool) -> Rect {
        if !self.skin.bezel() {
            return outer;
        }
        let r = outer.shrink(FRAME);
        if keys { Rect::from_min_max(r.min + vec2(LABELS.1, LABELS.0), r.max - vec2(LABELS.1, LABELS.0)) } else { r }
    }

    fn label(&self, a: Act) -> (String, bool) {
        let c = &self.c;
        let sar = c.mapping();
        let stt = self.view.as_ref().is_some_and(|v| v.stt.is_some());
        match a {
            Act::Mode(m) => (match m { Mode::Pulse => "PUL", Mode::Hprf => "HPRF", Mode::Mprf => "MPRF", Mode::Lprf => "LPRF" }.into(), !sar && self.shown() == m),
            Act::Sar => ("SAR".into(), sar),
            Act::Auto if c.mode == Mode::Pulse => ("MTI".into(), c.mti),
            Act::Auto => ("AUTO".into(), c.auto_prf),
            Act::Lock => ("STT".into(), stt),
            Act::Unlock => ("UNLK".into(), false),
            Act::Id => ("ID".into(), self.shows_id()),
            Act::Manual => ("MAN".into(), c.steer.is_some()),
            Act::Hint => ("HINT".into(), self.hint),
            Act::Freeze => ("FRZ".into(), c.paused),
            Act::Scale(d) => (if d > 0 { "RNG+" } else { "RNG-" }.into(), false),
            Act::Scan => (format!("A{:.0}", c.scan.min(999.0)), false),
            Act::Bars => (format!("{}BAR", c.bars), false),
            Act::Tilt(d) => (if d > 0.0 { "TLT+" } else { "TLT-" }.into(), false),
            Act::Gain(d) => (if d > 0.0 { "GN+" } else { "GN-" }.into(), false),
            // The button for DBS shows which of the three types is on.
            Act::Map(Type::Dbs) => (if c.sar.kind.dbs() { format!("{:?}", c.sar.kind).to_uppercase() } else { "DBS".into() }, c.sar.kind.dbs()),
            Act::Map(t) => (match t { Type::Strip => "STRP", Type::Spot => "SPOT", _ => "GMTI" }.into(), c.sar.kind == t),
            Act::Detail => (if c.sar.res < 1.0 { format!("{:.1}M", c.sar.res) } else { format!("{:.0}M", c.sar.res) }, false),
            Act::Look => (if c.sar.right { "RGHT" } else { "LEFT" }.into(), false),
            Act::Movers => ("MOV".into(), c.sar.gmti),
            Act::Next => ("NEXT".into(), false),
            Act::Mark => ("DESG".into(), false),
            Act::Far(d) => (if d > 0.0 { "RNG+" } else { "RNG-" }.into(), false),
        }
    }

    /// A button that the radar does not have now.
    fn dead(&self, a: Act) -> bool {
        let c = &self.c;
        match a {
            Act::Mode(m) => !c.allows(m),
            Act::Sar => !c.maps(),
            Act::Auto if c.mode == Mode::Pulse => !c.digital(),
            Act::Auto => !c.can_change_prf(),
            Act::Manual => c.mapping(),
            Act::Map(Type::Strip) => c.sar.gimbal < 90.0,
            Act::Detail => !matches!(c.sar.kind, Type::Strip | Type::Spot),
            Act::Look | Act::Movers => c.sar.kind.sector(),
            Act::Next => c.sar.kind != Type::Spot,
            Act::Mark => self.ground.slew.is_none(),
            _ => false,
        }
    }

    fn press(&mut self, a: Act) {
        match a {
            Act::Mode(m) => self.set_mode(m),
            Act::Sar => self.set_sar(),
            Act::Auto if self.c.mode == Mode::Pulse => self.c.mti = !self.c.mti,
            Act::Auto => self.c.auto_prf = !self.c.auto_prf,
            Act::Lock => self.send(Cmd::LockBest),
            Act::Unlock => self.release(),
            Act::Id => {
                if self.shows_id() {
                    (self.id_side, self.map_side) = (false, true);
                } else {
                    (self.id_side, self.map_side) = (true, true);
                }
            }
            Act::Manual => self.set_steer(self.c.steer.is_none()),
            Act::Hint => self.hint = !self.hint,
            Act::Freeze => self.c.paused = !self.c.paused,
            Act::Scale(d) => {
                let list = self.u.scales();
                let i = list.iter().position(|s| (s.0 - self.c.scale).abs() < 1e-6).unwrap_or(1) as i32;
                self.c.scale = list[(i + d).clamp(0, list.len() as i32 - 1) as usize].0;
            }
            Act::Scan => {
                let wide = if self.c.platform == Platform::Airborne { self.c.gimbal() } else { 180.0 };
                let list = [20.0, if wide > 60.0 { 60.0 } else { 40.0 }, wide];
                let i = list.iter().position(|s| (s - self.c.scan).abs() < 1e-6).unwrap_or(0);
                self.c.scan = list[(i + 1) % 3];
            }
            Act::Bars => self.c.bars = if self.c.bars == 1 { 2 } else if self.c.bars == 2 { 4 } else { 1 },
            Act::Tilt(d) => {
                let (lo, hi) = if self.c.platform == Platform::Ground { (-2.0, 85.0) } else { (-15.0, 20.0) };
                self.c.tilt = (self.c.tilt + d).clamp(lo, hi);
            }
            Act::Gain(d) => self.gain = (self.gain + d).clamp(-20.0, 20.0),
            Act::Map(t) => {
                let s = &mut self.c.sar;
                let old = s.kind;
                // A second push of DBS goes to the next sharpness.
                s.kind = match (t, old) {
                    (Type::Dbs, Type::Dbs) => Type::Dbs1,
                    (Type::Dbs, Type::Dbs1) => Type::Dbs2,
                    _ => t,
                };
                if s.kind != old {
                    s.spot = None;
                    s.res = if s.kind == Type::Spot { 1.0 } else { s.res.max(3.0) };
                }
            }
            Act::Detail => {
                let s = &mut self.c.sar;
                let list: &[f64] = if s.kind == Type::Spot { &[3.0, 1.0, 0.3] } else { &[10.0, 3.0, 1.0] };
                let i = list.iter().position(|r| (r - s.res).abs() < 1e-6).unwrap_or(0);
                s.res = list[(i + 1) % list.len()];
            }
            Act::Look => {
                self.c.sar.right = !self.c.sar.right;
                self.c.sar.spot = None;
            }
            Act::Movers => self.c.sar.gmti = !self.c.sar.gmti,
            Act::Next => {
                let own = self.view.as_ref().map(|v| v.own);
                let s = &mut self.c.sar;
                s.spot = None;
                if let Some(own) = own {
                    s.spot = Some(s.landmark(own, 20.0));
                    s.detail = None;
                }
            }
            Act::Mark => {
                if let Some((x, y)) = self.ground.slew.take() {
                    self.spotlight(x, y);
                }
            }
            Act::Far(d) => self.c.sar.range = (self.c.sar.range + d).clamp(5.0, 40.0),
        }
    }

    /// The bezel of one display. `keys`: with buttons that work, and their labels on the display.
    fn bezel(&mut self, ui: &mut Ui, outer: Rect, keys: bool, n: usize) {
        let p = ui.painter().clone();
        let glass = outer.shrink(FRAME);
        for part in [
            Rect::from_min_max(outer.min, pos2(outer.max.x, glass.min.y)),
            Rect::from_min_max(pos2(outer.min.x, glass.max.y), outer.max),
            Rect::from_min_max(pos2(outer.min.x, glass.min.y), pos2(glass.min.x, glass.max.y)),
            Rect::from_min_max(pos2(glass.max.x, glass.min.y), pos2(outer.max.x, glass.max.y)),
        ] {
            p.rect_filled(part, 0.0, BEZEL);
        }
        p.rect_stroke(outer, 2.0, Stroke::new(1.0, BEZEL_EDGE), StrokeKind::Inside);
        p.rect_stroke(glass, 0.0, Stroke::new(1.0, BEZEL_EDGE), StrokeKind::Outside);
        if !keys {
            return;
        }
        let top = [Act::Mode(Mode::Pulse), Act::Mode(Mode::Hprf), Act::Mode(Mode::Mprf), Act::Mode(Mode::Lprf), Act::Sar, Act::Auto];
        let bottom = [Act::Lock, Act::Unlock, Act::Id, Act::Manual, Act::Hint, Act::Freeze];
        // The buttons at the sides are for the scan, or for the ground map.
        let (left, right): (Vec<Act>, Vec<Act>) = if self.c.mapping() {
            (vec![Act::Map(Type::Strip), Act::Map(Type::Spot), Act::Map(Type::Dbs), Act::Map(Type::Gmti), Act::Movers], vec![Act::Detail, Act::Look, Act::Next, Act::Mark, Act::Far(2.5), Act::Far(-2.5)])
        } else {
            (vec![Act::Scale(1), Act::Scale(-1), Act::Scan, Act::Bars], vec![Act::Tilt(0.5), Act::Tilt(-0.5), Act::Gain(1.0), Act::Gain(-1.0)])
        };
        let ink = self.skin.ink();
        let mut hit = None;
        // Place of each button, and of the middle of its label on the display.
        let mut all = vec![];
        for (row, y, ly) in [(top, outer.min.y + FRAME / 2.0, glass.min.y + LABELS.0 / 2.0 + 1.0), (bottom, outer.max.y - FRAME / 2.0, glass.max.y - LABELS.0 / 2.0 - 1.0)] {
            for (i, a) in row.into_iter().enumerate() {
                let x = glass.min.x + glass.width() * (i as f32 + 0.5) / row.len() as f32;
                all.push((a, Rect::from_center_size(pos2(x, y), vec2(34.0, 13.0)), pos2(x, ly)));
            }
        }
        for (col, x, lx) in [(left, outer.min.x + FRAME / 2.0, glass.min.x + LABELS.1 / 2.0 + 1.0), (right, outer.max.x - FRAME / 2.0, glass.max.x - LABELS.1 / 2.0 - 1.0)] {
            for (i, &a) in col.iter().enumerate() {
                let y = glass.min.y + glass.height() * (i as f32 + 1.0) / (col.len() as f32 + 1.0);
                all.push((a, Rect::from_center_size(pos2(x, y), vec2(13.0, 34.0)), pos2(lx, y)));
            }
        }
        for (k, (a, key, at)) in all.into_iter().enumerate() {
            let dead = self.dead(a);
            let (text, on) = self.label(a);
            let resp = ui.interact(key.expand(3.0), ui.id().with(("bezel", n, k)), if dead { Sense::hover() } else { Sense::click() });
            let face = if dead { Color32::from_gray(0x5a) } else if resp.is_pointer_button_down_on() { Color32::from_gray(0x80) } else if resp.hovered() { Color32::WHITE } else { KEY };
            p.rect_filled(key, 2.0, face);
            p.rect_stroke(key, 2.0, Stroke::new(1.0, BEZEL_EDGE), StrokeKind::Inside);
            let size = vec2(text.len() as f32 * 6.4 + 6.0, 13.0);
            if on {
                // Reverse video: the function is on.
                p.rect_filled(Rect::from_center_size(at, size), 0.0, ink);
            }
            p.text(at, Align2::CENTER_CENTER, &text, font(10.5), if on { Color32::BLACK } else if dead { ink.gamma_multiply(0.3) } else { ink });
            if resp.clicked() {
                hit = Some(a);
            }
        }
        if let Some(a) = hit {
            self.press(a);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn skins() {
        // Each real radar has a skin, and each name gives its skin.
        assert_eq!(Skin::of_radar("f4"), Skin::Amber);
        assert_eq!(Skin::of_radar("f14d"), Skin::Green);
        assert_eq!(Skin::of_radar("f15ex"), Skin::Colour);
        for (s, name) in Skin::ALL {
            assert_eq!(Skin::named(&name.to_lowercase()), Some(s));
        }
        // One colour: white becomes the tint, the background stays dark, and a kept picture stays white.
        let mut c = [Color32::WHITE, SCOPE, KEEP];
        c.iter_mut().for_each(green);
        assert!(c[0].g() > 230 && c[0].r() < 40);
        assert!(c[1].g() < 16);
        assert_eq!(c[2], Color32::WHITE);
        assert_eq!(Skin::Green.palette().len(), 256);
    }
}
