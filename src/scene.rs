//! The ground that the SAR modes map: coast, hills, fields, woods, a river, roads, airfields,
//! towns, tank farms and lakes, and the vehicles, trains and ships on it. Each place comes
//! from a hash of its coordinates, so the ground has no end and it is always the same.
//! x is east and y is north, metres.

use crate::clutter::{hash, noise};

/// The ground at one place.
#[derive(Clone, Copy, Debug)]
pub struct Ground {
    /// Reflectivity (constant-gamma model).
    pub gamma: f32,
    /// Height, metres.
    pub h: f32,
    /// How well a wall at this place reflects: 0 for ground that has no walls.
    pub shine: f32,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Kind {
    Fixed,
    Vehicle,
    Train,
    Ship,
}

impl Kind {
    pub fn name(self) -> &'static str {
        match self {
            Kind::Fixed => "fixed",
            Kind::Vehicle => "vehicle",
            Kind::Train => "train",
            Kind::Ship => "ship",
        }
    }
}

/// One strong echo: a vehicle, a part of a train or a ship, a pylon or a corner reflector.
#[derive(Clone, Copy, Debug)]
pub struct Point {
    pub pos: [f64; 3],
    pub vel: [f64; 2],
    /// Radar cross section, square metres.
    pub rcs: f64,
    pub kind: Kind,
    /// The first point of its object.
    pub lead: bool,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Site {
    Farm,
    Airfield,
    Town,
    Depot,
    Lake,
}

const CX: f64 = 9000.0;
const CY: f64 = 8000.0;
const OX: f64 = 18_500.0;
const OY: f64 = -1000.0;

fn cell(x: f64, y: f64) -> (i64, i64) {
    (((x - OX) / CX).floor() as i64, ((y - OY) / CY).floor() as i64)
}

/// Middle of the site in a cell. The first airfield is exactly in the middle of its cell.
pub fn centre(i: i64, j: i64) -> (f64, f64) {
    let k = if (i, j) == (0, 0) { 0.0 } else { 1.0 };
    let (a, b) = (hash(i * 13 + 71, j - 5) - 0.5, hash(i - 23, j * 19 + 2) - 0.5);
    (OX + (i as f64 + 0.5) * CX + 3400.0 * k * a, OY + (j as f64 + 0.5) * CY + 2600.0 * k * b)
}

/// East side of the sea.
pub fn coast(y: f64) -> f64 {
    -14_500.0 - 3500.0 * noise(y / 7000.0, 3.5) - 350.0 * noise(y / 800.0, 9.5)
}

pub fn site(i: i64, j: i64) -> Site {
    let (x, y) = centre(i, j);
    if x - 3000.0 < coast(y) {
        return Site::Farm;
    }
    match (i, j) {
        (0, 0) => Site::Airfield,
        (0, 1 | -1) => Site::Town,
        (0, 2) => Site::Depot,
        _ => match hash(i * 31 + 5, j * 17 + 3) {
            h if h < 0.22 => Site::Airfield,
            h if h < 0.52 => Site::Town,
            h if h < 0.68 => Site::Depot,
            h if h < 0.82 => Site::Lake,
            _ => Site::Farm,
        },
    }
}

/// The nearest place of interest: the middle of an airfield, a town, a depot or a lake.
pub fn landmark(x: f64, y: f64) -> (f64, f64) {
    let (i, j) = cell(x, y);
    let mut best = ((x, y), 9000.0);
    for a in i - 1..=i + 1 {
        for b in j - 1..=j + 1 {
            let c = centre(a, b);
            let d = (c.0 - x).hypot(c.1 - y);
            if site(a, b) != Site::Farm && d < best.1 {
                best = (c, d);
            }
        }
    }
    best.0
}

fn relief(x: f64, y: f64) -> f64 {
    50.0 * noise(x / 3800.0, y / 3800.0) + 7.0 * noise(x / 620.0, y / 620.0 + 5.0)
}

fn river(x: f64, y: f64) -> f64 {
    let k = ((x - 20_200.0) / 27_000.0).round();
    x - (20_200.0 + 27_000.0 * k + 800.0 * (y / 1900.0 + k).sin() + 330.0 * (y / 640.0 + 2.0 * k).sin())
}

/// Middle line of the road that goes east (north of cell row `j`), and its slope.
fn road_east(j: i64, x: f64) -> (f64, f64) {
    (OY + j as f64 * CY + 90.0 * (x / 1500.0).sin(), 0.06 * (x / 1500.0).cos())
}

fn road_north(i: i64, y: f64) -> (f64, f64) {
    (OX + i as f64 * CX + 110.0 * (y / 1700.0).sin(), 0.0647 * (y / 1700.0).cos())
}

/// Angle of the buildings and fields of a cell.
fn tilt(i: i64, j: i64) -> f64 {
    (hash(i + 900, j - 77) - 0.5) * 0.7
}

const RAIL: f64 = 75.0;

/// A box with the middle at the origin.
fn inside(p: f64, q: f64, a: f64, b: f64) -> bool {
    p.abs() < a && q.abs() < b
}

fn g(gamma: f64, h: f64) -> Ground {
    Ground { gamma: gamma as f32, h: h as f32, shine: 0.0 }
}

fn house(h: f64, id: f64) -> Ground {
    Ground { gamma: 0.14, h: h as f32, shine: (0.4 + 14.0 * id.powi(4)) as f32 }
}

/// Land use only, for the map: gamma without small objects.
pub fn coarse(x: f64, y: f64) -> f64 {
    if x < coast(y) {
        return 0.004;
    }
    let (i, j) = cell(x, y);
    let c = centre(i, j);
    let d = (x - c.0).hypot(y - c.1);
    match site(i, j) {
        Site::Town if d < 1500.0 => 0.7,
        Site::Airfield if d < 1200.0 => 0.012,
        Site::Depot if d < 600.0 => 0.5,
        Site::Lake if d < 900.0 => 0.003,
        _ if woods(x, y) => 0.16,
        _ => 0.035 + 0.05 * noise(x / 900.0, y / 900.0 + 60.0),
    }
}

pub fn at(x: f64, y: f64) -> Ground {
    let shore = x - coast(y);
    if shore < 0.0 {
        return g(0.0035 * (0.4 + 1.2 * noise(x / 70.0, y / 160.0)), 0.0);
    }
    let base = relief(x, y) * (shore / 1500.0).min(1.0);
    if shore < 60.0 {
        return g(0.02, base);
    }
    let (i, j) = cell(x, y);
    let water = river(x, y);
    // The roads and the railways are on the borders of the cells.
    let near = |v: f64, o: f64, c: f64| ((v - o) / c).round() as i64;
    let dy = y - road_east(near(y, OY, CY), x).0;
    let dx = x - road_north(near(x, OX, CX), y).0;
    for d in [dx, dy] {
        if d.abs() < 6.0 {
            let bridge = water.abs() < 60.0;
            return if bridge { Ground { gamma: if d.abs() > 4.5 { 1.0 } else { 0.01 }, h: (base + 7.0) as f32, shine: 3.0 } } else { g(0.006, base) };
        }
        if (d - RAIL).abs() < 2.2 {
            return g(1.2, base + 1.0);
        }
    }
    if water.abs() < 45.0 {
        return g(0.0015, base - 2.0);
    }
    if water.abs() < 62.0 && noise(x / 12.0, y / 12.0) > 0.55 {
        return g(0.2, base + 7.0);
    }
    let c = centre(i, j);
    let (s, k) = tilt(i, j).sin_cos();
    let (ex, ey) = (x - c.0, y - c.1);
    // q goes east and p goes north, turned by the angle of the cell.
    let (q, p) = (ex * k - ey * s, ex * s + ey * k);
    let r2 = p * p + q * q;
    let flat = || relief(c.0, c.1);
    match site(i, j) {
        Site::Airfield if p.abs() < 1600.0 && (-260.0..560.0).contains(&q) => return airfield(p, q, flat(), (i, j)),
        Site::Town if r2 < 1700.0 * 1700.0 => {
            let edge = 900.0 + 800.0 * noise(x / 500.0 + 11.0, y / 500.0);
            if r2 < edge * edge {
                return town(p, q, r2.sqrt(), base);
            }
        }
        Site::Depot if inside(p, q, 420.0, 330.0) => return depot(p, q, flat()),
        Site::Lake if r2 < 1500.0 * 1500.0 => {
            let edge = 600.0 + 700.0 * noise(x / 600.0 + 21.0, y / 600.0);
            if r2 < edge * edge {
                return g(0.0015, flat() - 2.0);
            }
            if r2 < (edge + 260.0) * (edge + 260.0) {
                return wood(x, y, base);
            }
        }
        _ => {}
    }
    if woods(x, y) {
        return wood(x, y, base);
    }
    field(p, q, base, (i, j))
}

/// True where trees grow: large areas with an uneven edge.
fn woods(x: f64, y: f64) -> bool {
    let n = noise(x / 1100.0 + 40.0, y / 1100.0);
    n > 0.55 && n + 0.3 * (noise(x / 210.0, y / 210.0 + 8.0) - 0.5) + 0.12 * (noise(x / 47.0 + 3.0, y / 47.0) - 0.5) > 0.68
}

fn wood(x: f64, y: f64, base: f64) -> Ground {
    // Turned coordinates, so that the crowns do not follow the flight path.
    let (a, b) = (0.8 * x - 0.6 * y, 0.6 * x + 0.8 * y);
    let crowns = 0.5 * noise(a / 11.0, b / 11.0) + 0.3 * noise(b / 27.0 + 7.0, a / 27.0) + 0.2 * noise((a + b) / 6.0, (a - b) / 6.0);
    g(0.05 + 0.18 * crowns, base + 10.0 + 9.0 * crowns)
}

fn field(p: f64, q: f64, base: f64, c: (i64, i64)) -> Ground {
    let band = (q / 230.0).floor();
    let b = band as i64;
    let v = q - band * 230.0;
    let w = 200.0 + 280.0 * hash(b + c.0 * 977, c.1 + 41);
    let u = p / w + hash(b + 13, c.1 * 7 + c.0);
    let n = u.floor() as i64;
    let along = (u - u.floor()) * w;
    let id = hash(n * 3 + c.0 * 101, b * 5 + c.1 * 211);
    let edge = along.min(w - along).min(v).min(230.0 - v);
    if edge < 2.2 && hash(n + 7, b - 19) > 0.3 {
        return g(0.18, base + 3.0);
    }
    if id > 0.93 && inside(along - w / 2.0, v - 60.0, 11.0, 7.0) {
        return house(6.5, id * 7.0 % 1.0).on(base);
    }
    g(0.012 * (2.7 * id).exp(), base)
}

impl Ground {
    fn on(mut self, base: f64) -> Self {
        self.h += base as f32;
        self
    }
}

fn airfield(p: f64, q: f64, base: f64, c: (i64, i64)) -> Ground {
    let paved = g(0.0035, base);
    if inside(p, q, 1300.0, 23.0) {
        return paved;
    }
    if inside(p, q - 200.0, 1250.0, 10.0) || q > 0.0 && q < 200.0 && [-1240.0, -420.0, 420.0, 1240.0].iter().any(|a: &f64| (p - a).abs() < 10.0) {
        return paved;
    }
    if (-300.0..500.0).contains(&p) && (208.0..400.0).contains(&q) {
        // Aircraft stand on the apron in two rows.
        let (n, row) = ((p / 62.0).floor(), if q < 300.0 { 0.0 } else { 1.0 });
        let (a, b) = (p - (n + 0.5) * 62.0, q - 256.0 - row * 88.0);
        if hash(n as i64 + c.0 * 50, row as i64 + c.1 * 9) > 0.3 {
            let fuselage = inside(a, b, 2.2, 18.0);
            let wing = (b - 1.0 - 0.35 * a.abs()).abs() < 2.8 && a.abs() < 17.0;
            let tail = (b - 15.0).abs() < 1.6 && a.abs() < 6.5;
            if fuselage || wing || tail {
                return Ground { gamma: 2.5, h: (base + if fuselage { 5.0 } else { 3.2 }) as f32, shine: 3.0 };
            }
        }
        return paved;
    }
    if (425.0..485.0).contains(&q) && (-300.0..500.0).contains(&p) {
        let n = (p / 100.0).floor();
        if (p - (n + 0.5) * 100.0).abs() < 37.0 {
            return house(16.0, 0.75 + 0.2 * hash(n as i64, 5)).on(base);
        }
        return paved;
    }
    if inside(p - 620.0, q - 300.0, 6.0, 6.0) {
        return house(32.0, 0.9).on(base);
    }
    if p.abs() > 1597.5 || q < -257.5 || q > 557.5 {
        return g(0.8, base + 2.0);
    }
    g(0.028 + 0.012 * noise(p / 60.0, q / 60.0), base)
}

fn town(p: f64, q: f64, r: f64, base: f64) -> Ground {
    let (bp, bq) = ((p / 100.0).floor(), (q / 68.0).floor());
    let (a, b) = (p - bp * 100.0, q - bq * 68.0);
    if a < 9.0 || b < 9.0 {
        return g(0.008, base);
    }
    let (ip, iq) = (bp as i64, bq as i64);
    let id = hash(ip * 3 + 1, iq * 5 - 2);
    if r < 380.0 && id > 0.25 {
        // Large buildings in the middle of the town.
        let h = 14.0 + 40.0 * (id - 0.25);
        return if inside(a - 54.5, b - 38.5, 36.0, 21.0) { house(h, hash(ip, iq + 70)).on(base) } else { g(0.02, base) };
    }
    if id < 0.07 {
        // A park.
        return if noise(p / 14.0, q / 14.0) > 0.6 { g(0.18, base + 9.0) } else { g(0.05, base) };
    }
    let (n, m) = (((a - 9.0) / 30.34).floor(), ((b - 9.0) / 29.5).floor());
    let l = hash(ip * 40 + n as i64, iq * 40 + m as i64);
    let (u, v) = (a - 9.0 - (n + 0.5) * 30.34, b - 9.0 - (m + 0.5) * 29.5);
    if l > 0.12 && inside(u, v, 7.0 + 5.0 * l, 6.0 + 3.0 * hash(iq * 40 + n as i64, ip * 40 - m as i64)) {
        return house(5.0 + 5.0 * l, (l * 13.0) % 1.0).on(base);
    }
    if noise(p / 6.0 + 300.0, q / 6.0) > 0.78 { g(0.17, base + 6.0) } else { g(0.045, base) }
}

fn depot(p: f64, q: f64, base: f64) -> Ground {
    if p.abs() > 417.5 || q.abs() > 327.5 {
        return g(0.8, base + 2.0);
    }
    if q > 130.0 {
        // Three halls.
        let n = (p / 200.0).round();
        return if n.abs() < 1.5 && inside(p - n * 200.0, q - 220.0, 80.0, 32.0) { house(13.0, 0.85).on(base) } else { g(0.01, base) };
    }
    let (n, m) = ((p / 95.0).round(), ((q + 90.0) / 95.0).round());
    if n.abs() < 3.5 && m.abs() < 1.5 {
        let d = (p - n * 95.0).hypot(q + 90.0 - m * 95.0);
        if d < 27.0 {
            return Ground { gamma: if d > 25.0 { 1.0 } else { 0.03 }, h: (base + 14.0) as f32, shine: 4.0 };
        }
        // The wall around each tank.
        if (d - 40.0).abs() < 1.5 {
            return g(0.3, base + 2.0);
        }
    }
    g(0.012, base)
}

/// Turn the coordinates of a cell back to the world.
fn world(i: i64, j: i64, p: f64, q: f64) -> (f64, f64) {
    let (s, k) = tilt(i, j).sin_cos();
    let c = centre(i, j);
    (c.0 + q * k + p * s, c.1 - q * s + p * k)
}

/// The corner reflectors at an airfield, in a row beside the runway.
pub fn reflectors(i: i64, j: i64) -> impl Iterator<Item = (f64, f64)> {
    (0..5).map(move |n| world(i, j, -500.0 + 120.0 * f64::from(n), -120.0))
}

/// Strong echoes in a rectangle at time `t`.
pub fn points(t: f64, x: (f64, f64), y: (f64, f64)) -> Vec<Point> {
    let mut out = vec![];
    let has = |a: f64, b: f64| a >= x.0 && a <= x.1 && b >= y.0 && b <= y.1;
    let height = |x: f64, y: f64| f64::from(at(x, y).h);
    let (lo, hi) = (cell(x.0, y.0), cell(x.1, y.1));
    for i in lo.0..=hi.0 + 1 {
        for j in lo.1..=hi.1 + 1 {
            if site(i, j) == Site::Airfield {
                for (a, b) in reflectors(i, j).filter(|v| has(v.0, v.1)) {
                    out.push(Point { pos: [a, b, height(a, b) + 1.0], vel: [0.0; 2], rcs: 1500.0, kind: Kind::Fixed, lead: false });
                }
            }
        }
        // Pylons west of the road that goes north.
        for n in (y.0 / 330.0).ceil() as i64..=(y.1 / 330.0) as i64 {
            let b = n as f64 * 330.0;
            let a = road_north(i, b).0 - 150.0;
            if has(a, b) && a > coast(b) + 200.0 {
                let h = height(a, b);
                for (z, rcs) in [(1.0, 300.0), (14.0, 60.0), (27.0, 120.0)] {
                    out.push(Point { pos: [a, b, h + z], vel: [0.0; 2], rcs, kind: Kind::Fixed, lead: false });
                }
            }
        }
    }
    // Traffic. Each lane has one speed, so no vehicle goes through another one.
    // `east`: the road goes east. `offset`: distance from its middle.
    let mut lane = |east: bool, n: i64, way: f64, offset: f64, gap: f64, speed: f64, train: bool| {
        let (a, b) = if east { x } else { y };
        let shift = way * speed * t;
        for k in ((a - shift) / gap).floor() as i64 - 1..=((b - shift) / gap).ceil() as i64 {
            let id = hash(k * 7 + i64::from(east), n * 11 + way as i64);
            if !train && id < 0.35 {
                continue;
            }
            let first = (k as f64 + 0.5 * id) * gap + shift;
            for w in 0..if train { 24 } else { 1 } {
                let s = first - way * f64::from(w) * 7.0;
                let (mid, slope) = if east { road_east(n, s) } else { road_north(n, s) };
                let (px, py) = if east { (s, mid + offset) } else { (mid + offset, s) };
                if !has(px, py) || px < coast(py) + 100.0 {
                    continue;
                }
                let v = way * speed;
                let vel = if east { [v, v * slope] } else { [v * slope, v] };
                let kind = if train { Kind::Train } else { Kind::Vehicle };
                let rcs = if train { 120.0 } else { 15.0 + 60.0 * id };
                out.push(Point { pos: [px, py, height(px, py) + 1.5], vel, rcs, kind, lead: w == 0 });
            }
        }
    };
    for (east, a, b) in [(true, lo.1, hi.1 + 1), (false, lo.0, hi.0 + 1)] {
        for n in a..=b {
            for way in [-1.0, 1.0] {
                let speed = 3.0 + 6.0 * hash(n + 3, way as i64 + i64::from(east) * 5);
                lane(east, n, way, way * 3.0, 260.0, speed, false);
            }
            lane(east, n, if n % 2 == 0 { 1.0 } else { -1.0 }, RAIL, 7000.0, 8.0, true);
        }
    }
    // Ships, one in each square of the sea at most.
    const S: f64 = 2600.0;
    for i in (x.0 / S).floor() as i64..=(x.1 / S).floor() as i64 {
        for j in (y.0 / S).floor() as i64..=(y.1 / S).floor() as i64 {
            let id = hash(i + 4000, j + 87);
            let (cx, cy) = ((i as f64 + 0.5) * S, (j as f64 + 0.5) * S);
            if id < 0.45 || cx > coast(cy) - 1800.0 {
                continue;
            }
            let head = hash(i, j + 9000) * std::f64::consts::TAU;
            let speed = (12.0 * (id - 0.6)).max(0.0);
            let v = [speed * head.sin(), speed * head.cos()];
            let s = t.rem_euclid(300.0) - 150.0;
            let half = 30.0 + 90.0 * hash(i + 60, j);
            for n in 0..15i64 {
                let f = n as f64 / 7.0 - 1.0;
                let (a, b) = (cx + v[0] * s + f * half * head.sin(), cy + v[1] * s + f * half * head.cos());
                if has(a, b) {
                    let bridge = n == 2 || n == 3;
                    let (z, rcs) = if bridge { (20.0, 4000.0) } else { (6.0, 150.0 + 500.0 * hash(i + n, j)) };
                    out.push(Point { pos: [a, b, z], vel: v, rcs, kind: Kind::Ship, lead: n == 7 });
                }
            }
        }
    }
    out
}
