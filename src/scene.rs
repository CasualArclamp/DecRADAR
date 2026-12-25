//! The ground that the SAR modes map: coast, hills, fields, woods, a river, roads, airfields,
//! towns, tank farms and lakes, and the vehicles, trains and ships on it. Each place comes
//! from a hash of its coordinates, so the ground has no end and it is always the same.
//! x is east and y is north, metres.

use crate::clutter::{hash, noise};
use crate::models::{self, *};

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

/// The nearest place of interest: parked aircraft, a town, a depot, a lake or a ship at anchor.
pub fn landmark(x: f64, y: f64) -> (f64, f64) {
    let (i, j) = cell(x, y);
    let mut best = ((x, y), 9000.0);
    if x < coast(y) {
        let (i, j) = ((x / SEA).floor() as i64, (y / SEA).floor() as i64);
        for (a, b, ..) in (i - 3..=i + 3).flat_map(|i| (j - 3..=j + 3).filter_map(move |j| anchored(i, j))) {
            let d = (a - x).hypot(b - y);
            if d < best.1 {
                best = ((a, b), d);
            }
        }
        return best.0;
    }
    for a in i - 1..=i + 1 {
        for b in j - 1..=j + 1 {
            let c = if site(a, b) == Site::Airfield { world(a, b, 100.0, 330.0) } else { centre(a, b) };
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

/// Squares of the sea, metres, and the hash values of those with a ship at anchor. Ships with a
/// higher value move.
const SEA: f64 = 2600.0;
const ANCHOR: (f64, f64) = (0.45, 0.72);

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
        let (i, j) = ((x / SEA).floor() as i64, (y / SEA).floor() as i64);
        if let Some((cx, cy, head, model)) = anchored(i, j) {
            let ((s, k), dx, dy) = (head.sin_cos(), x - cx, y - cy);
            if let Some(ship) = solid(model, -(dx * s + dy * k), dx * k - dy * s, 0, 2) {
                return ship;
            }
        }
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
    if (-310.0..510.0).contains(&p) && (208.0..490.0).contains(&q) {
        return apron(p - 100.0, q, base, c);
    }
    if p.abs() > 1597.5 || q < -257.5 || q > 557.5 {
        return g(0.8, base + 2.0);
    }
    g(0.028 + 0.012 * noise(p / 60.0, q / 60.0), base)
}

/// An air base has military aircraft, an airport has airliners.
fn military(c: (i64, i64)) -> bool {
    hash(c.0 * 7 + 40, c.1 * 3 - 11) < 0.5
}

/// Parked aircraft in rows, and hangars behind them. `p`: from the middle, 410 m on each side.
fn apron(p: f64, q: f64, base: f64, c: (i64, i64)) -> Ground {
    let paved = g(0.0035, base);
    let war = military(c);
    if q >= 412.0 {
        // Halls and the tower, at a pitch of 105 m.
        let n = (p / 105.0).round();
        let (a, b) = (p - n * 105.0, q - 450.0);
        let found = match n as i64 {
            2 => solid(TOWER + usize::from(war), a, b, 1, 0),
            -1 | 0 if !war => solid(TERMINAL, a, b, 0, 0),
            n if n.abs() > 3 => None,
            n => match (hash(n + c.0 * 9, c.1) * 4.0) as usize {
                0 => solid(HANGAR + 4, a, b, 1, 0),
                1 => solid(HANGAR + 3, a, b, 0, 0),
                2 => solid(HANGAR + 1, a - 20.0, b, 1, 0).or_else(|| solid(HANGAR + 2, a + 22.0, b, 3, 0)),
                _ => solid(HANGAR, a, b, 0, 0),
            },
        };
        return found.map_or(paved, |s| s.on(base));
    }
    // Rows from the taxiway: middle, distance between aircraft, and the types.
    const ROWS: [[(f64, f64, &[usize]); 3]; 2] = [
        [(252.0, 80.0, &[B747, B757, B747, B737]), (325.0, 46.0, &[B737, B757, B737]), (382.0, 36.0, &[ATR72])],
        [(248.0, 68.0, &[B52, KC135, C130, B52]), (308.0, 24.0, &[F15, F16, F15, A10]), (366.0, 24.0, &[F16, UH60, A10, F15])],
    ];
    for (r, (mid, gap, types)) in ROWS[usize::from(war)].iter().enumerate() {
        let n = (p / gap).round();
        let b = q - mid;
        if b.abs() > 37.0 || n.abs() * gap > 400.0 - gap / 2.0 {
            continue;
        }
        let k = n as i64;
        let id = hash(k + c.0 * 50, r as i64 + c.1 * 9);
        if id < 0.25 {
            continue;
        }
        // Small aircraft stand in groups of one type.
        let group = if *gap < 30.0 { k.div_euclid(5) } else { k };
        let model = types[(hash(group + c.0 * 3, r as i64 + 60 + c.1) * types.len() as f64) as usize];
        // Nobody parks at an exact angle.
        let (sin, cos) = ((id - 0.6) * 0.12).sin_cos();
        let (a, b) = (p - n * gap, b + 2.0 * (id - 0.6));
        if let Some(s) = solid(model, a * cos - b * sin, b * cos + a * sin, 1, 1) {
            return s.on(base);
        }
    }
    paved
}

/// A model with its middle at the origin. `turn`: quarter turns; with 0, its length is along `a`.
/// `kind`: 0 for buildings, 1 for aircraft, 2 for ships.
fn solid(model: usize, a: f64, b: f64, turn: u8, kind: usize) -> Option<Ground> {
    let (u, v) = match turn % 4 {
        0 => (a, b),
        1 => (b, -a),
        2 => (-a, -b),
        _ => (-b, a),
    };
    let (h, rough) = models::ALL[model].at(u, v)?;
    // Smooth metal reflects away from the radar. Edges, inlets and deck parts reflect to it.
    let (smooth, edge, shine) = [(0.10, 0.9, 5.0), (0.14, 2.0, 4.0), (0.22, 2.5, 8.0)][kind];
    Some(Ground { gamma: smooth + edge * rough, h, shine })
}

/// A ship at anchor in a square of the sea: place, heading and model.
fn anchored(i: i64, j: i64) -> Option<(f64, f64, f64, usize)> {
    let id = hash(i + 4000, j + 87);
    let (x, y) = ((i as f64 + 0.5) * SEA, (j as f64 + 0.5) * SEA);
    ((ANCHOR.0..ANCHOR.1).contains(&id) && x < coast(y) - 1800.0).then(|| (x, y, hash(i, j + 9000) * std::f64::consts::TAU, SHIP + (hash(i - 9, j + 31) * 4.0) as usize))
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
        let (a, b, turn) = (a - 54.5, b - 38.5, 2 * (hash(ip, iq + 70) * 2.0) as u8);
        let found = match (hash(ip + 5, iq - 40) * 5.0) as usize {
            0 if r < 200.0 => solid(OFFICE, a, b, turn, 0),
            0 | 1 => solid(FLATS, a, b, turn, 0),
            2 => solid(FLATS + 1, a - 22.0, b, turn, 0).or_else(|| solid(FLATS + 1, a + 22.0, b, turn, 0)),
            3 => solid(HOTEL, a, b, turn, 0),
            // An office block that is not a model, so that not all blocks are the same.
            _ => inside(a, b, 36.0, 21.0).then(|| {
                // Stairs and air conditioning on the roof.
                let (n, m) = ((a / 12.0).round(), (b / 14.0).round());
                let part = hash(ip * 7 + n as i64, iq * 9 + m as i64);
                let on = part > 0.6 && n.abs() < 2.5 && m.abs() < 1.5 && inside(a - n * 12.0, b - m * 14.0, 2.0 + 3.0 * part, 3.5);
                let s = house(h + if on { 3.0 * part } else { 0.0 }, hash(ip, iq + 70));
                Ground { gamma: if on { 0.4 } else { s.gamma }, ..s }
            }),
        };
        return found.map_or(g(0.02, base), |s| s.on(base));
    }
    if id < 0.07 {
        // A park.
        return if noise(p / 14.0, q / 14.0) > 0.6 { g(0.18, base + 9.0) } else { g(0.05, base) };
    }
    if id < 0.27 {
        // Two terraces of houses with gardens between them.
        let v = b - 38.5;
        if let Some(s) = solid(TERRACE, v.abs() - 15.0, a - 54.5, 0, 0) {
            return s.on(base);
        }
    }
    let lots = id >= 0.27;
    let (n, m) = (((a - 9.0) / 30.34).floor(), ((b - 9.0) / 29.5).floor());
    let l = hash(ip * 40 + n as i64, iq * 40 + m as i64);
    let (u, v) = (a - 9.0 - (n + 0.5) * 30.34, b - 9.0 - (m + 0.5) * 29.5);
    if lots
        && l > 0.12
        && let Some(s) = solid(HOUSE + (l * 97.0) as usize % 3, u, v, (l * 1009.0) as u8 % 4, 0)
    {
        return s.on(base);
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
        return if n.abs() < 1.5
            && let Some(s) = solid(SHOPS, p - n * 200.0, q - 225.0, 1, 0) { s.on(base) } else { g(0.01, base) };
    }
    if q > 60.0 {
        // Rows of containers.
        return solid(CONTAINERS, p.abs() - 160.0, q - 95.0, 0, 0).map_or(g(0.01, base), |s| s.on(base));
    }
    let (n, m) = ((p / 95.0).round(), ((q + 90.0) / 95.0).round());
    if n.abs() < 3.5 && m.abs() < 1.5 {
        let (a, b) = (p - n * 95.0, q + 90.0 - m * 95.0);
        let d = a.hypot(b);
        if hash(n as i64 * 5, m as i64 + 70) < 0.5 {
            // Four small tanks in place of a large one.
            if let Some(s) = solid(TANK, a.abs() - 14.0, b.abs() - 14.0, 0, 0) {
                return s.on(base);
            }
        } else         if d < 27.0 {
            return Ground { gamma: if d > 25.0 { 1.0 } else { 0.03 }, h: (base + 14.0) as f32, shine: 4.0 };
        }
        // The wall around each tank.
        if (d - 42.0).abs() < 1.5 {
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
    // Ships that move, one in each square of the sea at most.
    const S: f64 = SEA;
    for i in (x.0 / S).floor() as i64..=(x.1 / S).floor() as i64 {
        for j in (y.0 / S).floor() as i64..=(y.1 / S).floor() as i64 {
            let id = hash(i + 4000, j + 87);
            let (cx, cy) = ((i as f64 + 0.5) * S, (j as f64 + 0.5) * S);
            if id < ANCHOR.1 || cx > coast(cy) - 1800.0 {
                continue;
            }
            let head = hash(i, j + 9000) * std::f64::consts::TAU;
            let speed = 1.0 + 12.0 * (id - ANCHOR.1);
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
