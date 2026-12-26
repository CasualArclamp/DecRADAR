//! A small picture of the antenna: a reflector with a thin feed tube, a drive unit with an
//! elevation belt behind it, and an open bowl or a mast. A simple triangle renderer with a depth buffer makes it.
//! It calculates 2 x 2 samples for each pixel, so the edges are smooth.

use crate::world::Kind;
use std::f32::consts::{PI, TAU};

type V = [f32; 3];
/// Three axes and an origin.
type M = [V; 4];

fn add(a: V, b: V) -> V {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn mul(a: V, k: f32) -> V {
    a.map(|v| v * k)
}
fn dot(a: V, b: V) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V, b: V) -> V {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn unit(a: V) -> V {
    mul(a, 1.0 / dot(a, a).sqrt().max(1e-9))
}
fn turn(m: &M, v: V) -> V {
    add(add(mul(m[0], v[0]), mul(m[1], v[1])), mul(m[2], v[2]))
}
fn at(m: &M, v: V) -> V {
    add(turn(m, v), m[3])
}

/// A surface: colour and strength of the mirror highlight.
#[derive(Clone, Copy)]
struct Skin(V, f32);

const SILVER: Skin = Skin([0.66, 0.73, 0.77], 0.22);
const BACK: Skin = Skin([0.50, 0.53, 0.56], 0.15);
const RIM: Skin = Skin([0.72, 0.76, 0.80], 0.6);
const WHITE: Skin = Skin([0.86, 0.87, 0.87], 0.12);
const BAND: Skin = Skin([0.55, 0.56, 0.58], 0.45);
const DRIVE: Skin = Skin([0.22, 0.23, 0.25], 0.25);
const LENS: Skin = Skin([0.30, 0.38, 0.42], 0.8);
const STEEL: Skin = Skin([0.62, 0.64, 0.67], 0.5);
const CASE: Skin = Skin([0.42, 0.47, 0.50], 0.2);
const BLACK: Skin = Skin([0.07, 0.07, 0.08], 0.2);
const TOOTH: Skin = Skin([0.22, 0.22, 0.24], 0.2);
const BRASS: Skin = Skin([0.75, 0.58, 0.25], 0.5);

/// What to draw.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Pose {
    /// Azimuth (0: away from the viewer, clockwise) and elevation, radians.
    pub az: f32,
    pub el: f32,
    /// A large dish stands on a mast; a small one sits in a round case.
    pub mast: bool,
    /// The nose antenna of an aircraft: a flat plate with no step motors, seen from the front.
    pub plate: bool,
    /// The antenna on a ground mount.
    pub kind: Kind,
}

struct Canvas {
    w: usize,
    h: usize,
    /// First row of this part of the picture.
    top: usize,
    px: Vec<V>,
    z: Vec<f32>,
    centre: [f32; 2],
    scale: f32,
    cam: M,
}

impl Canvas {
    /// Screen x, screen y and depth.
    fn project(&self, p: V) -> V {
        [self.centre[0] + self.scale * dot(p, self.cam[0]), self.centre[1] - self.scale * dot(p, self.cam[1]), dot(p, self.cam[2])]
    }

    fn shade(&self, n: V, s: Skin) -> V {
        // The normal always points to the viewer.
        let view = mul(self.cam[2], -1.0);
        let n = if dot(n, view) < 0.0 { mul(n, -1.0) } else { n };
        let light = unit([-0.45, -0.65, 0.85]);
        let d = dot(n, light).max(0.0);
        let sky = 0.5 + 0.5 * n[2];
        let half = unit(add(light, view));
        let hi = s.1 * dot(n, half).max(0.0).powi(10);
        s.0.map(|c| c * (0.46 + 0.14 * sky + 0.46 * d) + hi)
    }

    fn tri(&mut self, p: [V; 3], c: [V; 3]) {
        let q = p.map(|v| self.project(v));
        let area = (q[1][0] - q[0][0]) * (q[2][1] - q[0][1]) - (q[2][0] - q[0][0]) * (q[1][1] - q[0][1]);
        if area.abs() < 1e-6 {
            return;
        }
        let lim = |i: usize, max: usize| {
            let (a, b) = q.iter().fold((f32::MAX, f32::MIN), |m, v| (m.0.min(v[i]), m.1.max(v[i])));
            (a.floor().max(0.0) as usize, (b.ceil().max(0.0) as usize).min(max))
        };
        let ((x0, x1), (y0, y1)) = (lim(0, self.w), lim(1, self.top + self.h));
        for y in y0.max(self.top)..y1 {
            for x in x0..x1 {
                let (fx, fy) = (x as f32 + 0.5, y as f32 + 0.5);
                let e = |a: V, b: V| ((b[0] - a[0]) * (fy - a[1]) - (b[1] - a[1]) * (fx - a[0])) / area;
                let w = [e(q[1], q[2]), e(q[2], q[0]), e(q[0], q[1])];
                if w.iter().any(|v| *v < -1e-4) {
                    continue;
                }
                let z = w[0] * q[0][2] + w[1] * q[1][2] + w[2] * q[2][2];
                let i = (y - self.top) * self.w + x;
                if z < self.z[i] {
                    self.z[i] = z;
                    self.px[i] = add(add(mul(c[0], w[0]), mul(c[1], w[1])), mul(c[2], w[2]));
                }
            }
        }
    }

    /// Four corners with their normals.
    fn quad(&mut self, p: [V; 4], n: [V; 4], s: Skin) {
        let c = n.map(|n| self.shade(n, s));
        self.tri([p[0], p[1], p[2]], [c[0], c[1], c[2]]);
        self.tri([p[0], p[2], p[3]], [c[0], c[2], c[3]]);
    }
    fn flat(&mut self, p: [V; 4], s: Skin) {
        let n = unit(cross(add(p[1], mul(p[0], -1.0)), add(p[3], mul(p[0], -1.0))));
        self.quad(p, [n; 4], s);
    }

    /// Surface of revolution about the third axis of `m`. `skin` gets the angle step.
    fn spin(&mut self, m: &M, profile: &[[f32; 2]], steps: usize, skin: impl Fn(usize) -> Skin) {
        for w in profile.windows(2) {
            let ([r0, z0], [r1, z1]) = (w[0], w[1]);
            for j in 0..steps {
                let (a, b) = (TAU * j as f32 / steps as f32, TAU * (j + 1) as f32 / steps as f32);
                let p = |r: f32, z: f32, t: f32| at(m, [r * t.cos(), r * t.sin(), z]);
                let n = |t: f32| unit(turn(m, [(z1 - z0) * t.cos(), (z1 - z0) * t.sin(), r0 - r1]));
                self.quad([p(r0, z0, a), p(r1, z1, a), p(r1, z1, b), p(r0, z0, b)], [n(a), n(a), n(b), n(b)], skin(j));
            }
        }
    }

    fn rod(&mut self, m: &M, r: f32, z0: f32, z1: f32, s: Skin) {
        self.spin(m, &[[0.0, z0], [r, z0], [r, z1], [0.0, z1]], 20, |_| s);
    }

    /// A rod between two points.
    fn bar(&mut self, a: V, b: V, r: f32, s: Skin) {
        let d = add(b, mul(a, -1.0));
        let len = dot(d, d).sqrt();
        let z = unit(d);
        let x = unit(cross(z, if z[2].abs() < 0.9 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] }));
        self.rod(&[x, cross(z, x), z, a], r, 0.0, len, s);
    }

    fn block(&mut self, m: &M, a: V, b: V, s: Skin) {
        let p = |i: usize| at(m, [if i & 1 == 0 { a[0] } else { b[0] }, if i & 2 == 0 { a[1] } else { b[1] }, if i & 4 == 0 { a[2] } else { b[2] }]);
        for f in [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4], [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]] {
            self.flat(f.map(p), s);
        }
    }

    /// The front of the reflector is silver and the back is dull.
    fn reflector(&mut self, m: &M, depth: f32) {
        const RINGS: usize = 14;
        const STEPS: usize = 64;
        for i in 0..RINGS {
            for j in 0..STEPS {
                let q = |i: usize, j: usize| {
                    let (r, t) = (i as f32 / RINGS as f32, TAU * j as f32 / STEPS as f32);
                    let (c, s) = (r * t.cos(), r * t.sin());
                    (at(m, [c, s, depth * r * r]), unit(turn(m, [-2.0 * depth * c, -2.0 * depth * s, 1.0])))
                };
                let c = [q(i, j), q(i + 1, j), q(i + 1, j + 1), q(i, j + 1)];
                // The side that the viewer sees.
                let front = dot(c[0].1, self.cam[2]) < 0.0;
                self.quad(c.map(|v| v.0), c.map(|v| v.1), if front { SILVER } else { BACK });
            }
        }
        // The rolled edge.
        self.spin(m, &[[0.99, depth], [1.0, depth + 0.02], [1.03, depth + 0.02], [1.035, depth - 0.01], [1.02, depth - 0.10], [0.95, depth - 0.11]], STEPS, |_| RIM);
    }

    /// A toothed belt around two pulleys in the plane `x` of `m`. `travel` moves the teeth.
    fn belt(&mut self, m: &M, x: f32, big: ([f32; 2], f32), small: ([f32; 2], f32), travel: f32) {
        let ((a, ra), (b, rb)) = (big, small);
        let d = [b[0] - a[0], b[1] - a[1]];
        let len = d[0].hypot(d[1]);
        let (dir, open) = (d[1].atan2(d[0]), ((ra - rb) / len).acos());
        let mut path: Vec<[f32; 2]> = vec![];
        let mut arc = |c: [f32; 2], r: f32, from: f32, to: f32, n: usize| {
            path.extend((0..=n).map(|i| from + (to - from) * i as f32 / n as f32).map(|t| [c[0] + r * t.cos(), c[1] + r * t.sin()]));
        };
        arc(a, ra, dir + open, dir + TAU - open, 72);
        arc(b, rb, dir - open, dir + open, 14);
        path.push(path[0]);
        const PITCH: f32 = 0.045;
        let mut s = travel.rem_euclid(2.0 * PITCH);
        for w in path.windows(2) {
            let (p, q) = (w[0], w[1]);
            let l = (q[0] - p[0]).hypot(q[1] - p[1]);
            // Cut the straight parts into teeth.
            let n = (l / (0.5 * PITCH)).ceil().max(1.0) as usize;
            for k in 0..n {
                let f = |k: usize| k as f32 / n as f32;
                let e = |t: f32, x: f32| at(m, [x, p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t]);
                let mid = s + l * (f(k) + 0.5 / n as f32);
                let skin = if (mid / PITCH) as i64 % 2 == 0 { BLACK } else { TOOTH };
                self.flat([e(f(k), x - 0.05), e(f(k + 1), x - 0.05), e(f(k + 1), x + 0.05), e(f(k), x + 0.05)], skin);
            }
            s += l;
        }
    }
}

/// The feed in front of a reflector, or the second reflector.
fn feed(c: &mut Canvas, dish: &M, kind: Kind) {
    match kind {
        Kind::Dish => {
            c.block(dish, [0.22, -0.84, 0.14], [0.46, -0.72, 0.26], BLACK);
            // The feed: a flange, a thin white tube, a ribbed collar and a round cup.
            c.rod(dish, 0.11, 0.0, 0.03, STEEL);
            for i in 0..4 {
                let t = TAU * (i as f32 + 0.5) / 4.0;
                c.bar(at(dish, [0.05 * t.cos(), 0.05 * t.sin(), 0.05]), at(dish, [0.15 * t.cos(), 0.15 * t.sin(), 0.025]), 0.018, STEEL);
            }
            c.rod(dish, 0.048, 0.0, 0.62, WHITE);
            let mut collar = vec![[0.048, 0.52]];
            for i in 0..5 {
                let z = 0.52 + i as f32 * 0.032;
                collar.extend([[0.092, z], [0.092, z + 0.018], [0.066, z + 0.020], [0.066, z + 0.030]]);
            }
            c.spin(dish, &collar, 28, |_| STEEL);
            c.spin(dish, &[[0.066, 0.67], [0.11, 0.71], [0.17, 0.75], [0.17, 0.82], [0.135, 0.825]], 36, |_| WHITE);
            c.spin(dish, &[[0.135, 0.825], [0.12, 0.80], [0.06, 0.785], [0.0, 0.78]], 36, |_| LENS);
        }
        Kind::Cassegrain => {
            // A short feed, and a second reflector on three legs.
            c.rod(dish, 0.11, 0.0, 0.03, STEEL);
            c.spin(dish, &[[0.05, 0.0], [0.07, 0.26], [0.10, 0.30], [0.0, 0.29]], 28, |_| WHITE);
            for i in 0..3 {
                let t = TAU * (i as f32 + 0.25) / 3.0;
                c.bar(at(dish, [0.72 * t.cos(), 0.72 * t.sin(), 0.14]), at(dish, [0.17 * t.cos(), 0.17 * t.sin(), 0.70]), 0.018, STEEL);
            }
            c.spin(dish, &[[0.0, 0.64], [0.10, 0.66], [0.21, 0.71], [0.21, 0.74], [0.0, 0.75]], 40, |_| WHITE);
        }
        Kind::Flat | Kind::Array => {}
    }
}

/// The picture, in RGB. See `part`. Large pictures use some threads, one for each part.
pub fn render(w: usize, h: usize, back: [u8; 3], pose: Pose, size: f32) -> Vec<[u8; 3]> {
    let n = (w * h / 60_000 + 1).min(6);
    let edge = |i: usize| h * i / n;
    std::thread::scope(|s| {
        let jobs: Vec<_> = (0..n).map(|i| s.spawn(move || part(w, h, edge(i)..edge(i + 1), back, pose, size))).collect();
        jobs.into_iter().flat_map(|j| j.join().unwrap()).collect()
    })
}

impl Canvas {
    /// An active array: a dark plate with a thick frame and many small elements in a close grid.
    fn elements(&mut self, m: &M) {
        self.spin(m, &[[0.0, 0.0], [1.0, 0.0], [1.0, 0.10], [0.93, 0.10], [0.93, 0.07], [0.0, 0.07]], 64, |i| if i < 3 { CASE } else { BLACK });
        const STEP: f32 = 0.062;
        for i in -15i32..=15 {
            let y = i as f32 * STEP * 0.866;
            // Each second row moves a half step: a triangular grid.
            let shift = if i % 2 == 0 { 0.0 } else { 0.5 * STEP };
            for j in -15i32..=15 {
                let x = j as f32 * STEP + shift;
                if x * x + y * y < 0.87 * 0.87 {
                    self.block(m, [x - 0.019, y - 0.019, 0.068], [x + 0.019, y + 0.019, 0.078], BRASS);
                }
            }
        }
    }

    /// A flat plate with slots.
    fn slots(&mut self, m: &M) {
        self.spin(m, &[[0.0, 0.0], [1.0, 0.0], [1.0, 0.07], [0.0, 0.07]], 64, |_| STEEL);
        for i in -6i32..=6 {
            let y = i as f32 * 0.145;
            let half = (0.93 - y * y).max(0.0).sqrt();
            let n = (half / 0.13) as i32;
            for j in -n..=n {
                let x = j as f32 * 0.13;
                let t = if (i + j) % 2 == 0 { 0.02 } else { -0.02 };
                self.block(m, [x - 0.045, y + t - 0.012, 0.065], [x + 0.045, y + t + 0.012, 0.082], BLACK);
            }
        }
    }
}

/// Some rows of the picture: `w` x `h` pixels, RGB. `size`: half of the picture height in dish radii.
fn part(w: usize, h: usize, rows: std::ops::Range<usize>, back: [u8; 3], pose: Pose, size: f32) -> Vec<[u8; 3]> {
    const S: usize = 2;
    let (cw, ch) = (w * S, h * S);
    // The camera is in the south and looks down a little.
    let (st, ct) = 0.32f32.sin_cos();
    let bg = back.map(|v| f32::from(v) / 255.0);
    let low = if pose.plate { 0.0 } else { 0.42 };
    let scale = ch as f32 / 2.0 / size;
    let mut c = Canvas {
        w: cw,
        h: rows.len() * S,
        top: rows.start * S,
        px: vec![bg; cw * rows.len() * S],
        z: vec![f32::MAX; cw * rows.len() * S],
        centre: [cw as f32 / 2.0, ch as f32 / 2.0 - low * scale],
        scale,
        cam: [[1.0, 0.0, 0.0], [0.0, st, ct], [0.0, ct, -st], [0.0; 3]],
    };
    let (sa, ca) = (pose.az + if pose.plate { PI } else { 0.0 }).sin_cos();
    let (se, ce) = pose.el.sin_cos();
    // The turning frame: right, forward, up.
    let yoke: M = [[ca, -sa, 0.0], [sa, ca, 0.0], [0.0, 0.0, 1.0], [0.0; 3]];
    let world: M = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [0.0; 3]];
    let forward = turn(&yoke, [0.0, ce, se]);
    let dish: M = [yoke[0], turn(&yoke, [0.0, -se, ce]), forward, mul(forward, 0.26)];
    // About the elevation axis: the third axis is the shaft.
    let shaft = |x: f32, y: f32, z: f32, t: f32| -> M {
        let (s, k) = t.sin_cos();
        [turn(&yoke, [0.0, k, s]), turn(&yoke, [0.0, -s, k]), yoke[0], at(&yoke, [x, y, z])]
    };

    if pose.plate {
        // A slotted plate or a small reflector on two gimbals.
        if pose.kind == Kind::Array {
            c.elements(&dish);
        } else if pose.kind.plate() {
            c.slots(&dish);
        } else {
            c.reflector(&dish, 0.27);
            feed(&mut c, &dish, pose.kind);
        }
        c.rod(&dish, 0.35, -0.25, 0.0, CASE);
        c.bar(at(&yoke, [-0.45, -0.05, 0.0]), at(&yoke, [0.45, -0.05, 0.0]), 0.09, STEEL);
        c.block(&world, [-0.30, 0.45, -0.30], [0.30, 1.0, 0.30], BLACK);
        c.bar([0.0, 0.6, 0.0], [0.0, 0.1, 0.0], 0.16, CASE);
    } else {
        const DEPTH: f32 = 0.27;
        if pose.kind == Kind::Array {
            c.elements(&dish);
        } else if pose.kind.plate() {
            c.slots(&dish);
        } else {
            c.reflector(&dish, DEPTH);
        }
        // Something fixed to the reflector: a frame on its skirt or on its surface.
        let bolts = [0.15f32, 0.75, 1.35, 1.8, 2.4, 3.0, 3.3, 3.9, 4.5, 4.95, 5.5, 6.1];
        for t in bolts.into_iter().filter(|_| !pose.kind.plate()) {
            let out = turn(&dish, [t.cos(), t.sin(), 0.0]);
            let side = turn(&dish, [-t.sin(), t.cos(), 0.0]);
            let m: M = [side, dish[2], out, at(&dish, [1.02 * t.cos(), 1.02 * t.sin(), DEPTH - 0.05])];
            c.rod(&m, 0.016, 0.0, 0.02, BLACK);
        }
        feed(&mut c, &dish, pose.kind);

        // The drive unit behind the reflector tilts with it; the two arms only turn.
        c.rod(&dish, 0.24, -0.10, 0.02, STEEL);
        c.block(&dish, [-0.40, -0.34, -0.36], [0.40, 0.16, -0.08], DRIVE);
        c.block(&dish, [-0.30, -0.46, -0.30], [0.34, -0.34, -0.12], BLACK);
        c.bar(at(&yoke, [-0.60, 0.0, 0.0]), at(&yoke, [0.60, 0.0, 0.0]), 0.05, STEEL);
        for x in [-0.48f32, 0.48] {
            c.block(&yoke, [x - 0.03, -0.13, -1.22], [x + 0.03, 0.13, 0.12], STEEL);
            c.block(&yoke, [x - 0.04, -0.30, -1.22], [x + 0.04, 0.30, -0.98], DRIVE);
        }
        // Elevation belt drive on the left arm.
        let gear = shaft(-0.60, 0.0, 0.0, pose.el);
        c.spin(&gear, &[[0.0, -0.05], [0.07, -0.06], [0.07, -0.03], [0.21, -0.03], [0.21, -0.05], [0.26, -0.05], [0.26, 0.05], [0.0, 0.05]], 40, |_| DRIVE);
        for i in 0..5 {
            let (s, k) = (TAU * i as f32 / 5.0).sin_cos();
            c.bar(at(&gear, [0.06 * k, 0.06 * s, -0.04]), at(&gear, [0.22 * k, 0.22 * s, -0.04]), 0.02, STEEL);
        }
        let (big, small) = (0.27, 0.085);
        let pinion = shaft(-0.60, -0.10, -0.62, pose.el * big / small);
        c.rod(&pinion, small - 0.005, -0.05, 0.05, STEEL);
        c.block(&pinion, [-0.065, -0.012, -0.062], [0.065, 0.012, -0.048], BLACK);
        c.rod(&pinion, 0.13, 0.16, 0.44, BLACK);
        c.belt(&yoke, -0.60, ([0.0, 0.0], big), ([-0.10, -0.62], small), pose.el * big);
        // The turntable with its teeth, and the fixed azimuth motor.
        c.spin(&yoke, &[[0.0, -1.20], [0.62, -1.20]], 48, |_| CASE);
        c.spin(&yoke, &[[0.62, -1.20], [0.66, -1.21], [0.66, -1.28]], 80, |j| if j % 2 == 0 { STEEL } else { BLACK });
        let place = [0.62, -0.52, 0.0];
        let (sm, cm) = (pose.az * 5.0).sin_cos();
        let small: M = [[cm, -sm, 0.0], [sm, cm, 0.0], world[2], place];
        c.spin(&small, &[[0.0, -1.17], [0.13, -1.17], [0.13, -1.29], [0.0, -1.29]], 12, |j| if j % 2 == 0 { BRASS } else { BLACK });
        let motor: M = [world[0], world[1], world[2], place];
        if pose.mast {
            c.rod(&motor, 0.15, -1.62, -1.30, BLACK);
            c.spin(&world, &[[0.80, -1.29], [0.80, -1.37], [0.36, -1.44], [0.30, -1.78], [0.90, -1.82], [0.90, -1.92], [0.0, -1.92]], 48, |_| WHITE);
        } else {
            // The open bowl: white wall and floor, silver band, white cone.
            c.spin(&world, &[[0.0, -1.38], [1.12, -1.38], [1.24, -0.96], [1.24, -0.86], [1.32, -0.86]], 80, |_| WHITE);
            c.spin(&world, &[[1.32, -0.86], [1.32, -0.95]], 80, |_| WHITE);
            c.spin(&world, &[[1.36, -0.95], [1.39, -0.97], [1.39, -1.24], [1.35, -1.27]], 80, |_| BAND);
            c.spin(&world, &[[1.35, -1.27], [1.16, -1.50], [0.86, -1.80], [0.80, -1.84], [0.0, -1.84]], 80, |_| WHITE);
            for t in 0..8 {
                let t = TAU * (t as f32 + 0.5) / 8.0;
                let m: M = [[-t.sin(), t.cos(), 0.0], world[2], [t.cos(), t.sin(), 0.0], [1.32 * t.cos(), 1.32 * t.sin(), -0.905]];
                c.rod(&m, 0.02, 0.0, 0.015, BRASS);
            }
            for (x, y) in [(0.5, -0.55), (-0.5, -0.55), (0.5, 0.55), (-0.5, 0.55)] {
                let m: M = [world[0], world[1], world[2], [x, y, 0.0]];
                c.rod(&m, 0.12, -1.90, -1.80, BLACK);
            }
        }
    }

    let mut out = Vec::with_capacity(w * rows.len());
    for y in 0..rows.len() {
        for x in 0..w {
            let mut s = [0f32; 3];
            for k in 0..S * S {
                s = add(s, c.px[(y * S + k / S) * cw + x * S + k % S].map(|v| v.min(1.0)));
            }
            out.push(s.map(|v| (v / (S * S) as f32 * 255.0) as u8));
        }
    }
    out
}
