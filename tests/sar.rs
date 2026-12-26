//! The ground map modes: the image comes from the I/Q samples, so places, widths, levels and
//! the wrong places of moving objects must agree with the theory.

use decradar::dsp::Rng;
use decradar::gmti::{Found, SLOW};
use decradar::sar::{DBS_COLS, DBS_HALF, Mark, Out, Plan, Sar, Setup, Type, test_points};
use decradar::scene;
use decradar::world::{Antenna, Band, Hardware, NM, Platform, RE, Scenario, World};
use std::collections::BTreeMap;
use std::sync::Arc;

struct Shot {
    plan: Arc<Plan>,
    cols: BTreeMap<usize, Vec<f32>>,
    marks: Vec<Mark>,
    found: Arc<Found>,
    /// Fine detail: its plan, image and the part of the aperture.
    fine: Option<(Arc<Plan>, Arc<Vec<f32>>, f32)>,
    /// Movers in focus, and their places.
    focus: Vec<(u32, (f64, f64))>,
    load: f64,
    /// The longest step, seconds.
    longest: f64,
}

fn shoot(band: Band, set: Setup, secs: f64) -> Shot {
    run(band, set, secs, false, 0.0)
}

/// The same, but it waits for the focus of the movers, which another thread makes.
fn live(band: Band, set: Setup, secs: f64) -> Shot {
    run(band, set, secs, true, 0.0)
}

/// `from`: how far north the aircraft starts, metres.
fn run(band: Band, set: Setup, secs: f64, clock: bool, from: f64) -> Shot {
    let hw = Hardware::new(Platform::Airborne, &Antenna::new(Platform::Airborne, band, 0.65), false);
    let mut w = World::new(Platform::Airborne, Scenario::Pair, hw.reach(), 0.0);
    w.own[1] = from;
    let (mut rng, mut s) = (Rng::new(1), Sar::new(1));
    let (mut plan, mut cols, mut marks) = (None, BTreeMap::new(), vec![]);
    let mut found = Arc::default();
    let mut focus = vec![];
    let mut fine = None;
    let t = std::time::Instant::now();
    let mut longest = 0f64;
    while w.time < secs {
        let t = std::time::Instant::now();
        let dt = s.step(&w, &hw, Setup { on: true, ..set });
        // The first steps load the models.
        if w.time > 0.5 {
            longest = longest.max(t.elapsed().as_secs_f64());
        }
        w.step(dt, &mut rng);
        if clock {
            let wait = if s.message == Some("FOCUS") { 300 } else { 0 };
            std::thread::sleep(std::time::Duration::from_millis(wait));
        }
        for o in s.out.drain(..) {
            match o {
                Out::Start(p) => {
                    marks.clear();
                    focus.clear();
                    cols.clear();
                    plan = Some(p);
                }
                Out::Column(i, c) => {
                    cols.insert(i, c);
                }
                Out::Image(v, _) => cols = v.chunks((v.len() as f64).sqrt() as usize).map(<[f32]>::to_vec).enumerate().collect(),
                Out::Detail(p, v, part) => fine = Some((p, v, part)),
                Out::Mark(m) => marks.push(m),
                Out::Movers(f) => found = f,
                Out::Focus(id, at) => focus.push((id, at)),
            }
        }
    }
    Shot { plan: plan.expect("a plan"), cols, marks, found, fine, focus, load: t.elapsed().as_secs_f64() / secs, longest }
}

impl Shot {
    /// The strongest pixel near a place: column, row, dB.
    fn peak(&self, c: f64, r: f64, reach: i64) -> (f64, f64, f32) {
        let mut best = (0.0, 0.0, f32::MIN);
        for i in c.round() as i64 - reach..=c.round() as i64 + reach {
            for j in r.round() as i64 - reach..=r.round() as i64 + reach {
                if let Some(v) = self.cols.get(&(i.max(0) as usize)).and_then(|v| v.get(j.max(0) as usize))
                    && *v > best.2
                {
                    best = (i as f64, j as f64, *v);
                }
            }
        }
        best
    }
}

/// Each reflector must be at its place. A high object is nearer in range (layover).
fn reflectors(band: Band, set: Setup, secs: f64) -> usize {
    const ALT: f64 = 6096.0;
    let s = shoot(band, set, secs);
    println!("{band:?} {:?} {} m: {} columns, {:.0} % load", set.kind, s.plan.res, s.cols.len(), s.load * 100.0);
    let mut n = 0;
    for p in test_points(0.0) {
        let from = if set.kind == Type::Strip { (0.0, p.pos[1]) } else { (s.plan.origin.0 - s.plan.look.0 * s.plan.near, s.plan.origin.1 - s.plan.look.1 * s.plan.near) };
        let d = (p.pos[0] - from.0).hypot(p.pos[1] - from.1);
        let high = ALT + d * d / (2.0 * RE);
        let up = d - p.pos[2] * high / d;
        let k = up / d;
        let (c, r) = s.plan.pixel(from.0 + (p.pos[0] - from.0) * k, from.1 + (p.pos[1] - from.1) * k);
        let edge = 8.0;
        if c < *s.cols.keys().next().unwrap() as f64 + edge || c > *s.cols.keys().last().unwrap() as f64 - edge || r < edge || r > set.rows as f64 - edge {
            continue;
        }
        let (a, b, v) = s.peak(c - 0.5, r - 0.5, 6);
        println!("  expected {c:.1},{r:.1}  found {a:.0},{b:.0}  {v:.1} dB");
        assert!((a + 0.5 - c).abs() < 1.6 && (b + 0.5 - r).abs() < 1.6);
        // Three pixels (2.4 times the resolution) to the side, the echo is weak.
        let side = |i: f64, j: f64| s.cols[&((a + i) as usize)][(b + j) as usize];
        for (i, j) in [(3.0, 0.0), (-3.0, 0.0), (0.0, 3.0), (0.0, -3.0)] {
            assert!(side(i, j) < v - 14.0, "{i} {j}: {} of {v}", side(i, j));
        }
        n += 1;
    }
    n
}

#[test]
fn strip_puts_reflectors_at_their_place() {
    assert!(reflectors(Band::X, Setup::default(), 14.0) >= 3);
}

/// In L band the echo of one point moves through many gates.
#[test]
fn strip_focuses_in_l_band() {
    assert!(reflectors(Band::L, Setup { looks: 1, ..Setup::default() }, 18.0) >= 3);
}

#[test]
fn spotlight_puts_reflectors_at_their_place() {
    let p = test_points(0.0)[2].pos;
    assert!(reflectors(Band::X, Setup { kind: Type::Spot, res: 1.0, spot: Some((p[0], p[1])), ..Setup::default() }, 3.6) >= 2);
    assert!(reflectors(Band::Ku, Setup { kind: Type::Spot, res: 0.3, spot: Some((p[0], p[1])), ..Setup::default() }, 6.0) >= 1);
}

/// A box on a spotlight image gets a finer scan. The image around it stays, and a reflector has the
/// same place in both.
#[test]
fn a_box_gets_fine_detail() {
    let p = test_points(0.0)[2].pos;
    let set = Setup { kind: Type::Spot, res: 1.0, spot: Some((p[0] + 60.0, p[1] - 40.0)), ..Setup::default() };
    let (s, plain) = std::thread::scope(|t| {
        let a = t.spawn(|| run(Band::X, Setup { detail: Some(((p[0], p[1]), 60.0)), ..set }, 19.0, false, 0.0));
        let b = t.spawn(|| run(Band::X, set, 6.0, false, 0.0));
        (a.join().unwrap(), b.join().unwrap())
    });
    let (plan, img, part) = s.fine.as_ref().expect("a fine image");
    println!("{:.2} m, {} rows, {:.1} s, part {part:.2}, load {:.0} %, longest {:.0} ms", plan.across, plan.rows, plan.time, s.load * 100.0, s.longest * 1e3);
    assert!(*part == 1.0 && plan.across < 0.2 && plan.res < 0.2);
    assert_eq!(s.cols.len(), plain.cols.len());
    let n = plan.rows;
    let top = (0..n * n).max_by(|&a, &b| img[a].total_cmp(&img[b])).unwrap();
    // The place of the strongest echo on the ground, in the two images.
    let fine = plan.world((top / n) as f64 + 0.5, (top % n) as f64 + 0.5, [0.0; 3]);
    let (c, r) = s.plan.pixel(fine.0, fine.1);
    let (a, b, v) = s.peak(c - 0.5, r - 0.5, 6);
    println!("fine {:.1} dB at {c:.1},{r:.1}, coarse {v:.1} dB at {a:.0},{b:.0}", img[top]);
    // The aircraft moved between the images, so a high object can lie to another side by a small distance.
    assert!((a + 0.5 - c).abs() < 2.6 && (b + 0.5 - r).abs() < 2.6);
    // The narrow line: 0.4 m from the peak the echo is weak.
    let step = (0.4 / plan.px).round() as usize;
    for k in [top + step, top - step, top + step * n, top - step * n] {
        assert!(img[k] < img[top] - 12.0, "{} of {}", img[k], img[top]);
    }
}

/// Near the flight path the image is coarse along, but each reflector is at its place. Directly ahead
/// and directly below there is an image too.
#[test]
fn spotlight_near_the_flight_path() {
    let p = test_points(0.0)[2].pos;
    let set = Setup { kind: Type::Spot, res: 1.0, spot: Some((p[0], p[1])), ..Setup::default() };
    std::thread::scope(|t| {
        for deg in [15.0f64, 9.0, 6.0] {
            t.spawn(move || {
                let s = run(Band::X, set, 22.0, false, p[1] - p[0].abs() / deg.to_radians().tan());
                let q = &s.plan;
                println!("{deg} deg: {:.2} m in range, {:.2} m along, {:.1} s, {:.0} % load, {:.0} ms", q.res, q.across, q.time, s.load * 100.0, s.longest * 1e3);
                let from = (q.origin.0 - q.look.0 * q.near, q.origin.1 - q.look.1 * q.near);
                let (d, high) = (q.near, 6096.0 + q.near * q.near / (2.0 * RE));
                let k = 1.0 - p[2] * high / d / d;
                let (c, r) = q.pixel(from.0 + (p[0] - from.0) * k, from.1 + (p[1] - from.1) * k);
                let wide = (q.across / q.px).ceil();
                let (a, b, v) = s.peak(c - 0.5, r - 0.5, 12);
                println!("  expected {c:.1},{r:.1}  found {a:.0},{b:.0}  {v:.1} dB");
                assert!((a + 0.5 - c).abs() < 1.0 + wide && (b + 0.5 - r).abs() < 2.0);
                let far = (3.0 * wide) as usize;
                assert!(s.cols[&(a as usize + far)][b as usize] < v - 14.0 && s.cols[&(a as usize - far)][b as usize] < v - 14.0);
            });
        }
        // Ahead, almost ahead, below, and near below: metres east and north of the aircraft.
        for (x, y) in [(0.0, 30_000.0), (300.0, 20_000.0), (0.0, 0.0), (1500.0, 5000.0), (2500.0, 3500.0)] {
            t.spawn(move || {
                let s = run(Band::X, Setup { spot: Some((x, y)), ..set }, 24.0, false, 0.0);
                let q = &s.plan;
                let mean = s.cols.values().flatten().map(|v| 10f64.powf(f64::from(*v) / 10.0)).sum::<f64>() / (q.rows * q.rows) as f64;
                println!("({x}, {y}): {:.2} m in range, {:.2} m along, {} rows, {:.1} s, level {:.1} dB, {:.0} % load, {:.0} ms", q.res, q.across, q.rows, q.time, 10.0 * mean.log10(), s.load * 100.0, s.longest * 1e3);
                assert_eq!(s.cols.len(), q.rows);
                assert!(mean.is_finite() && mean > 1e-5 && q.across < 60.0);
            });
        }
    });
}

/// The level of flat grass is sigma zero: gamma times the sine of the grazing angle.
#[test]
fn levels_are_sigma_zero() {
    let s = shoot(Band::X, Setup::default(), 14.0);
    let (mut got, mut want, mut n) = (0.0, 0.0, 0);
    let p = test_points(0.0)[1].pos;
    for i in -12..12 {
        for j in -12..12 {
            let (x, y) = (p[0] + 60.0 + f64::from(i) * 2.0, p[1] + f64::from(j) * 2.0);
            let (c, r) = s.plan.pixel(x, y);
            let Some(col) = s.cols.get(&(c as usize)) else { continue };
            got += 10f64.powf(f64::from(col[r as usize]) / 10.0);
            want += f64::from(scene::at(x, y).gamma) * 6250.0 / x.hypot(6250.0);
            n += 1;
        }
    }
    let e = 10.0 * (got / want).log10();
    println!("{n} pixels, error {e:.2} dB");
    assert!(n > 300 && e.abs() < 1.0);
}

/// A vehicle that drives to the radar is in the image, but at a wrong place along the flight.
#[test]
fn movers_are_at_a_wrong_place() {
    let s = shoot(Band::X, Setup { range: 12.5, ..Setup::default() }, 45.0);
    let mid = s.cols.values().flat_map(|c| c.iter().step_by(37)).copied().collect::<Vec<_>>();
    let mean = mid.iter().sum::<f32>() / mid.len() as f32;
    let (mut seen, mut all) = (0, 0);
    for m in &s.marks {
        let (c, r) = s.plan.pixel(m.image.0, m.image.1);
        let (d, k) = (m.image.1 - m.real.1, scene::at(m.real.0, m.real.1).h);
        let (_, _, v) = s.peak(c, r - f64::from(k) * 0.27 / s.plan.px, 6);
        println!("{} {:.0} m/s: moved {d:.0} m, {v:.1} dB, mean {mean:.1} dB", m.kind.name(), m.speed);
        all += 1;
        seen += usize::from(v > mean + 9.0);
    }
    assert!(all >= 4 && seen * 4 >= all * 3, "{seen} of {all}");
    assert!(s.marks.iter().any(|m| (m.image.1 - m.real.1).abs() > 150.0));
}

/// The beam-sharpened map shows a lake at the correct angle and range.
#[test]
fn beam_sharpening_shows_lakes() {
    let s = shoot(Band::X, Setup { kind: Type::Dbs, range: 20.0, ..Setup::default() }, 7.0);
    println!("{} columns, {:.0} % load", s.cols.len(), s.load * 100.0);
    assert!(s.cols.len() == DBS_COLS);
    let mut n = 0;
    for i in -3..5 {
        for j in 0..6 {
            if scene::site(i, j) != scene::Site::Lake {
                continue;
            }
            // The sweep of 6 s goes from left to right while the aircraft flies.
            let (x, y) = scene::centre(i, j);
            let y = y - 247.0 * 6.0 * (x.atan2(y) / DBS_HALF + 1.0) / 2.0;
            let r = (x * x + y * y + 6096f64 * 6096.0).sqrt();
            let (c, g) = ((x.atan2(y) / DBS_HALF + 1.0) / 2.0 * DBS_COLS as f64, (r - s.plan.near) / s.plan.px);
            if !(20.0..DBS_COLS as f64 - 20.0).contains(&c) || !(20.0..425.0).contains(&g) || x.atan2(y).abs() < 0.2 {
                continue;
            }
            let mean = |dg: f64| (0..40).map(|k| f64::from(s.cols[&(c as usize + k % 8 - 4)][(g + dg) as usize + k / 8])).sum::<f64>() / 40.0;
            println!("lake at {:.0} deg {:.0} km: {:.1} dB, near it {:.1} dB", x.atan2(y).to_degrees(), r / 1e3, mean(0.0), mean(45.0));
            assert!(mean(0.0) < mean(45.0) - 6.0);
            n += 1;
        }
    }
    assert!(n >= 1);
}

/// DBS1 and DBS2 are sharper than DBS, and strong reflectors are at their true places, also after
/// some sweeps from a moving aircraft.
#[test]
fn sharper_beams() {
    let mut last = f64::MAX;
    for kind in [Type::Dbs, Type::Dbs1, Type::Dbs2] {
        let s = shoot(Band::X, Setup { kind, ..Setup::default() }, 16.0);
        let mut wide = vec![];
        if kind.patch() {
            // Compare the image with the ground itself, at some offsets.
            let own = [0.0, 0.0, 6096.0];
            let list: Vec<(usize, usize, f64)> = (20..DBS_COLS - 20).step_by(5).flat_map(|c| (20..460).step_by(4).map(move |g| (c, g))).map(|(c, g)| {
                let q = s.plan.world(c as f64 + 0.5, g as f64 + 0.5, own);
                (c, g, 10.0 * f64::from(scene::at(q.0, q.1).gamma).max(1e-4).log10())
            }).collect();
            let like = |dc: i64, dg: i64| {
                let v: Vec<(f64, f64)> = list.iter().filter_map(|t| {
                    let x = *s.cols.get(&((t.0 as i64 + dc) as usize))?.get((t.1 as i64 + dg) as usize)?;
                    x.is_finite().then_some((f64::from(x), t.2))
                }).collect();
                let n = v.len() as f64;
                let (a, b) = v.iter().fold((0.0, 0.0), |m, x| (m.0 + x.0 / n, m.1 + x.1 / n));
                let k = v.iter().fold([0.0; 3], |k, x| [k[0] + (x.0 - a) * (x.1 - b), k[1] + (x.0 - a).powi(2), k[2] + (x.1 - b).powi(2)]);
                (k[0] / (k[1] * k[2]).sqrt(), v.len() as f64 / list.len() as f64)
            };
            let best = (-12..=12).step_by(2).flat_map(|c| (-12..=12).step_by(2).map(move |g| (c, g))).max_by(|a, b| like(a.0, a.1).0.total_cmp(&like(b.0, b.1).0)).unwrap();
            println!("{kind:?}: agrees best with the ground at offset {best:?}: {:.2}, filled {:.2}", like(best.0, best.1).0, like(0, 0).1);
            assert!(best.0.abs() <= 2 && best.1.abs() <= 2 && like(best.0, best.1).0 > 0.3 && like(0, 0).1 > 0.9);
        }
        // The width of the strongest lines of the image, in degrees.
        let mut tops: Vec<(f32, usize, usize)> = s.cols.iter().flat_map(|(c, v)| v.iter().enumerate().map(|(g, x)| (*x, *c, g))).filter(|t| t.0.is_finite() && (40..DBS_COLS - 40).contains(&t.1)).collect();
        tops.sort_by(|a, b| b.0.total_cmp(&a.0));
        let mut used: Vec<(usize, usize)> = vec![];
        for (v, c, g) in tops {
            if used.iter().any(|u| u.0.abs_diff(c) < 60 && u.1.abs_diff(g) < 6) {
                continue;
            }
            used.push((c, g));
            let on = |c: usize| s.cols[&c][g] > v - 3.0;
            let n = (1..40).take_while(|k| on(c + k)).count() + (1..40).take_while(|k| on(c - k)).count() + 1;
            wide.push(n as f64 * 2.0 * s.plan.half.to_degrees() / DBS_COLS as f64);
            if used.len() == 25 {
                break;
            }
        }
        wide.sort_by(f64::total_cmp);
        let w = wide[wide.len() / 2];
        println!("{kind:?}: strong echoes are {w:.3} deg wide, load {:.0} %, longest {:.0} ms", s.load * 100.0, s.longest * 1e3);
        assert!(w < 0.75 * last);
        last = w;
    }
}

#[test]
fn sar_is_faster_than_real_time() {
    for (kind, res) in [(Type::Strip, 1.0), (Type::Strip, 3.0), (Type::Strip, 10.0), (Type::Spot, 0.3), (Type::Dbs, 0.0), (Type::Dbs1, 0.0), (Type::Dbs2, 0.0), (Type::Gmti, 0.0)] {
        let s = shoot(Band::X, Setup { kind, res, gmti: true, rows: 1000, ..Setup::default() }, 6.0);
        println!("{kind:?} {res} m: {:.0} % of the time, longest step {:.0} ms", s.load * 100.0, s.longest * 1000.0);
        // The sound card has 90 ms of sound.
        assert!(s.longest < 0.08);
        assert!(s.load < 0.75);
    }
}

/// Distance to the nearest true object with this radial speed.
fn nearest(t: f64, own: (f64, f64), m: (f64, f64), reach: f64, away: f64) -> Option<f64> {
    scene::points(t, (m.0 - reach, m.0 + reach), (m.1 - reach, m.1 + reach))
        .iter()
        .filter(|p| (radial(p, own) - away).abs() < 1.0)
        .map(|p| (p.pos[0] - m.0).hypot(p.pos[1] - m.1))
        .min_by(f64::total_cmp)
}

fn radial(p: &scene::Point, own: (f64, f64)) -> f64 {
    let (x, y) = (p.pos[0] - own.0, p.pos[1] - own.1);
    (x * p.vel[0] + y * p.vel[1]) / x.hypot(y)
}

/// The wide GMTI map finds most objects that move to or from the radar, and few false ones.
#[test]
fn gmti_finds_movers() {
    for band in [Band::X, Band::Ku] {
        let s = shoot(band, Setup { kind: Type::Gmti, range: 12.5, ..Setup::default() }, 14.0);
        let f = &s.found;
        let mut errors = vec![];
        for m in &f.movers {
            assert!(m.away.abs() >= SLOW * 0.8);
            errors.extend(nearest(m.last, (0.0, 247.0 * m.last), m.pos, 500.0, m.away));
        }
        errors.sort_by(f64::total_cmp);
        let (mut all, mut got) = (0, 0);
        let own = (0.0, 247.0 * f.time);
        for p in &f.truth {
            let near = scene::points(f.time, (p.0 - 150.0, p.0 + 150.0), (p.1 - 150.0, p.1 + 150.0));
            let far = |q: &scene::Point| (q.pos[0] - p.0).hypot(q.pos[1] - p.1);
            let Some(q) = near.iter().filter(|q| q.lead).min_by(|a, b| far(a).total_cmp(&far(b))) else { continue };
            let away = radial(q, own);
            if away.abs() < 3.0 {
                continue;
            }
            all += 1;
            got += usize::from(f.movers.iter().any(|m| (m.away - away).abs() < 1.0 && (m.pos.0 - q.pos[0]).hypot(m.pos.1 - q.pos[1]) < 400.0));
        }
        let middle = errors.get(errors.len() / 2).copied().unwrap_or(9e9);
        println!("{band:?}: {} movers, {} right, middle error {middle:.0} m, found {got} of {all}, {:.0} % load", f.movers.len(), errors.len(), s.load * 100.0);
        assert!(errors.len() * 10 >= f.movers.len() * 9 && got * 10 >= all * 7 && middle < 130.0);
    }
}

/// Beside a strip map, GMTI gives the true place of a vehicle, and the image does not.
#[test]
fn gmti_corrects_the_strip() {
    let s = shoot(Band::X, Setup { gmti: true, ..Setup::default() }, 30.0);
    let good: Vec<_> = s.found.movers.iter().filter(|m| m.n >= 5).collect();
    let mut errors: Vec<f64> = good.iter().map(|m| nearest(m.last, (0.0, 247.0 * m.last), m.pos, 600.0, m.away).unwrap_or(600.0)).collect();
    errors.sort_by(f64::total_cmp);
    let moved = good.iter().map(|m| m.away.abs() * m.range / 247.0).sum::<f64>() / good.len().max(1) as f64;
    println!("{} movers, errors {errors:.0?} m, the image moves them by {moved:.0} m", errors.len());
    assert!(errors.len() >= 8 && errors[errors.len() / 2] < 40.0 && errors[errors.len() * 9 / 10] < 120.0);
}

/// GMTI puts a ship that moves in focus at its true place, and takes it away from the wrong place.
#[test]
fn gmti_focuses_ships() {
    let ships: Vec<_> = scene::points(0.0, (-32_000.0, -12_000.0), (2000.0, 25_000.0)).into_iter().filter(|p| p.lead && p.kind == scene::Kind::Ship).collect();
    // Fast enough for GMTI, and slow enough to stay in the image.
    let ship = ships.iter().find(|p| (3.0..3.7).contains(&radial(p, (0.0, 0.0)).abs())).expect("a ship");
    println!("radial speed {:.1} m/s", radial(ship, (0.0, 0.0)));
    let set = Setup { kind: Type::Spot, res: 2.0, right: false, spot: Some((ship.pos[0], ship.pos[1])), rows: 1000, ..Setup::default() };
    let (fixed, raw) = std::thread::scope(|s| {
        let raw = s.spawn(|| shoot(Band::X, set, 6.5));
        (live(Band::X, Setup { gmti: true, ..set }, 6.5), raw.join().unwrap())
    });
    let mark = raw.marks.iter().find(|m| m.kind == scene::Kind::Ship).expect("the ship");
    // Strongest pixel near the true place and near the wrong place.
    let look = |s: &Shot, q: (f64, f64)| {
        let (c, r) = s.plan.pixel(q.0, q.1);
        s.peak(c, r, 60).2
    };
    let off = (mark.image.0 - mark.real.0).hypot(mark.image.1 - mark.real.1);
    println!("moved by {off:.0} m. True place {:.0} dB, then {:.0} dB. Wrong place {:.0} dB, then {:.0} dB", look(&raw, mark.real), look(&fixed, mark.real), look(&raw, mark.image), look(&fixed, mark.image));
    let (_, at) = fixed.focus.first().expect("a mover in focus");
    let e = (at.0 - mark.real.0).hypot(at.1 - mark.real.1);
    println!("place error {e:.0} m");
    assert!(e < 110.0 && e < 0.6 * off);
    assert!(look(&fixed, mark.real) > look(&raw, mark.real) + 15.0);
    assert!(look(&fixed, mark.image) < look(&raw, mark.image) - 15.0);
}

/// On land the buildings and fences are as strong as the vehicles, and they must stay at their places.
#[test]
fn gmti_focuses_on_land() {
    let spot = (16_500.0, 15_000.0);
    let set = Setup { kind: Type::Spot, res: 1.0, spot: Some(spot), rows: 1000, ..Setup::default() };
    let (fixed, raw) = std::thread::scope(|s| {
        let raw = s.spawn(|| shoot(Band::X, set, 6.7));
        (live(Band::X, Setup { gmti: true, ..set }, 6.7), raw.join().unwrap())
    });
    println!("{} movers in focus: {:?}", fixed.focus.len(), fixed.focus.iter().map(|f| ((f.1.0 - spot.0) as i32, (f.1.1 - spot.1) as i32)).collect::<Vec<_>>());
    let (mut n, mut good) = (0, 0);
    for m in raw.marks.iter().filter(|m| m.speed > 2.5) {
        let (c, r) = raw.plan.pixel(m.real.0, m.real.1);
        let (a, b) = (raw.peak(c, r, 20).2, fixed.peak(c, r, 20).2);
        println!("{} {:.0} m/s: true place {a:.0} dB, then {b:.0} dB", m.kind.name(), m.speed);
        (n, good) = (n + 1, good + i32::from(b > a + 10.0 || b > 18.0));
    }
    println!("{good} of {n} in focus");
    assert!(n >= 4 && good * 10 >= n * 7);
    // Bright ground that the movers do not touch is the same in both images.
    let (mut n, mut other) = (0, 0);
    for (c, col) in &raw.cols {
        for (a, b) in col.iter().zip(&fixed.cols[c]) {
            // Blocks of new bright pixels were the fault.
            n += 1;
            other += i32::from(*b > 0.0 && *a < *b - 8.0);
        }
    }
    println!("{other} of {n} pixels are new and bright");
    assert!(other < 1500);
}

/// GMTI puts the movers of a strip in focus at their true places, and removes the wrong ones.
fn strip_movers(set: Setup, secs: f64) -> (usize, usize) {
    let (a, b) = std::thread::scope(|s| {
        let a = s.spawn(|| shoot(Band::X, set, secs));
        (live(Band::X, Setup { gmti: true, ..set }, secs), a.join().unwrap())
    });
    let (a, b) = (b, a);
    let (first, last) = (*a.cols.keys().next().unwrap() as f64, *b.cols.keys().last().unwrap() as f64);
    let (mut good, mut all) = (0, 0);
    println!("{:?} {} m: {} in focus, longest step {:.0} ms", if set.right { "land" } else { "sea" }, a.plan.res, b.focus.len(), b.longest * 1e3);
    for m in &a.marks {
        let (w, t) = (a.plan.pixel(m.image.0, m.image.1), a.plan.pixel(m.real.0, m.real.1));
        let inside = |p: (f64, f64)| p.0 > first + 30.0 && p.0 < last - 30.0 && p.1 > 20.0 && p.1 < set.rows as f64 - 20.0;
        if !inside(w) || !inside(t) || (w.0 - t.0).abs() < 25.0 {
            continue;
        }
        let near = b.focus.iter().map(|f| (f.1.0 - m.real.0).hypot(f.1.1 - m.real.1)).fold(f64::MAX, f64::min);
        let reach = 12;
        let v = [a.peak(t.0, t.1, reach).2, b.peak(t.0, t.1, reach).2, a.peak(w.0, w.1, 6).2, b.peak(w.0, w.1, 6).2];
        all += 1;
        good += usize::from(near < 80.0 && (v[1] > v[0] + 6.0 || v[2] - v[3] > 6.0));
        println!("  {:?} {:.0} m/s moved {:.0} px: symbol error {near:.0} m; true place {:.0} then {:.0} dB; wrong place {:.0} then {:.0} dB", m.kind, m.speed, w.0 - t.0, v[0], v[1], v[2], v[3]);
    }
    println!("  {good} of {all} at the true place");
    (good, all)
}

#[test]
fn gmti_focuses_the_strip_at_sea() {
    // The first ship that moves and that the radar passes after its aperture is full.
    let ship = scene::points(0.0, (-30_000.0, -12_000.0), (2500.0, 25_000.0)).into_iter().filter(|p| p.lead && p.kind == scene::Kind::Ship && (2.0..6.0).contains(&p.vel[0].abs())).inspect(|p| println!("{:?} {:?}", p.pos, p.vel)).min_by(|a, b| a.pos[1].total_cmp(&b.pos[1])).expect("a ship");
    let range = ship.pos[0].hypot(6096.0) / NM;
    let (good, all) = strip_movers(Setup { right: false, range, ..Setup::default() }, ship.pos[1] / 247.0 + 9.0);
    assert!(all >= 1 && good * 2 > all);
}

/// The radar must not wait for the focus, also with fine resolution.
#[test]
fn strip_focus_is_faster_than_real_time() {
    let s = shoot(Band::X, Setup { gmti: true, res: 1.0, ..Setup::default() }, 32.0);
    println!("1 m strip with GMTI: {} in focus, {:.0} % load, longest step {:.0} ms", s.focus.len(), s.load * 100.0, s.longest * 1e3);
    assert!(s.longest < 0.08 && s.load < 0.75);
}

#[test]
fn gmti_focuses_the_strip_on_land() {
    let (good, all) = strip_movers(Setup::default(), 39.0);
    assert!(all >= 8 && good * 4 >= all * 3);
}

/// The antenna of the Phantom turns to 60 degrees only. With a modern processor it makes a spotlight
/// image in front of the aircraft, and no image of a place outside this limit.
#[test]
fn an_old_antenna_makes_a_spotlight_image() {
    use decradar::radars::RADARS;
    let set = Setup { on: true, kind: Type::Spot, res: 1.0, gimbal: RADARS[0].gimbal, ..Setup::default() };
    let hw = Hardware::new(Platform::Airborne, &RADARS[0].antenna(), false);
    let mut w = World::new(Platform::Airborne, Scenario::Pair, hw.reach(), 0.0);
    let (mut rng, mut s) = (Rng::new(1), Sar::new(1));
    let mut n = 0;
    let mut most = 0f64;
    while w.time < 30.0 {
        let dt = s.step(&w, &hw, set);
        w.step(dt, &mut rng);
        most = most.max(s.az.abs().to_degrees());
        n += s.out.drain(..).filter(|o| matches!(o, Out::Image(..))).count();
    }
    println!("{n} images, antenna to {most:.1} deg");
    assert!(n > 5 && most < 60.0);
    // Directly to the side: no image.
    let side = Setup { spot: Some((w.own[0] + 20_000.0, w.own[1])), ..set };
    for _ in 0..100 {
        let dt = s.step(&w, &hw, side);
        w.step(dt, &mut rng);
    }
    assert!(s.message.is_some_and(|m| m.starts_with("GIMBAL LIMIT")));
}

/// A spotlight with no selected place stays on the place of its first image. The beam goes to the
/// place that the window shows, also when the radar makes the image again.
#[test]
fn spotlight_stays_on_its_place() {
    let hw = Hardware::new(Platform::Airborne, &Antenna::new(Platform::Airborne, Band::X, 0.65), false);
    let mut w = World::new(Platform::Airborne, Scenario::Pair, hw.reach(), 0.0);
    let (mut rng, mut s) = (Rng::new(1), Sar::new(1));
    let set = Setup { on: true, kind: Type::Spot, res: 3.0, ..Setup::default() };
    let (mut shown, mut places, mut worst) = (None::<(f64, f64)>, vec![], 0f64);
    while w.time < 170.0 {
        let dt = s.step(&w, &hw, set);
        w.step(dt, &mut rng);
        for o in s.out.drain(..) {
            if let Out::Start(p) = o {
                shown = Some(p.origin);
                if places.last() != Some(&p.origin) {
                    places.push(p.origin);
                }
            }
        }
        if let Some(p) = shown.filter(|_| s.fill > 0.0) {
            let az = (p.0 - w.own[0]).atan2(p.1 - w.own[1]);
            worst = worst.max(decradar::dsp::wrap(s.az - az).abs().to_degrees());
        }
    }
    places.dedup_by(|a, b| (a.0 - b.0).hypot(a.1 - b.1) < 1.0);
    println!("{} places, largest beam error {worst:.2} deg", places.len());
    assert!(places.len() >= 2, "the radar goes to the next place when the first one is behind");
    assert!(worst < 1.0, "the beam left the place by {worst:.1} degrees");
}
