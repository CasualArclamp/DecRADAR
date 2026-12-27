//! NCTR and ISAR: the radar must find the correct type from its samples.

use decradar::dsp::{Rng, wrap};
use decradar::ident::{Id, Ident, TYPES};
use decradar::world::{Antenna, Hardware, KT, NM, Platform, Scenario, Turn, World};
use std::sync::Arc;

/// Look at one type for some seconds. `aspect`: angle from the nose, `turn`: its change per second.
fn look(kind: usize, nm: f64, aspect: f64, turn: f64, secs: f64, seed: u64) -> Arc<Id> {
    watch(kind, nm, aspect, turn, secs, seed).0
}

/// The same, with the identifier and the number of the target.
fn watch(kind: usize, nm: f64, aspect: f64, turn: f64, secs: f64, seed: u64) -> (Arc<Id>, Ident, u32) {
    let hw = Hardware::new(Platform::Airborne, &Antenna::of(Platform::Airborne), true);
    let mut w = World::new(Platform::Airborne, Scenario::Pair, hw.reach(), 0.0);
    w.targets.clear();
    w.own_speed = 0.0;
    w.spawn(nm * NM, 0.2, 7000.0, TYPES[kind].speed * KT, Turn::Hot, 0.0, kind);
    let (mut id, mut rng) = (Ident::new(seed), Rng::new(seed));
    let mut t = w.targets[0].clone();
    // The number of the target gives its engine speed.
    t.id = 1 + seed as u32 % 9;
    let dt = 0.02;
    for i in 0..(secs / dt) as usize {
        let now = i as f64 * dt;
        t.heading = wrap(0.2 + std::f64::consts::PI + (aspect + turn * now).to_radians());
        let l = w.look(&t);
        let air = hw.air(w.own[2], t.pos[2], l.range);
        id.step(now, dt * (0.9 + 0.2 * f64::from(rng.f32())), &t, &l, &hw, air, true);
    }
    (id.id.clone().expect("a result"), id, t.id)
}

/// The sideband sound has the engine lines of the target, and little between them.
#[test]
fn sideband_sound_has_the_engine_lines() {
    use decradar::ident::BURST_PRF;
    for name in ["F-16", "747", "C-130"] {
        let kind = decradar::ident::find(name).unwrap();
        let (id, mut radar, n) = watch(kind, 8.0, 10.0, 0.0, 4.0, 3);
        let (lo, hi) = id.zoom.expect("a sideband");
        let (mut iq, mut time) = (vec![], 0.0);
        for i in 0..70 {
            let dt = 0.013 + 0.001 * f64::from(i % 5);
            time += dt;
            iq.extend(radar.sideband(dt, kind, n).expect("a sound").iq);
        }
        assert!((iq.len() as f64 / BURST_PRF - time).abs() < 1e-3, "the sound has the length of the CPIs");
        let iq = &iq[4000..];
        let level = |f: f64| {
            let s: rustfft::num_complex::Complex<f64> = iq.iter().enumerate().map(|(i, v)| rustfft::num_complex::Complex::new(f64::from(v.re), f64::from(v.im)) * rustfft::num_complex::Complex::from_polar(1.0, -std::f64::consts::TAU * (f * i as f64 / BURST_PRF).fract())).sum();
            s.norm_sqr() / iq.len() as f64
        };
        let near = |f: f64| (-20..=20).map(|d| level(f - (lo + hi) / 2.0 + f64::from(d))).fold(0.0, f64::max);
        let inside: Vec<f64> = id.marks.iter().copied().filter(|m| *m > lo && *m < hi).collect();
        let on = inside.iter().map(|m| near(*m)).fold(0.0, f64::max);
        let gap = inside.windows(2).map(|w| near((w[0] + w[1]) / 2.0)).fold(0.0, f64::max);
        println!("{name}: {lo:.0} to {hi:.0} Hz, {} lines, {:.0} dB above the gaps", inside.len(), 10.0 * (on / gap).log10());
        assert!(on > 10.0 * gap, "{name}");
    }
}

#[test]
fn types_are_correct() {
    let (mut right, mut wrong, mut all) = (0, 0, 0);
    let rows: Vec<_> = (0..TYPES.len())
        .map(|k| {
            std::thread::spawn(move || {
                [(10.0, 12.0), (10.0, 45.0), (10.0, 88.0), (10.0, 165.0), (25.0, 20.0), (25.0, 60.0)].map(|(nm, a)| {
                    let id = look(k, nm, a, 0.3, 5.0, k as u64 * 7 + a as u64);
                    (nm, a, id.name(), id.guesses[0], id.engine, id.length)
                })
            })
        })
        .collect();
    for (k, r) in rows.into_iter().enumerate() {
        let r = r.join().unwrap();
        println!("{:7} {}", TYPES[k].name, r.iter().map(|x| format!("{:2.0}nm {:3.0}° {:>7} {:3.0}%{} {:2.0}m", x.0, x.1, x.3.0, x.3.1 * 100.0, if x.4 { "E" } else { " " }, x.5)).collect::<Vec<_>>().join(" | "));
        for x in r {
            all += 1;
            right += usize::from(x.2 == Some(TYPES[k].name));
            wrong += usize::from(x.2.is_some_and(|n| n != TYPES[k].name));
        }
    }
    println!("{right} right, {wrong} wrong of {all}");
    assert!(right * 10 >= all * 8 && wrong * 20 <= all);
}

/// A turn gives an image: the nose and the tail are at the correct distance.
#[test]
fn isar_shows_the_length() {
    for name in ["747", "F-15"] {
        let k = decradar::ident::find(name).unwrap();
        let id = look(k, 12.0, 30.0, 4.0, 4.0, 3);
        let m = id.image.clone().expect("an image");
        // The extent of the bright pixels along the fuselage.
        let (mut lo, mut hi) = (0f64, 0f64);
        for (i, v) in m.db.iter().enumerate() {
            if *v > -26.0 {
                let c = m.n as f64 / 2.0 - 0.5;
                let (x, y) = (((i % m.n) as f64 - c) * m.px, (c - (i / m.n) as f64) * m.px);
                let u = x * m.nose.0 + y * m.nose.1;
                (lo, hi) = (lo.min(u), hi.max(u));
            }
        }
        let len = decradar::models::ALL[TYPES[k].model].size().0;
        println!("{name}: {:.1} m in the image, {len:.1} m real, across {:.2} m, turned {:.1}° of {:.1}°", hi - lo, m.across, id.turned, id.need);
        assert!((hi - lo - len).abs() < 0.15 * len && m.across < 0.7);
    }
}

/// Both aircraft fly straight, and the target crosses far away. The view changes slowly, and the
/// radar still gets an image.
#[test]
fn isar_works_with_a_slow_crossing() {
    use decradar::engine::{Cmd, Controls, Engine};
    let mut e = Engine::new(Controls { scan: 20.0, bars: 1, ..Default::default() }, 2);
    e.world.targets.clear();
    e.command(Cmd::Spawn(30e3 * decradar::world::FT, 50.0 * NM, decradar::ident::find("B-52").unwrap(), Turn::Course(240f64.to_radians())));
    e.step();
    let l = e.world.look(&e.world.targets[0]);
    e.command(Cmd::Lock(l.az, l.range));
    let from = e.world.time;
    let mut first = None;
    while e.world.time < from + 32.0 {
        if e.stt.is_none() {
            let l = e.world.look(&e.world.targets[0]);
            e.ctl.tilt = l.el.to_degrees();
            e.command(Cmd::Lock(l.az, l.range));
        }
        e.step();
        if first.is_none() && e.view(0.0).id.is_some_and(|i| i.image.is_some()) {
            first = Some(e.world.time - from);
        }
    }
    let id = e.view(0.0).id.expect("a result");
    let m = id.image.as_ref().expect("an image");
    println!("first image after {:.0} s, then {:.2} of {:.2} degrees, {:.2} m across", first.unwrap(), id.turned, id.need, m.across);
    assert!(first.unwrap() < 15.0 && m.across < 1.5);
}

/// From the side there are no engine lines, and the range profile is short. The ISAR image must then
/// give the type.
#[test]
fn image_gives_the_type_from_the_side() {
    let (mut right, mut wrong, mut all) = (0, 0, 0);
    for (kind, ty) in TYPES.iter().enumerate() {
        // The last one turns slowly: its image is three times less sharp across.
        for (seed, aspect, turn) in [(1, 82.0, 0.12), (2, 97.0, 0.12), (3, 108.0, 0.12), (4, 90.0, 0.035)] {
            let id = look(kind, 30.0, aspect, turn, 25.0, seed);
            let good = id.name() == Some(ty.name);
            (right, wrong, all) = (right + usize::from(good), wrong + usize::from(id.name().is_some() && !good), all + 1);
            println!("{:8} {aspect:5.0}: {:?} {:?} lines {} across {:?}", ty.name, id.name(), id.guesses.first(), id.engine, id.image.as_ref().map(|m| (m.across * 10.0).round() / 10.0));
        }
    }
    println!("{right} right, {wrong} wrong of {all}");
    assert!(right * 10 >= all * 8 && wrong * 20 <= all);
}
