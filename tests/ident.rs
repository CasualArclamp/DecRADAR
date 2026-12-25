//! NCTR and ISAR: the radar must find the correct type from its samples.

use decradar::dsp::{Rng, wrap};
use decradar::ident::{Id, Ident, TYPES};
use decradar::world::{Antenna, Hardware, KT, NM, Platform, Scenario, Turn, World};
use std::sync::Arc;

/// Look at one type for some seconds. `aspect`: angle from the nose, `turn`: its change per second.
fn look(kind: usize, nm: f64, aspect: f64, turn: f64, secs: f64, seed: u64) -> Arc<Id> {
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
    id.id.clone().expect("a result")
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
