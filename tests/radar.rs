//! Each mode must find, resolve and track targets from the samples alone.
use decradar::engine::{Cmd, Controls, Engine};
use decradar::wave::Mode;
use decradar::world::{NM, Platform, Scenario, Turn};

fn run(e: &mut Engine, secs: f64) {
    let end = e.world.time + secs;
    while e.world.time < end {
        e.step();
    }
}

/// Lock the scenario target from a track and compare the track with the truth.
fn check(mode: Mode, platform: Platform, scenario: Scenario) {
    let scale = 80.0;
    // The pulse mode cannot see a target in front of hills, so it gets a clear sky.
    let clutter = mode != Mode::Pulse;
    let c = Controls { mode, platform, scenario, scale, clutter, scan: 30.0, bars: 1, tilt: if platform == Platform::Ground { 3.0 } else { 0.5 }, ..Default::default() };
    let mut e = Engine::new(c, 7);
    run(&mut e, 25.0);
    let good = e.tracks.iter().filter(|t| t.firm()).filter(|t| {
        e.world.targets.iter().any(|x| (0..2).map(|k| x.pos[k] - t.pos[k]).fold(0f64, |a, b| a.hypot(b)) < 2500.0)
    });
    let firm = e.tracks.iter().filter(|t| t.firm()).count();
    println!("{mode:?} {platform:?} {scenario:?}: {} good of {firm} firm tracks, {} plots", good.count(), e.plots.len());
    let mut l = e.world.look(&e.world.targets[0]);
    if !e.tracks.iter().any(|t| t.firm() && (t.pos[0] - e.world.targets[0].pos[0]).hypot(t.pos[1] - e.world.targets[0].pos[1]) < 1500.0) {
        l = e.world.look(&e.world.targets[1]);
    }
    e.command(Cmd::Lock(l.az, l.range));
    for _ in 0..10 {
        run(&mut e, 0.5);
        if let Some(s) = e.stt {
            let l = e.world.look(&e.world.targets[0]);
            println!("   {mode:?} {platform:?} dR {:.0} dV {:.1} daz {:.2} del {:.2} snr {:.0} coast {:.2} good", s.range - l.range, s.closure - l.closure, (s.az - l.az).to_degrees(), (s.el - l.el).to_degrees(), s.snr_db, s.coast);
        }
    }
    let s = e.stt.unwrap_or_else(|| panic!("{mode:?} {platform:?}: no lock"));
    let t = e.nearest(&s).expect("lock is not on a target");
    let l = e.world.look(t);
    println!(
        "   range error {:.0} m, closure error {:.1} m/s, az error {:.2} deg, SNR {:.1} dB",
        s.range - l.range,
        s.closure - l.closure,
        (s.az - l.az).to_degrees(),
        s.snr_db
    );
    assert!((s.range - l.range).abs() < 450.0, "range");
    assert!((s.closure - l.closure).abs() < if matches!(mode, Mode::Pulse | Mode::Lprf) { 60.0 } else { 4.0 }, "closure");
    assert!((s.az - l.az).abs() < 0.012, "azimuth");
}

#[test]
fn mprf_air() {
    check(Mode::Mprf, Platform::Airborne, Scenario::Pair);
}
#[test]
fn hprf_air() {
    check(Mode::Hprf, Platform::Airborne, Scenario::Pair);
}
#[test]
fn lprf_air() {
    check(Mode::Lprf, Platform::Airborne, Scenario::Pair);
}
#[test]
fn pulse_ground() {
    check(Mode::Pulse, Platform::Ground, Scenario::Pair);
}
#[test]
fn lprf_ground() {
    check(Mode::Lprf, Platform::Ground, Scenario::Pair);
}
#[test]
fn mprf_ground() {
    check(Mode::Mprf, Platform::Ground, Scenario::Pair);
}
#[test]
fn hprf_ground() {
    check(Mode::Hprf, Platform::Ground, Scenario::Pair);
}

/// Look down at a low target: Doppler finds it, the pulse mode loses it in the clutter.
#[test]
fn look_down() {
    let found = |mode| {
        let c = Controls { mode, scenario: Scenario::LookDown, scale: 40.0, scan: 30.0, bars: 1, tilt: -6.0, ..Default::default() };
        let mut e = Engine::new(c, 3);
        run(&mut e, 14.0);
        let l = e.world.look(&e.world.targets[0]);
        let near = |t: &&decradar::engine::Track| {
            let x = e.world.targets[0].pos;
            (x[0] - t.pos[0]).hypot(x[1] - t.pos[1]) < 1500.0
        };
        let all = e.tracks.iter().filter(|t| t.firm()).count();
        let n = e.tracks.iter().filter(|t| t.firm()).filter(near).count();
        println!("{mode:?}: target at {:.1} nm el {:.1}, {n} on target, {all} tracks", l.range / NM, l.el.to_degrees());
        (n, all)
    };
    let m = found(Mode::Mprf);
    assert!(m.0 >= 1 && m.1 <= 3);
    let p = found(Mode::Pulse);
    assert!(p.1 > 5 || p.0 == 0, "clutter must hide the target or make false tracks");
}

/// A target that flies across the beam goes into the clutter notch and breaks the lock.
#[test]
fn beam_turn_breaks_lock() {
    let c = Controls { mode: Mode::Mprf, scenario: Scenario::Beam, scale: 40.0, scan: 30.0, bars: 1, ..Default::default() };
    let mut e = Engine::new(c, 5);
    e.world.targets[0].cycle = 0.0;
    run(&mut e, 12.0);
    e.command(Cmd::LockBest);
    run(&mut e, 4.0);
    assert!(e.stt.is_some(), "no lock before the turn");
    e.command(Cmd::Turn(Turn::Beam));
    run(&mut e, 25.0);
    assert!(e.stt.is_none(), "{:?}", e.stt);
}

/// The dish follows a crossing target through its step motors.
#[test]
fn dish_follows() {
    let c = Controls { mode: Mode::Mprf, platform: Platform::Ground, scenario: Scenario::Raid, scale: 80.0, tilt: 3.0, ..Default::default() };
    let mut e = Engine::new(c, 5);
    let t = e.world.targets[0].clone();
    println!("target {} starts at {:.1} deg", t.id, e.world.look(&t).az.to_degrees());
    run(&mut e, 14.0);
    for t in &e.tracks {
        let l = e.world.look_at(t.pos, t.vel);
        println!("  track az {:.1} R {:.1} hits {}", l.az.to_degrees(), l.range / NM, t.hits);
    }
    println!("{} tracks, dish at {:.1}", e.tracks.len(), e.dish.0.count.to_degrees());
    e.command(Cmd::Lock(e.world.look(&e.world.targets[0]).az, e.world.look(&e.world.targets[0]).range));
    for _ in 0..12 {
        run(&mut e, 0.5);
        let l = e.world.look(&e.world.targets[0]);
        println!("  dish {:.2} target {:.2} el {:.2} / {:.2} lock {:?}", e.dish.0.dish.to_degrees(), l.az.to_degrees(), e.dish.1.dish.to_degrees(), l.el.to_degrees(), e.stt.map(|s| (s.snr_db, s.coast)));
    }
    let s = e.stt.expect("no lock");
    let now = e.world.look(e.nearest(&s).unwrap());
    let err = (e.dish.0.dish - now.az).to_degrees();
    println!("pointing error {err:.3} deg, rate {:.2} deg/s", e.dish.0.dish_rate.to_degrees());
    assert!(err.abs() < 0.4);
}

#[test]
fn faster_than_real_time() {
    for (mode, _) in Mode::ALL {
        let mut e = Engine::new(Controls { mode, scenario: Scenario::Raid, ..Default::default() }, 1);
        let t = std::time::Instant::now();
        run(&mut e, 3.0);
        let load = t.elapsed().as_secs_f64() / 3.0;
        println!("{mode:?}: {:.0} % of one core", load * 100.0);
        assert!(load < 0.7);
    }
}
