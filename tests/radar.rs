//! Each mode must find, resolve and track targets from the samples alone.
use decradar::engine::{Box2, Cmd, Controls, Engine, VIDEO_AZ, VIDEO_R};
use decradar::wave::Mode;
use decradar::world::{Antenna, Band, FT, Kind, NM, Platform, Scenario, Turn};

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
    let c = Controls { mode, platform, antenna: Antenna::of(platform), scenario, scale, clutter, scan: 30.0, bars: 1, tilt: if platform == Platform::Ground { 3.0 } else { 0.5 }, ..Default::default() };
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
    run(&mut e, 15.0);
    assert!(e.stt.is_some_and(|s| s.memory), "no memory: {:?}", e.stt);
    // The target does not come out of the ground clutter: the memory must end.
    run(&mut e, 30.0);
    assert!(e.stt.is_none(), "{:?}", e.stt);
}

/// The dish follows a crossing target through its step motors.
#[test]
fn dish_follows() {
    let c = Controls { mode: Mode::Mprf, platform: Platform::Ground, antenna: Antenna::of(Platform::Ground), scenario: Scenario::Raid, scale: 80.0, tilt: 3.0, ..Default::default() };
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
        let mut e = Engine::new(Controls { mode, scenario: Scenario::Raid, traffic: true, ..Default::default() }, 1);
        let t = std::time::Instant::now();
        run(&mut e, 3.0);
        let load = t.elapsed().as_secs_f64() / 3.0;
        println!("{mode:?}: {:.0} % of one core", load * 100.0);
        assert!(load < 0.7);
    }
}

/// A change of the radar must not stop the waterfall.
#[test]
fn waterfall_runs_after_a_radar_change() {
    let mut e = Engine::new(Controls::default(), 1);
    run(&mut e, 12.0);
    let ground = Controls { mode: Mode::Pulse, platform: Platform::Ground, antenna: Antenna::of(Platform::Ground), scan: 180.0, tilt: 3.0, ..Default::default() };
    e.control(ground);
    e.rows.clear();
    run(&mut e, 1.0);
    assert!(e.rows.len() > 50, "{} rows", e.rows.len());
    e.command(Cmd::Reset);
    e.rows.clear();
    run(&mut e, 1.0);
    assert!(e.rows.len() > 50, "{} rows after a restart", e.rows.len());
}

/// In Pulse mode the dish can lock the ground and stay on it.
#[test]
fn pulse_locks_the_ground() {
    let mut held = 0;
    let c = Controls { mode: Mode::Pulse, platform: Platform::Ground, antenna: Antenna::of(Platform::Ground), scale: 40.0, scan: 180.0, bars: 1, tilt: 3.0, ..Default::default() };
    let spots = [(-120.0f64, 6.0), (-60.0, 8.0), (-10.0, 5.0), (40.0, 9.0), (90.0, 7.0), (150.0, 4.0)];
    for (i, (az, nm)) in spots.into_iter().enumerate() {
        let mut e = Engine::new(c, i as u64);
        run(&mut e, 2.0);
        e.command(Cmd::Lock(az.to_radians(), nm * NM));
        run(&mut e, 8.0);
        let a = e.stt;
        run(&mut e, 15.0);
        println!("{az} deg {nm} nm: at 8 s {:?} then {:?}", a.map(|s| (s.range / NM, s.closure)), e.stt.map(|s| (s.az.to_degrees(), s.el.to_degrees(), s.range / NM, s.closure, s.snr_db, s.coast, s.narrow)));
        if let (Some(a), Some(b)) = (a, e.stt)
            && b.locked()
            && (a.range - b.range).abs() < 300.0
            && a.closure.abs() < 15.0
            && (b.range - nm * NM).abs() < 1300.0
            && b.closure.abs() < 15.0
        {
            held += 1;
        }
    }
    assert!(held >= 5, "{held} of 6");
}

/// The clutter map removes the ground from the tracks of the pulse mode.
#[test]
fn pulse_has_few_false_tracks() {
    let c = Controls { mode: Mode::Pulse, platform: Platform::Ground, antenna: Antenna::of(Platform::Ground), scale: 40.0, scan: 180.0, bars: 1, tilt: 3.0, ..Default::default() };
    let mut found = 0;
    let mut e = Engine::new(c, 1);
    for seed in 1..5 {
        e = Engine::new(c, seed);
        for t in &mut e.world.targets {
            t.pos = t.pos.map(|v| v * 0.8);
        }
        run(&mut e, 30.0);
        let near = |t: &decradar::engine::Track| e.world.targets.iter().any(|x| (x.pos[0] - t.pos[0]).hypot(x.pos[1] - t.pos[1]) < 3000.0);
        let (good, all) = (e.tracks.iter().filter(|t| t.firm() && near(t)).count(), e.tracks.iter().filter(|t| t.firm()).count());
        println!("seed {seed}: {all} firm tracks, {good} on targets");
        assert!(all - good < 3);
        found += good.min(1);
    }
    assert!(found >= 2, "{found}");
    // A click on the target locks it, not the ground.
    let l = e.world.look(&e.world.targets[0]);
    e.command(Cmd::Lock(l.az, l.range));
    run(&mut e, 6.0);
    println!("lock {:?}", e.stt.map(|s| (s.closure, s.snr_db, e.nearest(&s).map(|t| t.id))));
}

/// An aircraft radar in Pulse mode sees much ground. It makes no contacts from it.
#[test]
fn pulse_airborne_has_no_false_contacts() {
    let one = |seed: u64| {
        let c = Controls { mode: Mode::Pulse, scan: 60.0, bars: 2, ..Default::default() };
        let mut e = Engine::new(c, seed);
        let own = e.world.own;
        for t in &mut e.world.targets {
            for i in 0..2 {
                t.pos[i] = own[i] + 0.55 * (t.pos[i] - own[i]);
            }
        }
        run(&mut e, 25.0);
        let near = |t: &decradar::engine::Track| {
            let dt = e.world.time - t.last;
            e.world.targets.iter().any(|x| (x.pos[0] - t.pos[0] - t.vel[0] * dt).hypot(x.pos[1] - t.pos[1] - t.vel[1] * dt) < 3000.0)
        };
        let firm: Vec<_> = e.tracks.iter().filter(|t| t.firm()).collect();
        let good = firm.iter().filter(|t| near(t)).count();
        println!("seed {seed}: {good} true, {} false, {} plots", firm.len() - good, e.view(0.0).plots.len());
        (good, firm.len() - good, e.view(0.0).plots.len())
    };
    let all: Vec<_> = std::thread::scope(|s| (0..4).map(|n| s.spawn(move || one(n))).collect::<Vec<_>>().into_iter().map(|h| h.join().unwrap()).collect());
    assert!(all.iter().map(|x| x.0).sum::<usize>() >= 6, "true tracks");
    assert!(all.iter().map(|x| x.1).sum::<usize>() <= 1, "false tracks");
    assert!(all.iter().all(|x| x.2 < 40), "plots");
}

/// The airborne antenna turns to 100 degrees from the nose. A dish on the ground has no limit.
#[test]
fn lock_stops_at_the_gimbal_limit() {
    // A 360 degree scan of an airborne antenna becomes a scan to its limit.
    for scan in [60.0, 180.0] {
        let mut e = Engine::new(Controls { mode: Mode::Hprf, scan, bars: 1, ..Default::default() }, 3);
        assert!(e.ctl.scan <= 100.0);
        let own = e.world.own;
        let t = &mut e.world.targets[0];
        t.pos = [own[0] + 9.0 * NM, own[1] + 6.0 * NM, own[2]];
        e.world.targets.truncate(1);
        let l = e.world.look(&e.world.targets[0]);
        let s = decradar::engine::Cmd::Hold(l.az, l.range);
        e.command(s);
        run(&mut e, 1.0);
        assert!(e.stt.is_some(), "the antenna turns to {:.0} degrees", l.az.to_degrees());
        for (az, held) in [(95f64, true), (110.0, false)] {
            e.command(Cmd::Hold(az.to_radians(), 9.0 * NM));
            run(&mut e, 0.5);
            assert_eq!(e.stt.is_some_and(|s| s.az > az.to_radians() - 0.02), held, "scan {scan}, {az} degrees");
        }
    }
    let c = Controls::default();
    assert!(!c.past_gimbal(1.7, 0.0) && c.past_gimbal(-1.8, 0.0) && c.past_gimbal(-3.0, 0.5));
}

/// The transmit power changes the echo and the range, but not the scene and not the lock.
#[test]
fn transmit_power_changes_the_echo() {
    use decradar::world::Hardware;
    let g = Platform::Ground;
    let a = Antenna::of(g);
    let more = Antenna { power: 16.0, ..a };
    let (r, r16) = (Hardware::new(g, &a, true).reach(), Hardware::new(g, &more, true).reach());
    assert!(r16 / r > 1.6 && r16 / r <= 2.0, "{r} {r16}");
    for mode in [Mode::Pulse, Mode::Mprf] {
        let c = Controls { mode, platform: g, antenna: a, scan: 20.0, bars: 1, tilt: 6.0, clutter: false, ..Default::default() };
        let mut e = Engine::new(c, 2);
        e.world.targets.truncate(1);
        let t = &mut e.world.targets[0];
        t.pos = [0.0, 20.0 * NM, 5000.0];
        let id = t.id;
        run(&mut e, 4.0);
        let l = e.world.look(&e.world.targets[0]);
        e.command(Cmd::Lock(l.az, l.range));
        run(&mut e, 6.0);
        let before = e.stt.expect("a lock").snr_db;
        e.control(Controls { antenna: Antenna { power: 0.05, ..a }, ..e.ctl });
        run(&mut e, 5.0);
        let after = e.stt.expect("the lock stays").snr_db;
        println!("{mode:?}: {before:.1} dB, then {after:.1} dB");
        assert_eq!(e.world.targets[0].id, id);
        assert!((before - after - 13.0).abs() < 6.0);
    }
}

/// The difference pattern has the curve of a real antenna, and the receiver corrects it.
#[test]
fn monopulse_pattern_is_curved() {
    use decradar::world::Hardware;
    let bw = 0.05;
    let h = Hardware::new(Platform::Airborne, &Antenna::of(Platform::Airborne), true);
    // The two beams that make it, as fields.
    let beam = |x: f64| (-0.6 * std::f64::consts::LN_10 * (x / bw).powi(2)).exp();
    let slope = 0.6 * std::f64::consts::LN_10 / bw;
    for x in [0.0, 0.005, 0.0125, 0.025, 0.04, -0.03] {
        let (right, left) = (beam(x - bw / 2.0), beam(x + bw / 2.0));
        assert!((Hardware::difference(x, bw) - (right - left) / (right + left) / slope).abs() < 1e-4, "{x}");
        assert!((Hardware::angle(Hardware::difference(x, bw), bw) - x).abs() < 1e-6, "{x}");
    }
    // The difference is zero on the axis, has a peak inside the main lobe and then falls.
    let field = |x: f64| 10f64.powf(h.pattern_db(x * h.bw_az, 0.0) / 20.0) * Hardware::difference(x * h.bw_az, h.bw_az);
    let top = (0..200).map(|i| f64::from(i) / 100.0).max_by(|a, b| field(*a).total_cmp(&field(*b))).unwrap();
    println!("peak of the difference at {top:.2} beam widths");
    assert!(field(0.0) == 0.0 && (0.4..0.7).contains(&top) && field(1.2) < 0.4 * field(top));
}

/// A very strong echo in the sidelobes gives false contacts. The guard channel removes them.
#[test]
fn guard_channel_rejects_sidelobe_echoes() {
    let hw = decradar::world::Hardware::new(Platform::Airborne, &Antenna::of(Platform::Airborne), true);
    // The ratio changes its sign from one side of a lobe to the other, and the guard is stronger there.
    let edge = (-hw.lobes_db[0] / 12.0).sqrt();
    let at = |x: f64| hw.ratio(x * hw.bw_az, hw.bw_az);
    assert!(at(edge - 0.05) > 0.0 && at(edge + 0.1) < 0.0 && at(edge + 0.9) > 0.0 && at(edge + 1.1) < 0.0);
    assert!(hw.guard(0.0, 0.0) < 0.2 && hw.guard(0.7 * hw.bw_az, 0.0) < 0.6 && hw.guard((edge + 0.5) * hw.bw_az, 0.0) > 1.4);
    for mode in [Mode::Mprf, Mode::Lprf, Mode::Pulse] {
        let count = |guard: bool| {
            let mut e = Engine::new(Controls { mode, scan: 15.0, bars: 1, clutter: false, guard, scale: 40.0, ..Default::default() }, 3);
            e.world.targets.truncate(1);
            let own = e.world.own;
            e.world.targets[0].rcs = 1e8;
            e.world.targets[0].pos = [own[0] + 7.0 * NM, own[1] + 13.0 * NM, own[2]];
            let (mut n, mut last) = (0, 0.0);
            while e.world.time < 12.0 {
                e.step();
                n += e.view(0.0).plots.iter().filter(|p| p.time > last).count();
                last = e.world.time;
            }
            n
        };
        let (without, with) = (count(false), count(true));
        println!("{mode:?}: {without} contacts without the guard channel, {with} with it");
        assert!(without > 20 && with * 20 <= without);
    }
}

/// The plots of a scan have the correct angle, also from the edge of the beam.
#[test]
fn plots_have_the_correct_angle() {
    let mut e = Engine::new(Controls { mode: Mode::Mprf, scan: 20.0, bars: 1, clutter: false, ..Default::default() }, 5);
    let (own, bw) = (e.world.own, e.view(0.0).hw.bw_az);
    e.world.targets.truncate(1);
    e.world.targets[0].pos = [own[0] + 2.0 * NM, own[1] + 22.0 * NM, own[2]];
    let (mut all, mut last) = (vec![], 0.0);
    while e.world.time < 25.0 {
        e.step();
        let l = e.world.look(&e.world.targets[0]);
        for p in e.view(0.0).plots.iter().filter(|p| p.time > last && p.range.is_some_and(|r| (r - l.range).abs() < 800.0)) {
            all.push((p.az - l.az) / bw);
        }
        last = e.world.time;
    }
    let (mean, rms) = (all.iter().sum::<f64>() / all.len() as f64, (all.iter().map(|v| v * v).sum::<f64>() / all.len() as f64).sqrt());
    println!("{} plots, mean {mean:.3}, rms {rms:.3} beam widths", all.len());
    assert!(all.len() > 10 && mean.abs() < 0.05 && rms < 0.12);
}

/// A held place does not move, and the dish points at it.
#[test]
fn hold_stays() {
    let c = Controls { mode: Mode::Pulse, platform: Platform::Ground, antenna: Antenna::of(Platform::Ground), scan: 180.0, bars: 1, tilt: 1.0, ..Default::default() };
    let mut e = Engine::new(c, 1);
    run(&mut e, 1.0);
    e.command(Cmd::Hold(1.0, 12.0 * NM));
    run(&mut e, 10.0);
    let s = e.stt.expect("hold ended");
    assert!(s.hold && s.az == 1.0 && s.range == 12.0 * NM);
    assert!((e.dish.0.dish - 1.0).abs().to_degrees() < 0.05);
}

/// Each dish of the selection screen finds its first targets with its first scan.
#[test]
fn each_dish_finds_the_first_targets() {
    std::thread::scope(|s| {
        for (name, p, band, size) in decradar::gui::DISHES {
            s.spawn(move || {
                let antenna = Antenna::new(p, band, size);
                let ground = p == Platform::Ground;
                let reach = decradar::world::Hardware::new(p, &antenna, false).reach() / NM;
                let c = Controls {
                    platform: p,
                    antenna,
                    drive: decradar::servo::Drive::of(size),
                    scan: antenna.scan(p),
                    bars: if ground { 1 } else { 2 },
                    tilt: if ground { 3.0 } else { 0.0 },
                    ..Default::default()
                };
                // One run in five finds nothing in this time, so there are more tries.
                let (mut t, mut lost) = (99.0, 0);
                for seed in [3, 4, 5] {
                    let mut e = Engine::new(c, seed);
                    let r = e.world.look(&e.world.targets[0]).range / NM;
                    t = 0.0;
                    while t < 45.0 && !e.tracks.iter().any(|t| t.firm()) {
                        run(&mut e, 1.0);
                        t += 1.0;
                    }
                    println!("{name}: reach {reach:.0} nm, target at {r:.0} nm, track after {t} s, frame {:.1} s", e.view(0.0).frame_s);
                    lost += e.dish.0.lost;
                    if t < 45.0 {
                        break;
                    }
                }
                assert!(t < 45.0, "{name}");
                assert_eq!(lost, 0, "{name}");
            });
        }
    });
}

/// Band and diameter set the beam. Small and large dishes find and lock the target.
#[test]
fn bands_and_sizes() {
    for (band, size) in [(Band::L, 6.0), (Band::S, 6.0), (Band::X, 0.6), (Band::C, 4.2), (Band::Ku, 1.0), (Band::Ka, 0.8)] {
        let antenna = Antenna::new(Platform::Ground, band, size);
        let c = Controls { platform: Platform::Ground, antenna, drive: decradar::servo::Drive::of(size), scan: 30.0, bars: 1, tilt: 3.0, ..Default::default() };
        // About one lock of 30 does not start with a weak echo, so there is a second try.
        let mut e = Engine::new(c, 2);
        for seed in [2, 3] {
            e = Engine::new(c, seed);
            run(&mut e, 14.0);
            let firm = e.tracks.iter().filter(|t| t.firm()).count();
            let l = e.world.look(&e.world.targets[0]);
            e.command(Cmd::Lock(l.az, l.range));
            run(&mut e, 5.0);
            println!("{band:?} {size} m: beam {:.2} deg, {firm} tracks, lock {:?}", antenna.beam(), e.stt.map(|s| (s.snr_db, s.coast, s.narrow)));
            if e.stt.is_some() {
                break;
            }
        }
        let s = e.stt.unwrap_or_else(|| panic!("{band:?} {size} m: no lock"));
        assert!(s.locked() && e.nearest(&s).is_some(), "{band:?} {size} m");
        assert_eq!(e.dish.0.lost + e.dish.1.lost, 0);
    }
}

/// A fast manual movement of the dish must paint the same ground as the search scan.
#[test]
fn fast_movement_keeps_the_picture_sharp() {
    use decradar::engine::{VIDEO_AZ, VIDEO_R};
    let antenna = Antenna::new(Platform::Ground, Band::Ku, 0.6);
    let c = Controls {
        mode: Mode::Pulse,
        platform: Platform::Ground,
        antenna,
        drive: decradar::servo::Drive::of(0.6),
        scale: 20.0,
        scan: 180.0,
        bars: 1,
        tilt: 3.0,
        ..Default::default()
    };
    let mut e = Engine::new(c, 1);
    run(&mut e, 10.0);
    let scan = e.video.clone();
    let from = e.dish.0.dish;
    e.command(Cmd::Hold(decradar::dsp::wrap(from + 2.6), 8.0 * NM));
    run(&mut e, 3.0);
    let (mut sum, mut n) = (0.0, 0);
    for deg in 20..130 {
        let az = decradar::dsp::wrap(from + f64::from(deg).to_radians()).to_degrees();
        let col = ((az + 180.0) / 360.0 * VIDEO_AZ as f64) as usize % VIDEO_AZ;
        for i in col * VIDEO_R..(col + 1) * VIDEO_R {
            if scan[i] > 15.0 {
                sum += (scan[i] - e.video[i]).abs();
                n += 1;
            }
        }
    }
    let error = sum / n as f32;
    println!("mean difference {error:.1} dB in {n} cells");
    assert!(error < 5.0);
}

/// In a lock the radar moves its PRF, so that the echo does not go into a blind range.
#[test]
fn lock_keeps_the_echo_clear() {
    for mode in [Mode::Hprf, Mode::Mprf] {
        let mut e = Engine::new(Controls { mode, ..Default::default() }, 3);
        run(&mut e, 14.0);
        e.command(Cmd::LockBest);
        let mut blind = 0;
        let end = e.world.time + 15.0;
        while e.world.time < end {
            e.step();
            let v = e.view(0.0);
            assert_eq!(v.mode, mode);
            blind += usize::from(v.stt.is_some_and(|s| s.locked() && v.wave.clear(v.wave.fold(s.range)) < 0.5));
        }
        assert!(e.stt.is_some_and(|s| s.locked()));
        assert_eq!(blind, 0, "{mode:?}");
    }
}

/// Auto PRF selects HPRF far away, MPRF near or in clutter, and LPRF very near. The lock stays.
#[test]
fn auto_prf_selects_the_mode() {
    use decradar::world::Turn;
    let (g, a) = (Platform::Ground, Platform::Airborne);
    // Platform, search mode, start range (nm), turn after the first check, modes in order.
    let cases: [(_, _, f64, Option<Turn>, &[Mode]); 5] = [
        (g, Mode::Mprf, 20.8, None, &[Mode::Hprf, Mode::Mprf]),
        (g, Mode::Mprf, 12.4, None, &[Mode::Mprf, Mode::Lprf]),
        (g, Mode::Lprf, 30.0, None, &[Mode::Hprf]),
        // It flies across the beam in the turn: Pulse mode sees it there.
        (a, Mode::Mprf, 32.0, Some(Turn::Cold), &[Mode::Hprf, Mode::Mprf, Mode::Pulse, Mode::Mprf]),
        (a, Mode::Lprf, 16.0, None, &[Mode::Mprf, Mode::Lprf]),
    ];
    std::thread::scope(|s| {
        for (p, mode, nm, turn, want) in cases {
            s.spawn(move || {
                let tilt = if p == g { 6.0 } else { 0.5 };
                // A ground radar gets a lower target, so that it stays in the search beam.
                let c = Controls { mode, platform: p, antenna: Antenna::of(p), auto_prf: true, scan: 20.0, bars: if p == g { 2 } else { 4 }, tilt, ..Default::default() };
                let mut e = Engine::new(c, 4);
                e.world.targets.truncate(1);
                let t = &mut e.world.targets[0];
                let k = (nm + 1.8) * NM / t.pos[0].hypot(t.pos[1]);
                (t.pos[0], t.pos[1]) = (t.pos[0] * k, t.pos[1] * k);
                if p == g {
                    t.pos[2] = 3000.0;
                }
                run(&mut e, 10.0);
                assert_eq!(e.mode(), mode);
                let l = e.world.look(&e.world.targets[0]);
                e.command(Cmd::Lock(l.az, l.range));
                let (mut seen, mut lost) = (vec![], 0.0f64);
                let end = e.world.time + 34.0;
                let mut turned = turn.is_none();
                while e.world.time < end {
                    e.step();
                    let Some(s) = e.stt else { panic!("{p:?} {nm} nm: lock lost in {:?} after {seen:?}", e.mode()) };
                    lost = lost.max(s.coast);
                    if e.world.time > end - 30.0 && seen.last() != Some(&e.mode()) {
                        seen.push(e.mode());
                    }
                    if e.world.time > end - 26.0 && !turned {
                        turned = true;
                        e.command(Cmd::Turn(turn.unwrap()));
                    }
                }
                let s = e.stt.unwrap();
                let l = e.world.look(&e.world.targets[0]);
                println!("{p:?} {nm} nm: {seen:?}, longest coast {lost:.2} s, errors {:.0} m {:.1} m/s", s.range - l.range, s.closure - l.closure);
                assert_eq!(seen, want, "{p:?} {nm}");
                assert!((s.range - l.range).abs() < 200.0);
                e.command(Cmd::Unlock);
                run(&mut e, 0.2);
                assert_eq!(e.mode(), mode);
            });
        }
    });
}

/// MTI makes the ground dark and keeps the target that moves.
#[test]
fn mti_removes_the_ground() {
    use decradar::engine::{VIDEO_AZ, VIDEO_R};
    let c = Controls { mode: Mode::Pulse, platform: Platform::Ground, antenna: Antenna::of(Platform::Ground), scale: 40.0, scan: 180.0, bars: 1, tilt: 3.0, ..Default::default() };
    let run_one = move |seed: u64, mti: bool| {
        let mut e = Engine::new(Controls { mti, ..c }, seed);
        for t in &mut e.world.targets {
            t.pos = t.pos.map(|v| v * 0.3);
        }
        run(&mut e, 8.0);
        // The highest video near the target while the beam passes it. The picture is one CPI
        // behind the dish.
        let mut top = 0.0f32;
        let end = e.world.time + 8.0;
        while e.world.time < end {
            e.step();
            let l = e.world.look(&e.world.targets[0]);
            if decradar::dsp::wrap(e.dish.0.dish - l.az).abs() < 1.5 * e.hw.bw_az {
                let col = ((l.az.to_degrees() + 180.0) / 360.0 * VIDEO_AZ as f64) as usize % VIDEO_AZ;
                let row = (l.range / (40.0 * NM) * VIDEO_R as f64) as usize;
                top = (row - 3..=row + 3).map(|r| e.video[col * VIDEO_R + r]).fold(top, f32::max);
            }
        }
        let ground = e.video.iter().filter(|v| **v > 5.0).count();
        println!("seed {seed} mti {mti}: {ground} bright cells, target {top:.0} dB");
        (ground, top)
    };
    let jobs: Vec<_> = (1..5).map(|s| [false, true].map(|mti| std::thread::spawn(move || run_one(s, mti)))).collect();
    let mut seen = 0;
    for pair in jobs {
        let [off, on] = pair.map(|j| j.join().unwrap());
        assert!(on.0 * 20 < off.0);
        seen += usize::from(on.1 > 5.0);
    }
    assert!(seen >= 3, "{seen}");
}

/// Frequency, size, type and feed set the beam.
#[test]
fn beam_from_frequency_size_and_type() {
    use decradar::world::{Feed, Hardware};
    let g = Platform::Ground;
    let deg = |a: &Antenna, track| {
        let h = Hardware::new(g, a, track);
        (h.bw_az.to_degrees(), h.bw_el.to_degrees(), h.gain_db)
    };
    let a = Antenna { ghz: 10.0, ..Antenna::new(g, Band::X, 1.0) };
    let (az, el, gain) = deg(&a, false);
    assert!((az - 2.0985).abs() < 0.001 && (el - 5.0 * az).abs() < 0.001);
    let near = |x: f64, y: f64| assert!((x - y).abs() < 0.01, "{x} {y}");
    // The pencil beam is round, and has 7 dB more gain.
    near(deg(&a, true).1, az);
    near(deg(&a, true).2 - gain, 6.99);
    near(deg(&Antenna { feed: Feed::Pencil, ..a }, false).1, az);
    // Double the size or the frequency: half of the beam, and 6 dB more gain.
    near(deg(&Antenna { size: 2.0, ..a }, true).0, az / 2.0);
    near(deg(&Antenna { size: 2.0, ..a }, true).2 - deg(&a, true).2, 6.02);
    near(deg(&Antenna { ghz: 12.0, ..a }, true).0, az / 1.2);
    near(deg(&Antenna { kind: Kind::Cassegrain, ..a }, true).0, az * 65.0 / 70.0);
}

/// Search with one antenna and band, and lock with another one.
#[test]
fn own_track_antenna() {
    let (g, a) = (Platform::Ground, Platform::Airborne);
    let sets = [(g, Band::S, 4.0, Band::Ku, 1.0), (g, Band::C, 2.5, Band::X, 1.2), (g, Band::L, 6.0, Band::Ka, 0.8), (a, Band::X, 0.65, Band::Ka, 0.4)];
    std::thread::scope(|s| {
        for (p, b1, d1, b2, d2) in sets {
            s.spawn(move || {
                let (antenna, track) = (Antenna::new(p, b1, d1), Antenna::new(p, b2, d2));
                let mut c = Controls { platform: p, antenna, track: Some(track), scan: 30.0, bars: 1, tilt: if p == g { 5.0 } else { 0.5 }, ..Default::default() };
                c.drive = decradar::servo::Drive::of(c.mass_size());
                let mut e = Engine::new(c, 2);
                assert!((e.hw.lambda - antenna.lambda()).abs() < 1e-9);
                for t in &mut e.world.targets {
                    // Nearer, at the same height.
                    (t.pos[0], t.pos[1]) = (t.pos[0] * 0.6, t.pos[1] * 0.6);
                }
                run(&mut e, 14.0);
                e.command(Cmd::LockBest);
                run(&mut e, 12.0);
                let s = e.stt.unwrap_or_else(|| panic!("{b1:?} {b2:?}: no lock"));
                println!("{b1:?} {d1} m to {b2:?} {d2} m: narrow {} snr {:.0} coast {:.2} at {:.1} nm", s.narrow, s.snr_db, s.coast, s.range / NM);
                assert!(s.locked() && s.narrow && e.nearest(&s).is_some(), "{b1:?} {b2:?}");
                assert!((e.hw.lambda - track.lambda()).abs() < 1e-9);
                e.command(Cmd::Unlock);
                run(&mut e, 0.5);
                assert!((e.hw.lambda - antenna.lambda()).abs() < 1e-9);
            });
        }
    });
}

/// The cursor moves a held dish, and does not touch the search.
#[test]
fn cursor_steers_a_held_dish() {
    let c = Controls { mode: Mode::Pulse, platform: Platform::Ground, antenna: Antenna::of(Platform::Ground), scan: 180.0, bars: 1, tilt: 1.0, ..Default::default() };
    let mut e = Engine::new(c, 1);
    e.command(Cmd::Cursor(0.5, 9.0 * NM));
    run(&mut e, 0.5);
    assert!(e.stt.is_none());
    e.command(Cmd::Hold(0.5, 9.0 * NM));
    run(&mut e, 4.0);
    for i in 1..=60 {
        e.command(Cmd::Cursor(0.5 + 0.01 * f64::from(i), 9.0 * NM));
        run(&mut e, 0.05);
    }
    run(&mut e, 1.0);
    assert!(e.stt.is_some_and(|s| s.hold));
    assert!((e.dish.0.dish - 1.1).abs().to_degrees() < 0.05);
    assert_eq!(e.dish.0.lost, 0);
}

/// The place of a target on the range-Doppler map, as a box around it.
fn box_on(e: &Engine, i: usize) -> Option<(Box2, f32)> {
    let v = e.view(0.0);
    let (rd, t) = (v.rd?, v.truth[i]);
    let w = rd.wave;
    let f = decradar::dsp::circ(2.0 * t.clutter_rel / v.hw.lambda, w.prf());
    let g = w.fold(t.look.range);
    let k = ((f / w.prf() + 0.5) * rd.bins as f64).round() as usize % rd.bins;
    let level = rd.db[(g.round() as usize).min(rd.gates - 1) * rd.bins + k];
    Some((Box2 { wave: w, az: v.az, gates: (g - 4.0, g + 4.0), doppler: (f - 500.0, f + 500.0) }, level))
}

/// A lock on an engine blade line moves to the body line in the box, with the correct speed.
#[test]
fn box_corrects_a_lock_on_a_blade_line() {
    let mut moved = 0;
    for (mode, seed, lines) in [(Mode::Mprf, 3, 1.0), (Mode::Mprf, 5, 2.0), (Mode::Mprf, 7, -1.0), (Mode::Hprf, 3, 1.0)] {
        let mut e = Engine::new(Controls { mode, platform: Platform::Ground, antenna: Antenna::of(Platform::Ground), scan: 20.0, bars: 1, tilt: 6.0, ..Default::default() }, seed);
        e.world.targets.truncate(1);
        let t = &mut e.world.targets[0];
        let k = 24.0 * NM / t.pos[0].hypot(t.pos[1]);
        (t.pos[0], t.pos[1], t.pos[2]) = (t.pos[0] * k, t.pos[1] * k, 4500.0);
        let jem = decradar::ident::TYPES[t.kind].blade_rate();
        run(&mut e, 10.0);
        let l = e.world.look(&e.world.targets[0]);
        e.command(Cmd::Lock(l.az, l.range));
        run(&mut e, 8.0);
        let error = |e: &Engine| {
            let (s, l) = (e.stt.expect("lock"), e.world.look(&e.world.targets[0]));
            (s.closure - l.closure, s.range - l.range)
        };
        // Put the lock on a blade line, if it is not there already.
        if error(&e).0.abs() < 3.0 {
            e.stt.as_mut().unwrap().closure += lines * jem * e.hw.lambda / 2.0;
        }
        // Before the radar corrects it by itself.
        run(&mut e, 0.05);
        let wrong = error(&e);
        let (b, _) = box_on(&e, 0).unwrap();
        e.command(Cmd::Pick(b));
        // A sudden error of more than half a fold has no history, so the fold needs about 1 s.
        run(&mut e, 1.5);
        let soon = error(&e);
        run(&mut e, 8.0);
        let late = error(&e);
        println!("{mode:?} line {lines}: before {wrong:.1?}, after 1.5 s {soon:.1?}, after 8 s {late:.1?}");
        moved += usize::from(wrong.0.abs() > 40.0);
        assert!(soon.0.abs() < 3.0 && late.0.abs() < 3.0 && late.1.abs() < 60.0);
    }
    assert!(moved >= 3, "the lock was on a wrong line {moved} times");
}

/// A box starts a lock from a hold and from a scan. An empty box changes nothing.
#[test]
fn box_starts_a_lock() {
    for hold in [true, false] {
        let mut e = Engine::new(Controls { platform: Platform::Ground, antenna: Antenna::of(Platform::Ground), scan: 20.0, bars: 1, tilt: 6.0, ..Default::default() }, 4);
        e.world.targets.truncate(1);
        let t = &mut e.world.targets[0];
        let k = 24.0 * NM / t.pos[0].hypot(t.pos[1]);
        (t.pos[0], t.pos[1], t.pos[2]) = (t.pos[0] * k, t.pos[1] * k, 4500.0);
        run(&mut e, 10.0);
        if hold {
            let l = e.world.look(&e.world.targets[0]);
            e.command(Cmd::Hold(l.az, l.range));
            run(&mut e, 2.0);
        }
        let end = e.world.time + 10.0;
        let b = loop {
            e.step();
            assert!(e.world.time < end, "the target is not on the map");
            if let Some((b, level)) = box_on(&e, 0).filter(|b| b.1 > 15.0) {
                println!("hold {hold}: {level:.0} dB on the map");
                break b;
            }
        };
        e.command(Cmd::Pick(Box2 { doppler: (b.doppler.0 + 1700.0, b.doppler.0 + 1750.0), gates: (b.gates.0 + 20.0, b.gates.0 + 21.0), ..b }));
        run(&mut e, 0.3);
        assert!(e.stt.is_none_or(|s| s.hold));
        // The box of the earlier map is still correct, because the target moved very little.
        e.command(Cmd::Pick(b));
        run(&mut e, 4.0);
        let (s, l) = (e.stt.expect("lock"), e.world.look(&e.world.targets[0]));
        println!("hold {hold}: errors {:.1} m, {:.1} m/s", s.range - l.range, s.closure - l.closure);
        assert!(s.locked() && !s.hold && (s.range - l.range).abs() < 60.0 && (s.closure - l.closure).abs() < 3.0);
    }
}

/// In Pulse mode the box is on the A-scope.
#[test]
fn box_in_pulse_mode() {
    let mut e = Engine::new(Controls { mode: Mode::Pulse, platform: Platform::Ground, antenna: Antenna::of(Platform::Ground), scan: 20.0, bars: 1, tilt: 5.0, ..Default::default() }, 4);
    run(&mut e, 6.0);
    // Hold a place, then take the strongest echo between 4 and 8 nm.
    e.command(Cmd::Hold(0.1, 20.0 * NM));
    run(&mut e, 1.0);
    let v = e.view(0.0);
    let g = |nm: f64| nm * NM / v.wave.gate_m();
    e.command(Cmd::Pick(Box2 { wave: v.wave, az: v.az, gates: (g(4.0), g(8.0)), doppler: (0.0, 0.0) }));
    run(&mut e, 2.0);
    let s = e.stt.expect("lock");
    println!("pulse: {:.2} nm, locked {}", s.range / NM, s.locked());
    assert!(!s.hold && s.locked() && (3.5..8.5).contains(&(s.range / NM)));
}

/// In a Doppler lock, the echo on the B-scope moves with the target, and the old echo goes dark.
#[test]
fn b_scope_follows_the_lock() {
    use decradar::engine::{VIDEO_AZ, VIDEO_R};
    // Search mode, Auto PRF, middle of the scan.
    for (mode, auto_prf, centre) in [(Mode::Lprf, true, 0.0), (Mode::Mprf, false, 0.0), (Mode::Hprf, false, 0.0), (Mode::Lprf, false, 30.0)] {
        let p = Platform::Ground;
        let c = Controls { mode, auto_prf, centre, platform: p, antenna: Antenna::of(p), scale: 40.0, scan: 60.0, bars: 1, tilt: 6.0, ..Default::default() };
        let mut e = Engine::new(c, 4);
        e.world.targets.truncate(1);
        let t = &mut e.world.targets[0];
        let k = 24.0 * NM / t.pos[0].hypot(t.pos[1]);
        (t.pos[0], t.pos[1], t.pos[2]) = (t.pos[0] * k, t.pos[1] * k, 4500.0);
        run(&mut e, 12.0);
        let l = e.world.look(&e.world.targets[0]);
        e.command(Cmd::Lock(l.az, l.range));
        run(&mut e, 1.0);
        // The strongest cell in the direction of the target, and the level at a range.
        let column = |e: &Engine, l: &decradar::world::Look| {
            let c = ((e.ctl.from_middle(l.az).to_degrees() + 60.0) / 120.0 * VIDEO_AZ as f64) as usize;
            e.video[c * VIDEO_R..(c + 1) * VIDEO_R].to_vec()
        };
        let cell = |r: f64| (r / (40.0 * NM) * VIDEO_R as f64) as usize;
        let first = e.world.look(&e.world.targets[0]);
        run(&mut e, 15.0);
        let l = e.world.look(&e.world.targets[0]);
        assert!(e.stt.is_some_and(|s| s.locked()), "{mode:?}");
        let v = column(&e, &l);
        // Near the target, not the ground close to the radar.
        let far = cell(8.0 * NM);
        let top = (far..VIDEO_R).max_by(|&a, &b| v[a].total_cmp(&v[b])).unwrap();
        let old = e.video.chunks(VIDEO_R).map(|c| c[cell(first.range)]).fold(0.0, f32::max);
        println!("{mode:?} auto {auto_prf} in {:?}: echo {:.0} dB in cell {top}, target in {}, start in {} now {old:.0} dB", e.mode(), v[top], cell(l.range), cell(first.range));
        assert!(top.abs_diff(cell(l.range)) <= 1 && v[top] > 12.0);
        assert!(cell(first.range) > cell(l.range) + 5 && old < v[top] / 2.0);
    }
}

/// The scan goes from side to side of its middle, also behind the radar. It finds a target there.
#[test]
fn scan_centre() {
    let (g, a) = (Platform::Ground, Platform::Airborne);
    for (p, scan, centre, middle) in [(g, 20.0, 90.0, 90.0), (g, 20.0, 175.0, 175.0), (g, 60.0, -120.0, -120.0), (a, 20.0, 40.0, 40.0), (a, 20.0, -90.0, -80.0)] {
        let tilt = if p == g { 6.0 } else { 0.5 };
        let c = Controls { platform: p, antenna: Antenna::of(p), scan, bars: 1, tilt, ..Default::default() };
        let mut e = Engine::new(c, 4);
        e.world.targets.truncate(1);
        let t = &mut e.world.targets[0];
        let r = (if p == g { 24.0 } else { 30.0 }) * NM;
        let az = f64::to_radians(middle + 6.0);
        (t.pos[0], t.pos[1]) = (e.world.own[0] + r * az.sin(), e.world.own[1] + r * az.cos());
        if p == g {
            t.pos[2] = 4500.0;
        }
        run(&mut e, 1.0);
        e.control(Controls { centre, ..c });
        // The dish turns to the new sector first.
        run(&mut e, 6.0);
        let (mut low, mut high) = (0.0f64, 0.0f64);
        let end = e.world.time + 10.0;
        while e.world.time < end {
            e.step();
            let from = decradar::dsp::wrap(e.view(0.0).az - middle.to_radians()).to_degrees();
            (low, high) = (low.min(from), high.max(from));
        }
        println!("{p:?} {scan} at {centre}: {low:.1} to {high:.1} deg from {middle}, {} tracks", e.view(0.0).tracks.len());
        let near = |x: f64| x > scan - 4.0 && x < scan + 4.0;
        assert!(near(high) && near(-low));
        let l = e.world.look(&e.world.targets[0]);
        e.command(Cmd::Lock(l.az, l.range));
        run(&mut e, 2.0);
        assert!(e.stt.is_some_and(|s| s.locked()), "no lock");
        e.command(Cmd::Unlock);
        run(&mut e, 4.0);
        let from = decradar::dsp::wrap(e.view(0.0).az - middle.to_radians()).to_degrees();
        assert!(from.abs() < scan + 4.0);
    }
}

/// The radar finds a lock on a blade line and moves it to the body line. A correct lock stays.
#[test]
fn lock_finds_the_body_line() {
    let g = Platform::Ground;
    let sets = [(Mode::Hprf, Band::S, 6.0, 1.0), (Mode::Hprf, Band::C, 2.5, -1.0), (Mode::Mprf, Band::S, 6.0, 1.0), (Mode::Mprf, Band::C, 2.5, 2.0), (Mode::Mprf, Band::X, 1.8, 1.0), (Mode::Hprf, Band::X, 1.8, 0.0), (Mode::Mprf, Band::C, 2.5, 0.0)];
    std::thread::scope(|s| {
        for (i, (mode, band, size, lines)) in sets.into_iter().enumerate() {
            s.spawn(move || {
                let mut c = Controls { mode, platform: g, antenna: Antenna::new(g, band, size), scan: 20.0, bars: 1, tilt: 6.0, ..Default::default() };
                c.drive = decradar::servo::Drive::of(c.mass_size());
                let mut e = Engine::new(c, i as u64);
                e.world.targets.truncate(1);
                let t = &mut e.world.targets[0];
                let k = 24.0 * NM / t.pos[0].hypot(t.pos[1]);
                (t.pos[0], t.pos[1], t.pos[2]) = (t.pos[0] * k, t.pos[1] * k, 4500.0);
                let jem = decradar::ident::TYPES[t.kind].blade_rate();
                run(&mut e, 10.0);
                let l = e.world.look(&e.world.targets[0]);
                e.command(Cmd::Lock(l.az, l.range));
                run(&mut e, 5.0);
                let error = |e: &Engine| e.stt.expect("lock").closure - e.world.look(&e.world.targets[0]).closure;
                let start = error(&e);
                e.stt.as_mut().unwrap().closure += lines * jem * e.hw.lambda / 2.0;
                let (from, mut wrong) = (e.world.time, 0.0f64);
                while e.world.time < from + 10.0 {
                    e.step();
                    if error(&e).abs() > 5.0 {
                        wrong = e.world.time - from;
                    }
                }
                println!("{mode:?} {band:?} line {lines}: start {start:.1} m/s, wrong for {wrong:.1} s, end {:.1} m/s", error(&e));
                assert!(start.abs() < 3.0 && error(&e).abs() < 3.0 && wrong < 4.0);
                assert!(lines != 0.0 || wrong == 0.0);
            });
        }
    });
}

/// Strong ground near the radar makes no plots in the Doppler modes.
#[test]
fn near_ground_makes_no_plots() {
    use decradar::world::Feed;
    let g = Platform::Ground;
    std::thread::scope(|s| {
        for (mode, band, size) in [(Mode::Mprf, Band::S, 6.0), (Mode::Lprf, Band::S, 6.0), (Mode::Mprf, Band::C, 2.5), (Mode::Hprf, Band::S, 6.0)] {
            s.spawn(move || {
                let antenna = Antenna { feed: Feed::Pencil, ..Antenna::new(g, band, size) };
                let mut c = Controls { mode, platform: g, antenna, scan: 60.0, bars: 1, tilt: 4.5, ..Default::default() };
                c.drive = decradar::servo::Drive::of(c.mass_size());
                let mut e = Engine::new(c, 3);
                run(&mut e, 20.0);
                let v = e.view(0.0);
                let near = v.plots.iter().filter(|p| p.range.is_some_and(|r| r < 4.0 * NM)).count();
                println!("{mode:?} {band:?}: {near} of {} plots are near, {} tracks", v.plots.len(), v.tracks.len());
                assert!(near <= 3);
            });
        }
    });
}

/// LPRF measures the speed from the Doppler, also when it repeats each 15 kt. The PRF does not jump.
#[test]
fn lprf_measures_the_speed() {
    let g = Platform::Ground;
    std::thread::scope(|s| {
        for (band, size, seed) in [(Band::Ka, 2.0, 3), (Band::Ka, 2.0, 4), (Band::X, 1.8, 5), (Band::C, 2.5, 6), (Band::S, 6.0, 7)] {
            s.spawn(move || {
                let mut c = Controls { mode: Mode::Lprf, platform: g, antenna: Antenna::new(g, band, size), scenario: Scenario::LookDown, scale: 40.0, scan: 20.0, centre: 10.0, bars: 2, tilt: 1.0, ..Default::default() };
                c.drive = decradar::servo::Drive::of(c.mass_size());
                let mut e = Engine::new(c, seed);
                run(&mut e, 12.0);
                let l = e.world.look(&e.world.targets[0]);
                e.command(Cmd::Lock(l.az, l.range));
                let from = e.world.time;
                let (mut wrong, mut changes, mut last) = (0.0, 0, None);
                while e.world.time < from + 14.0 {
                    e.step();
                    let now = e.world.time - from;
                    let s = e.stt.unwrap_or_else(|| panic!("{band:?}: lost after {now:.1} s"));
                    let l = e.world.look(&e.world.targets[0]);
                    if (s.closure - l.closure).abs() > 1.0 || !s.locked() {
                        wrong = now;
                    }
                    let gates = e.view(0.0).wave.gates;
                    changes += usize::from(now > 7.0 && last.is_some_and(|g| g != gates));
                    last = Some(gates);
                }
                let (s, l) = (e.stt.unwrap(), e.world.look(&e.world.targets[0]));
                println!("{band:?} {size} m: speed correct after {wrong:.1} s, then {changes} PRF changes, range error {:.0} m", s.range - l.range);
                assert!(wrong < 7.0 && changes <= 1 && (s.range - l.range).abs() < 60.0);
            });
        }
    });
}

/// The angles from the beam axis and back are exact, also near the zenith.
#[test]
fn beam_angles_near_the_zenith() {
    use decradar::dsp::{off_beam, on_beam};
    for el in [0.0f64, 3.0, 45.0, 85.0, 88.0] {
        let beam = (2.9, el.to_radians());
        for (x, y) in [(0.0, 0.0), (0.02, -0.01), (-0.05, 0.03), (0.06, 0.06)] {
            let (a, e) = on_beam(beam, x, y);
            let (p, q) = off_beam(beam, a, e);
            assert!((p - x).abs() < 1e-9 && (q - y).abs() < 1e-9, "{el}: {x} {y} -> {p} {q}");
        }
    }
}

/// The ground dish finds a high fighter in a scan and holds a lock on it.
#[test]
fn dish_tracks_a_high_fighter() {
    let g = Platform::Ground;
    std::thread::scope(|s| {
        for (seed, (mode, feet, nm)) in (5..8).flat_map(|n| [(Mode::Pulse, 40e3, 4.0), (Mode::Mprf, 40e3, 4.0), (Mode::Lprf, 40e3, 4.0), (Mode::Mprf, 60e3, 2.0), (Mode::Lprf, 50e3, 3.0), (Mode::Pulse, 30e3, 3.0), (Mode::Lprf, 30e3, 8.0)].map(|x| (n, x))) {
            s.spawn(move || {
                let mut c = Controls { mode, platform: g, antenna: Antenna::of(g), scale: 20.0, scan: 20.0, ..Default::default() };
                c.drive = decradar::servo::Drive::of(c.mass_size());
                let mut e = Engine::new(c, seed);
                e.world.targets.clear();
                e.command(Cmd::Spawn(feet * decradar::world::FT, nm * NM, decradar::ident::F16, decradar::world::Turn::Hot));
                let id = e.world.targets[0].id;
                let find = |e: &Engine| e.world.look(e.world.targets.iter().find(|t| t.id == id).unwrap());
                // The user follows the fighter with the Tilt control.
                while e.world.time < 5.0 {
                    e.ctl.tilt = find(&e).el.to_degrees().min(85.0);
                    e.step();
                }
                let l = find(&e);
                let seen = e.view(0.0).plots.iter().filter(|p| p.range.is_some_and(|r| (r - l.range).abs() < 1500.0)).count();
                e.command(Cmd::Lock(l.az, l.range));
                let from = e.world.time;
                let (mut top, mut worst, mut held) = (0f64, 0f64, 0.0);
                while e.world.time < from + 25.0 {
                    let dt = e.world.time;
                    e.step();
                    let (l, dt) = (find(&e), e.world.time - dt);
                    if let Some(s) = e.stt.filter(|s| s.locked()) {
                        held += dt;
                        top = top.max(l.el);
                        if e.world.time > from + 3.0 {
                            worst = worst.max((s.range - l.range).abs());
                        }
                    }
                }
                println!("{mode:?} {feet:.0} ft {nm} nm: tilt {:.0}, {seen} plots, held {held:.1} of 25 s, highest {:.1} deg, range error {worst:.0} m, {}", e.ctl.tilt, top.to_degrees(), e.view(0.0).message);
                // Overhead, the dish turns by 180 degrees. In Pulse mode, 36 seeds hold 18.7 s or more.
                assert!(seen > 0 && held > if mode == Mode::Pulse { 18.0 } else { 20.0 });
            });
        }
    });
}

/// A target turns across the beam and back. The lock waits in the memory, or uses Pulse mode, and does not follow the ground.
#[test]
fn lock_survives_a_beam_turn() {
    let p = Platform::Airborne;
    std::thread::scope(|s| {
        for (band, auto, seed) in [(Band::Ku, false, 0), (Band::Ku, true, 3), (Band::X, true, 1), (Band::X, false, 2)] {
            s.spawn(move || {
                let c = Controls { mode: Mode::Mprf, auto_prf: auto, platform: p, antenna: Antenna::new(p, band, 0.65), scenario: Scenario::Beam, scale: 80.0, centre: -10.0, ..Default::default() };
                let mut e = Engine::new(c, seed);
                run(&mut e, 12.0);
                while e.stt.is_none() && e.world.time < 24.0 {
                    let l = e.world.look(&e.world.targets[0]);
                    e.command(Cmd::Lock(l.az, l.range));
                    e.step();
                }
                let from = e.world.time;
                let (mut memory, mut pulse, mut worst) = (0.0, 0.0, 0f64);
                while e.world.time < from + 45.0 {
                    let before = e.world.time;
                    e.step();
                    let s = e.stt.unwrap_or_else(|| panic!("{band:?} seed {seed}: lost after {:.0} s", before - from));
                    let l = e.world.look(&e.world.targets[0]);
                    memory += if s.memory { e.world.time - before } else { 0.0 };
                    pulse += if e.mode() == Mode::Pulse { e.world.time - before } else { 0.0 };
                    worst = worst.max((s.el - l.el).abs().to_degrees());
                }
                let (s, l) = (e.stt.unwrap(), e.world.look(&e.world.targets[0]));
                println!("{band:?} auto {auto} seed {seed}: memory {memory:.1} s, Pulse mode {pulse:.1} s, elevation error {worst:.2} deg, range error {:.0} m", s.range - l.range);
                // Auto PRF sees the target in Pulse mode, so it does not need the memory.
                assert!((if auto { pulse } else { memory }) > 3.0 && worst < 1.0 && (s.range - l.range).abs() < 100.0 && s.coast < 0.5);
            });
        }
    });
}

/// A dish that turns during the dwell must not move the plots or swing the track.
#[test]
fn scan_direction_does_not_move_the_plots() {
    let p = Platform::Ground;
    std::thread::scope(|s| {
        for (mode, band, size) in [(Mode::Mprf, Band::Ku, 0.6), (Mode::Hprf, Band::Ku, 0.6), (Mode::Mprf, Band::C, 2.5)] {
            s.spawn(move || {
                let mut c = Controls { mode, platform: p, antenna: Antenna::new(p, band, size), scan: 20.0, bars: 1, tilt: 3.0, scale: 40.0, ..Default::default() };
                c.drive = decradar::servo::Drive::of(c.mass_size());
                let mut e = Engine::new(c, 1);
                e.world.targets.truncate(1);
                let t = &mut e.world.targets[0];
                let k = 16.0 * NM / t.pos[0].hypot(t.pos[1]);
                t.pos = [t.pos[0] * k, t.pos[1] * k, 2500.0];
                let (mut sum, mut speed, mut n, mut last) = (0f64, 0f64, 0, 0.0);
                while e.world.time < 25.0 {
                    e.step();
                    let v = e.view(0.0);
                    let l = e.world.look(&e.world.targets[0]);
                    for q in v.plots.iter().filter(|q| q.time > last && q.range.is_some_and(|r| (r - l.range).abs() < 400.0)) {
                        sum += (q.az - l.az).to_degrees().powi(2);
                        n += 1;
                    }
                    last = v.time;
                    if v.time > 12.0 {
                        assert_eq!(v.tracks.len(), 1);
                        let t = &e.world.targets[0];
                        let (x, y) = (t.speed * t.heading.sin(), t.speed * t.heading.cos());
                        speed = speed.max((v.tracks[0].vel[0] - x).hypot(v.tracks[0].vel[1] - y));
                    }
                }
                let rms = (sum / f64::from(n)).sqrt();
                println!("{mode:?} {band:?}: {n} plots, azimuth error {rms:.3} deg, worst track speed error {speed:.0} m/s");
                assert!(n > 10 && rms < 0.05 * e.hw.bw_az.to_degrees() && speed < 40.0);
            });
        }
    });
}

/// MTI in a lock: the ground is dark, and the lock stays on the target and not on the ground.
#[test]
fn mti_lock_ignores_the_ground() {
    let sets = [(Platform::Ground, 3000.0, 5.0, 1), (Platform::Ground, 12000.0, 5.0, 4), (Platform::Airborne, 12000.0, -5.4, 0), (Platform::Airborne, 19000.0, -1.0, 2)];
    std::thread::scope(|s| {
        for (p, alt, tilt, seed) in sets {
            s.spawn(move || {
                let mut c = Controls { mode: Mode::Pulse, platform: p, antenna: Antenna::of(p), mti: true, scan: 20.0, bars: 1, tilt, scale: 40.0, ..Default::default() };
                if p == Platform::Ground {
                    c.drive = decradar::servo::Drive::of(c.mass_size());
                }
                let mut e = Engine::new(c, seed);
                e.world.targets.truncate(1);
                let t = &mut e.world.targets[0];
                let k = 14.0 * NM / t.pos[0].hypot(t.pos[1]);
                t.pos = [t.pos[0] * k, t.pos[1] * k, alt * FT];
                run(&mut e, 5.0);
                let l = e.world.look(&e.world.targets[0]);
                e.command(Cmd::Lock(l.az, l.range));
                run(&mut e, 20.0);
                let l = e.world.look(&e.world.targets[0]);
                let s = e.stt.unwrap_or_else(|| panic!("{p:?} {alt} ft: no lock"));
                let col = (((c.from_middle(s.az) / c.scan.to_radians() + 1.0) / 2.0 * VIDEO_AZ as f64) as usize).min(VIDEO_AZ - 1);
                let col = &e.video[col * VIDEO_R..(col + 1) * VIDEO_R];
                let at = l.range / (c.scale * NM) * VIDEO_R as f64;
                let bright = col.iter().enumerate().filter(|(i, v)| (*i as f64 - at).abs() > 12.0 && **v > 5.0).count();
                println!("{p:?} {alt} ft: range error {:.0} m, bright ground {bright} of {VIDEO_R}", s.range - l.range);
                assert!((s.range - l.range).abs() < 200.0 && bright < VIDEO_R / 20);
            });
        }
    });
}

/// Two bars see different ground. MTI must not subtract one bar from the other.
#[test]
fn mti_with_two_bars_is_dark() {
    let c = Controls { mode: Mode::Pulse, mti: true, scan: 20.0, bars: 2, tilt: 0.0, scale: 40.0, ..Default::default() };
    let mut e = Engine::new(c, 3);
    run(&mut e, 14.0);
    let bright = e.video.iter().filter(|v| **v > 5.0).count() as f64 / e.video.len() as f64;
    println!("bright {:.1} %, {} tracks", 100.0 * bright, e.view(0.0).tracks.len());
    assert!(bright < 0.05);
}

/// Two aircraft that fly near each other have two tracks, and no track jumps between them.
#[test]
fn a_pair_has_two_steady_tracks() {
    let p = Platform::Ground;
    // The echo can fade at the same time in some scans, so the test uses the mean of some runs.
    // With 150 seeds, HPRF is correct for 85 % of the time.
    let sums = std::sync::Mutex::new([(0, 0); 3]);
    std::thread::scope(|s| {
        for (mode, scan, seed) in [(Mode::Mprf, 20.0, 1), (Mode::Mprf, 20.0, 2), (Mode::Hprf, 20.0, 3), (Mode::Hprf, 20.0, 4), (Mode::Hprf, 20.0, 5), (Mode::Mprf, 60.0, 4), (Mode::Mprf, 60.0, 5), (Mode::Mprf, 60.0, 6)] {
            let sums = &sums;
            s.spawn(move || {
                let mut c = Controls { mode, platform: p, antenna: Antenna::new(p, Band::Ku, 0.6), scan, bars: 1, tilt: 3.0, scale: 80.0, ..Default::default() };
                c.drive = decradar::servo::Drive::of(c.mass_size());
                let mut e = Engine::new(c, seed);
                for (t, r) in e.world.targets.iter_mut().zip([20.0, 20.5]) {
                    let k = r * NM / t.pos[0].hypot(t.pos[1]);
                    t.pos = [t.pos[0] * k, t.pos[1] * k, 2400.0];
                }
                run(&mut e, 12.0);
                let (mut looks, mut good) = (0, 0);
                while e.world.time < 30.0 {
                    e.step();
                    let v = e.view(0.0);
                    let on = |q: &decradar::engine::Track, t: &decradar::world::Target| {
                        let dt = v.time - q.last;
                        let off = (0..2).map(|i| q.pos[i] + q.vel[i] * dt - t.pos[i]).fold(0f64, |a, b| a.hypot(b));
                        let (x, y) = (t.speed * t.heading.sin(), t.speed * t.heading.cos());
                        off < 500.0 && (q.vel[0] - x).hypot(q.vel[1] - y) < 60.0
                    };
                    let targets = &e.world.targets;
                    looks += 1;
                    // In HPRF, two aircraft at one speed are one line at times. A track can then have
                    // a gap, but no track is at a wrong place.
                    good += usize::from(if mode == Mode::Hprf {
                        v.tracks.len() <= 2 && v.tracks.iter().all(|q| targets.iter().any(|t| on(q, t)))
                    } else {
                        v.tracks.len() == 2 && targets.iter().all(|t| v.tracks.iter().any(|q| on(q, t)))
                    });
                }
                println!("{mode:?} scan {scan}: correct tracks for {} % of the time", 100 * good / looks);
                let i = usize::from(mode == Mode::Hprf) + 2 * usize::from(scan > 30.0);
                let mut sums = sums.lock().unwrap();
                sums[i] = (sums[i].0 + good, sums[i].1 + looks);
            });
        }
    });
    for ((good, looks), least) in sums.into_inner().unwrap().into_iter().zip([90, 50, 50]) {
        assert!(good * 100 > least * looks, "{good} of {looks}");
    }
}

/// Civil aircraft are always there, they stay on their routes, and the Cessnas are low and slow.
#[test]
fn civil_traffic_does_not_end() {
    use decradar::world::{AIRLINERS, KT, LIGHT, World};
    for (platform, reach) in [(Platform::Airborne, 80.0), (Platform::Ground, 115.0), (Platform::Ground, 15.0)] {
        let mut rng = decradar::dsp::Rng::new(5);
        let mut w = World::new(platform, Scenario::Pair, reach * NM, 0.0);
        w.traffic = true;
        w.step(0.1, &mut rng);
        let near = World::near(platform, reach * NM);
        let (mut full, mut off, mut turns, mut ids) = (0, 0f64, 0, std::collections::BTreeSet::new());
        let mut legs = std::collections::BTreeMap::new();
        for _ in 0..6000 {
            w.step(0.2, &mut rng);
            let civil: Vec<_> = w.targets.iter().filter(|t| t.leg.is_some()).collect();
            full += i32::from(civil.len() == AIRLINERS + LIGHT);
            for t in &civil {
                let l = t.leg.unwrap();
                // Distance from the line between the two waypoints.
                let (a, c) = (l.net.place(l.from), l.course());
                let side = (t.pos[0] - a.0) * c.cos() - (t.pos[1] - a.1) * c.sin();
                off = off.max(side.abs() / l.net.size);
                turns += i32::from(legs.insert(t.id, l).is_some_and(|o| o != l));
                if ids.insert(t.id) && w.time > 5.0 {
                    let r = w.look(t).range / NM;
                    assert!(r > 8.0 * near.min(1.0) || near < 0.5, "a new aircraft at {r:.1} nm");
                }
                assert!(!l.net.low || (t.pos[2] < 5000.0 * FT && t.speed < 130.0 * KT));
            }
        }
        println!("{platform:?} {reach} nm: full {:.0} %, {} aircraft in 20 min, {turns} new legs, {:.0} % of a leg off the line", f64::from(full) / 60.0, ids.len(), off * 100.0);
        assert!(full > 5700 && turns > 10 && off < 0.25);
        w.traffic = false;
        w.step(0.1, &mut rng);
        assert_eq!(w.targets.len(), 2);
    }
}

/// The radar finds airliners and Cessnas, and its tracks are real aircraft.
#[test]
fn radar_tracks_civil_traffic() {
    let (mut good, mut bad, mut light) = (0, 0, 0);
    let runs: Vec<_> = (1..9)
        .map(|seed| {
            // The Cessnas are far below the aircraft.
            let tilt = if seed % 2 == 0 { -7.0 } else { 1.0 };
            std::thread::spawn(move || {
                let mut e = Engine::new(Controls { mode: Mode::Mprf, scan: 60.0, tilt, traffic: true, ..Default::default() }, seed);
                run(&mut e, 45.0);
                let mut n = (0, 0, 0);
                let low: Vec<_> = e.world.targets.iter().filter(|q| q.leg.is_some_and(|l| l.net.low)).map(|q| e.world.look(q)).map(|l| format!("{:.0} nm {:.0}°/{:.0}° {:.0} kt", l.range / NM, l.az.to_degrees(), l.el.to_degrees(), l.closure / 0.5144)).collect();
                println!("tilt {tilt}: {low:?}");
                for t in e.tracks.iter().filter(|t| t.firm()) {
                    let dt = e.world.time - t.last;
                    let q = e.world.targets.iter().find(|q| (q.pos[0] - t.pos[0] - t.vel[0] * dt).hypot(q.pos[1] - t.pos[1] - t.vel[1] * dt) < 1.5 * NM);
                    match q {
                        Some(q) => {
                            n.0 += 1;
                            n.2 += i32::from(q.leg.is_some_and(|l| l.net.low));
                        }
                        None => n.1 += 1,
                    }
                }
                n
            })
        })
        .collect();
    for r in runs {
        let n = r.join().unwrap();
        (good, bad, light) = (good + n.0, bad + n.1, light + n.2);
    }
    println!("{good} real tracks, {light} of them Cessnas, {bad} false");
    assert!(good >= 16 && light >= 2 && bad * 8 <= good);
}

/// HPRF looks down at targets that cross at an angle. The FM slope must not put the far ground on them.
#[test]
fn hprf_finds_low_targets() {
    // Only HPRF has an FM slope.
    for mode in [Mode::Pulse, Mode::Mprf, Mode::Lprf] {
        let mut e = Engine::new(Controls { mode, tilt: -4.0, ..Default::default() }, 1);
        while e.world.time < 1.0 {
            e.step();
            assert!(e.view(0.0).wave.ramp == 0.0, "{mode:?}");
        }
    }
    for (alt, nm, course) in [(18_000.0, 25.0, 2.4), (9000.0, 25.0, 2.0), (9000.0, 40.0, 2.4), (9000.0, 40.0, 3.0)] {
        let c = Controls { mode: Mode::Hprf, bars: 4, scan: 10.0, ..Default::default() };
        let mut e = Engine::new(c, 1);
        e.world.targets.clear();
        e.world.spawn(nm * NM, 0.1, alt * 0.3048, 250.0, Turn::Course(course), 0.0, 0);
        // The transmitter covers the echo at some ranges, so a track can stop for a short time.
        let (mut all, mut on) = (0, 0);
        while e.world.time < 12.0 {
            e.step();
            if e.world.time > 3.0 {
                let t = &e.world.targets[0];
                all += 1;
                on += usize::from(e.tracks.iter().any(|k| k.firm() && (k.pos[0] - t.pos[0]).hypot(k.pos[1] - t.pos[1]) < 2000.0));
                assert!(e.tracks.iter().filter(|k| k.firm()).count() < 2, "a false track");
            }
        }
        println!("{alt} ft, {nm} nm, course {course}: a track for {} % of the time", 100 * on / all);
        assert!(on * 10 > all * 6);
    }
}

/// Manual steering: the beam stays where the user points it, finds a target that the scan does not
/// see, and locks it. The ground must not make tracks.
#[test]
fn manual_steering_finds_a_target() {
    for (mode, platform, el, az) in [
        (Mode::Pulse, Platform::Airborne, 9.0, 20.0),
        (Mode::Hprf, Platform::Airborne, 9.0, 20.0),
        (Mode::Mprf, Platform::Airborne, 9.0, 20.0),
        (Mode::Lprf, Platform::Airborne, 9.0, 20.0),
        // To the side, the ground has all speeds of this low PRF, but the beam does not see it.
        (Mode::Lprf, Platform::Airborne, 9.0, 45.0),
        (Mode::Mprf, Platform::Airborne, -8.0, 20.0),
        (Mode::Hprf, Platform::Airborne, -8.0, 20.0),
        (Mode::Pulse, Platform::Ground, 35.0, 20.0),
        (Mode::Mprf, Platform::Ground, 35.0, 20.0),
        (Mode::Lprf, Platform::Ground, 35.0, 20.0),
    ] {
        let ground = platform == Platform::Ground;
        let c = Controls { mode, platform, antenna: Antenna::of(platform), scan: if ground { 180.0 } else { 60.0 }, steer: Some((-40.0, 20.0)), ..Default::default() };
        let mut e = Engine::new(c, 2);
        e.world.targets.clear();
        let range = if ground { 9.0 } else { 14.0 } * NM;
        let (r, az) = (range * f64::to_radians(el).cos(), f64::to_radians(az));
        let alt = e.world.own[2] + range * f64::to_radians(el).sin();
        e.world.spawn(r, az, alt, 200.0, Turn::Hot, 0.0, 0);
        while e.world.time < 6.0 {
            e.step();
        }
        let look = |e: &Engine| e.world.look(&e.world.targets[0]);
        let near = |e: &Engine, t: &decradar::engine::Track| (0..3).map(|i| (t.pos[i] - e.world.targets[0].pos[i]).powi(2)).sum::<f64>().sqrt() < 1500.0;
        assert!(!e.tracks.iter().any(|t| t.firm() && near(&e, t)), "the beam looks at another place");
        // The user moves the beam to the target and follows it.
        while e.world.time < 14.0 {
            let l = look(&e);
            e.control(Controls { steer: Some((l.az.to_degrees() + 0.3, l.el.to_degrees() - 0.3)), ..c });
            e.step();
        }
        let good = e.tracks.iter().filter(|t| t.firm() && near(&e, t)).count();
        let firm = e.tracks.iter().filter(|t| t.firm()).count();
        e.command(Cmd::LockBeam);
        while e.world.time < 18.0 {
            e.step();
        }
        let l = look(&e);
        let held = e.stt.is_some_and(|s| (s.range - l.range).abs() < 500.0 && (s.az - l.az).abs() * l.el.cos() < 0.02);
        println!("{mode:?} {platform:?} el {el}: {good} of {firm} tracks are the target, lock {held}");
        assert!(good == 1 && firm == 1 && held);
    }
}

/// When the beam looks up, the airborne LPRF also tracks targets far to the side of the nose.
#[test]
fn lprf_sees_to_the_side() {
    for seed in 1..4 {
        let mut e = Engine::new(Controls { mode: Mode::Lprf, scale: 40.0, tilt: 3.0, traffic: false, ..Default::default() }, seed);
        e.world.targets.clear();
        for (i, az) in [-52f64, -37.0, 37.0, 52.0].into_iter().enumerate() {
            let up = 4f64.to_radians().sin() * 20.0 * NM;
            e.world.spawn(20.0 * NM, az.to_radians(), e.world.own[2] + up, 220.0, if i % 2 == 0 { Turn::Hot } else { Turn::Cold }, 0.0, 0);
        }
        let (mut seen, mut all, mut bad, mut next) = (0, 0, 0, 15.0);
        while e.world.time < 35.0 {
            e.step();
            if e.world.time < next {
                continue;
            }
            next += 1.0;
            let off = |t: &decradar::engine::Track, x: usize| {
                let dt = e.world.time - t.last;
                (0..2).map(|i| (t.pos[i] + t.vel[i] * dt - e.world.targets[x].pos[i]).powi(2)).sum::<f64>().sqrt()
            };
            all += 4;
            seen += (0..4).filter(|x| e.tracks.iter().any(|t| t.firm() && off(t, *x) < 2500.0)).count();
            bad += e.tracks.iter().filter(|t| t.firm() && (0..4).all(|x| off(t, x) > 2500.0)).count();
        }
        println!("seed {seed}: {seen} of {all}, {bad} false");
        assert!(seen * 100 > all * 90 && bad == 0);
    }
}

/// An aircraft on a collision course stays at one azimuth, also when the radar changes its speed.
/// An aircraft that points at the radar does not.
#[test]
fn collision_course_keeps_the_azimuth() {
    for (az, nm) in [(-11.6f64, 30.0), (35.0, 30.0), (-55.0, 25.0)] {
        let drift = |turn: Turn| {
            let mut w = decradar::world::World::new(Platform::Airborne, Scenario::Pair, 80.0 * NM, 0.0);
            let mut rng = decradar::dsp::Rng::new(1);
            w.traffic = false;
            w.targets.clear();
            w.spawn(nm * NM, az.to_radians(), w.own[2], 257.0, turn, 0.0, 0);
            let (mut far, mut near) = (0f64, f64::MAX);
            while w.time < 200.0 && near > 2.0 * NM {
                if w.time > 20.0 {
                    w.own_speed = 205.0;
                }
                w.step(0.02, &mut rng);
                let l = w.look(&w.targets[0]);
                near = near.min(l.range);
                far = far.max((l.az.to_degrees() - az).abs());
            }
            (far, near / NM)
        };
        let (a, b) = (drift(Turn::Collide), drift(Turn::Hot));
        println!("from {az}: collision course {:.2} deg of drift to {:.1} nm, to the radar {:.1} deg to {:.1} nm", a.0, a.1, b.0, b.1);
        assert!(a.0 < 1.0 && a.1 <= 2.0 && b.0 > 5.0 * a.0);
    }
}

/// The time and the power of the echo sound for each CPI.
fn loud(e: &mut Engine, s: &mut decradar::sound::Synth, secs: f64) -> Vec<(f64, f64)> {
    let mut out = vec![];
    let end = e.world.time + secs;
    while e.world.time < end {
        e.step();
        let mut buf = vec![];
        s.render(e.echo.as_ref().unwrap(), e.tone.as_ref().unwrap(), &[], &mut buf);
        assert!(e.stt.is_some() || e.tone.unwrap().level == 0.0, "the warning receiver sounds in a scan");
        out.push((e.world.time, buf.iter().map(|v| f64::from(v[0]).powi(2)).sum::<f64>() / buf.len().max(1) as f64));
    }
    out
}

/// In a scan, an aircraft makes a sound only when the radar detects it, and a strong echo is louder.
#[test]
fn a_scan_sounds_only_what_it_detects() {
    use decradar::sound::Synth;
    for mode in [Mode::Mprf, Mode::Hprf, Mode::Lprf, Mode::Pulse] {
        // Near, far, and too far. The scan is narrow, so that the beam passes the aircraft many times.
        let got: Vec<(f64, f64, usize)> = [15.0, 35.0, 300.0]
            .map(|nm| {
                let c = Controls { mode, scan: 20.0, bars: 1, tilt: 0.0, scale: 80.0, traffic: false, clutter: false, ..Default::default() };
                let mut e = Engine::new(c, 3);
                e.world.targets.clear();
                if nm < 100.0 {
                    e.world.spawn(nm * NM, 0.05, e.world.own[2], if mode == Mode::Lprf { 228.0 } else { 240.0 }, Turn::Collide, 0.0, 0);
                }
                let mut p: Vec<f64> = loud(&mut e, &mut Synth::new(48_000.0), 8.0).into_iter().filter(|x| x.0 > 1.0).map(|x| x.1).collect();
                p.sort_by(f64::total_cmp);
                (10.0 * p[p.len() / 2].log10(), 10.0 * p[p.len() - 1 - p.len() / 100].log10(), e.plots.len())
            })
            .to_vec();
        println!("{mode:?}: near, far, nothing: median {:.0} {:.0} {:.0} dB, loudest {:.0} {:.0} {:.0} dB, plots {} {} {}", got[0].0, got[1].0, got[2].0, got[0].1, got[1].1, got[2].1, got[0].2, got[1].2, got[2].2);
        assert!(got[0].1 > got[1].1 + 4.0 && got[1].1 > got[2].1 + 3.0);
    }
}

/// A beam that looks up has no ground far away, so LPRF needs no notch there and the lock stays.
#[test]
fn lprf_has_no_notch_where_there_is_no_ground() {
    let kind = decradar::ident::TYPES.iter().position(|t| t.name == "737").unwrap();
    let c = |el| Controls { mode: Mode::Lprf, traffic: false, steer: Some((-12.9, el)), bars: 1, ..Default::default() };
    let mut e = Engine::new(c(1.3), 5);
    e.world.targets.clear();
    e.world.spawn(67.0 * NM, (-12.9f64).to_radians(), 32500.0 * FT, 226.0, Turn::Course(225f64.to_radians()), 0.0, kind);
    let (mut held, mut notched) = (0.0, 0.0);
    while e.world.time < 40.0 {
        let t = e.world.time;
        e.step();
        match e.stt {
            Some(s) => {
                held += e.world.time - t;
                notched += if s.notched { e.world.time - t } else { 0.0 };
            }
            None => e.command(Cmd::LockBeam),
        }
    }
    println!("lock {held:.0} s, in the notch {notched:.1} s");
    assert!(held > 34.0 && notched < 0.5);
    // A beam on the ground keeps the notch.
    let mut e = Engine::new(c(-2.0), 5);
    run(&mut e, 2.0);
    let far = |v: &decradar::engine::View| v.notch_gates.iter().map(|g| g.1 - g.0).sum::<usize>() as f64 / v.wave.gates as f64;
    assert!(far(&e.view(0.0)) > 0.6);
}

/// A real radar has only its own modes and its own scan limit. A modern processor adds the other modes.
#[test]
fn real_radars_have_only_their_modes() {
    use decradar::radars::RADARS;
    let c = |id: &str, mode, modern| {
        let i = RADARS.iter().position(|r| r.id == id).unwrap();
        let mut c = Controls { mode, radar: Some(i), modern, antenna: RADARS[i].antenna(), auto_prf: true, mti: true, scan: 180.0, ..Controls::default() };
        c.sar.on = true;
        c.fit()
    };
    let f4 = c("f4", Mode::Mprf, false);
    assert!(f4.mode == Mode::Hprf && f4.allows(Mode::Pulse) && !f4.auto_prf && !f4.mti && !f4.mapping() && f4.scan == 60.0 && !f4.digital());
    let f14 = c("f14", Mode::Lprf, false);
    assert!(f14.mode == Mode::Hprf && !f14.auto_prf && !f14.mapping() && f14.allows(Mode::Pulse) && !f14.allows(Mode::Mprf));
    let f14d = c("f14d", Mode::Lprf, false);
    assert!(f14d.mode == Mode::Mprf && f14d.auto_prf && f14d.mapping() && f14d.digital() && f14d.allows(Mode::Pulse) && f14d.scan == 65.0);
    let ex = c("f15ex", Mode::Lprf, false);
    assert!(ex.antenna.kind == Kind::Array && c("typhoon", Mode::Mprf, false).antenna.turn == 40.0);
    assert!(c("f15", Mode::Mprf, false).antenna.kind == Kind::Flat);
    assert!(ex.mode == Mode::Lprf && ex.mapping() && ex.scan == 60.0 && ex.sar.kind == decradar::sar::Type::Spot);
    let f15 = c("f15", Mode::Pulse, false);
    assert!(f15.mode == Mode::Mprf && f15.auto_prf && !f15.mapping());
    let eu = c("typhoon", Mode::Lprf, false);
    assert!(eu.mode == Mode::Lprf && eu.mapping() && eu.scan == 100.0);
    let new = c("f4", Mode::Mprf, true);
    assert!(new.mode == Mode::Mprf && new.auto_prf && new.mti && new.mapping() && new.scan == 60.0);
    // The antenna of the Phantom cannot look to the side, so it makes no strip map.
    assert!(new.sar.kind == decradar::sar::Type::Spot && new.past_gimbal(1.1, 0.0));
}

/// Each real radar finds and locks a target in each of its modes.
#[test]
fn real_radars_lock_a_target() {
    use decradar::radars::RADARS;
    std::thread::scope(|t| {
        for (i, r) in RADARS.iter().enumerate() {
            for &mode in r.modes {
                t.spawn(move || {
                    let c = Controls { mode, radar: Some(i), antenna: r.antenna(), clutter: true, tilt: 2.5, ..Controls::default() };
                    let hw = c.beams()[0];
                    let mut e = Engine::new(c, 1);
                    e.command(Cmd::Spawn(26_000.0 * 0.3048, 22.0 * 1852.0, 2, Turn::Hot));
                    let (mut held, mut n) = (0, 0);
                    while e.world.time < 45.0 {
                        e.step();
                        if e.stt.is_none() && e.world.time > 14.0 && n < 3 && e.world.time > 14.0 + 6.0 * f64::from(n) {
                            e.command(Cmd::LockBest);
                            n += 1;
                        }
                        held += i32::from(e.world.time > 35.0 && e.stt.is_some_and(|s| s.coast < 0.5));
                    }
                    println!("{} {}: beam {:.2} deg, reach {:.0} nm, {:.0} kW, lock {}", r.name, mode.name(), hw.bw_az.to_degrees(), hw.reach() / 1852.0, hw.peak_w / 1e3, held > 0);
                    assert!(held > 0, "{} {}", r.name, mode.name());
                });
            }
        }
    });
}

/// An array loses gain and gets a wider beam when its beam points away from its axis.
#[test]
fn array_has_scan_loss() {
    let p = Platform::Airborne;
    let a = Antenna { kind: Kind::Array, ..Antenna::of(p) };
    use decradar::world::Hardware;
    let near = |a: f64, b: f64| assert!((a - b).abs() < 0.02, "{a} {b}");
    let hw = Hardware::new(p, &a, false);
    let side = hw.steered(60f64.to_radians(), 0.0);
    near(hw.gain_db - side.gain_db, 4.52);
    near(side.bw_az / hw.bw_az, 2.0);
    near(side.bw_el / hw.bw_el, 1.0);
    near(side.reach() / hw.reach(), 0.6);
    assert!(hw.steered(0.0, 0.0) == hw);
    // An antenna that turns has no loss, and an array is not for a ground mount.
    let flat = Hardware::new(p, &Antenna::of(p), false);
    assert!(flat.steered(1.0, 0.0) == flat);
    assert!(a.fit(Platform::Ground).kind == Kind::Flat);
    let c = Controls { antenna: a, scan: 100.0, ..Default::default() }.fit();
    assert!(c.scan == 60.0 && c.gimbal() == 60.0);
}

/// An array sends beams to its tracks between the beams of the scan: the tracks are newer, and they start earlier.
#[test]
fn array_updates_tracks_between_search_beams() {
    let run = |kind: Kind| {
        let p = Platform::Airborne;
        let c = Controls { mode: Mode::Mprf, antenna: Antenna { kind, ..Antenna::of(p) }, scenario: Scenario::Raid, scan: 60.0, bars: 4, tilt: 0.0, ..Default::default() };
        let r: Vec<(f64, f64, f64, usize)> = std::thread::scope(|q| {
            (0..4u64).map(|seed| q.spawn(move || {
                let mut e = Engine::new(c, seed);
                let (mut age, mut n, mut first, mut beams) = (0.0, 0.0, f64::NAN, 0usize);
                while e.world.time < 30.0 {
                    e.step();
                    let now = e.world.time;
                    let firm: Vec<_> = e.tracks.iter().filter(|t| t.firm()).collect();
                    if first.is_nan() && !firm.is_empty() {
                        first = now;
                    }
                    if now > 12.0 {
                        age += firm.iter().map(|t| now - t.last).sum::<f64>();
                        n += firm.len() as f64;
                        beams += usize::from(e.view(0.0).visit);
                    }
                }
                // A track must be an aircraft.
                let real = e.tracks.iter().filter(|t| t.firm()).filter(|t| e.world.targets.iter().any(|x| (x.pos[0] - t.pos[0]).hypot(x.pos[1] - t.pos[1]) < 3000.0)).count();
                let all = e.tracks.iter().filter(|t| t.firm()).count();
                assert!(all - real <= 1, "{kind:?} seed {seed}: {all} tracks, {real} real");
                (age / n, first, e.view(0.0).frame_s, beams)
            })).collect::<Vec<_>>().into_iter().map(|h| h.join().unwrap()).collect()
        });
        let k = r.len() as f64;
        let mean = (r.iter().map(|x| x.0).sum::<f64>() / k, r.iter().map(|x| x.1).sum::<f64>() / k, r.iter().map(|x| x.2).sum::<f64>() / k, r.iter().map(|x| x.3).sum::<usize>());
        println!("{kind:?}: mean track age {:.2} s, first track at {:.1} s, frame {:.1} s, {} track beams", mean.0, mean.1, mean.2, mean.3);
        mean
    };
    let (flat, array) = (run(Kind::Flat), run(Kind::Array));
    assert!(flat.3 == 0 && array.3 > 50);
    assert!(array.0 < 0.8 && array.0 < 0.5 * flat.0, "age {array:?} {flat:?}");
    assert!(array.1 < flat.1, "first {array:?} {flat:?}");
}

/// NCTR in the scan: an array finds the types of its tracks with no lock, and none is wrong.
#[test]
fn array_finds_types_in_the_scan() {
    let p = Platform::Airborne;
    std::thread::scope(|q| {
        for (mode, seed) in [(Mode::Mprf, 0u64), (Mode::Mprf, 1), (Mode::Hprf, 0), (Mode::Lprf, 0)] {
            q.spawn(move || {
                let c = Controls { mode, antenna: Antenna { kind: Kind::Array, ..Antenna::of(p) }, scenario: Scenario::Raid, bars: 4, nctr: true, ..Default::default() };
                let mut e = Engine::new(c, seed);
                while e.world.time < 45.0 {
                    e.step();
                }
                let (mut ok, mut wrong) = (0, 0);
                for t in e.tracks.iter().filter(|t| t.firm()) {
                    let far = |x: &&decradar::world::Target| (x.pos[0] - t.pos[0]).hypot(x.pos[1] - t.pos[1]);
                    let x = e.world.targets.iter().min_by(|a, b| far(a).total_cmp(&far(b))).unwrap();
                    match t.kind {
                        Some((n, _)) if n == decradar::ident::TYPES[x.kind].name => ok += 1,
                        Some(_) => wrong += 1,
                        None => {}
                    }
                }
                println!("{mode:?} seed {seed}: {ok} types, {wrong} wrong");
                assert!(ok >= 5 && wrong == 0, "{mode:?} {seed}: {ok} {wrong}");
            });
        }
    });
    // Only an array has this switch.
    assert!(!Controls { nctr: true, ..Default::default() }.fit().nctr);
}

/// A lock with an array does not stop the scan: the lock stays, and the other tracks stay new.
#[test]
fn array_scans_during_a_lock() {
    let p = Platform::Airborne;
    std::thread::scope(|q| {
        for (kind, mode) in [(Kind::Array, Mode::Mprf), (Kind::Array, Mode::Hprf), (Kind::Array, Mode::Lprf), (Kind::Flat, Mode::Mprf)] {
            q.spawn(move || {
                let c = Controls { mode, antenna: Antenna { kind, ..Antenna::of(p) }, scenario: Scenario::Raid, bars: 2, ..Default::default() };
                let mut e = Engine::new(c, 1);
                while e.world.time < 12.0 {
                    e.step();
                }
                e.command(Cmd::LockBest);
                let (mut shared, mut all, mut worst) = (0, 0, 0f64);
                while e.world.time < 45.0 && e.stt.is_some() {
                    e.step();
                    if e.world.time > 20.0 {
                        shared += usize::from(e.shares());
                        all += 1;
                        if let Some(s) = e.stt && let Some(t) = e.nearest(&s) {
                            worst = worst.max((s.range - e.world.look(t).range).abs());
                        }
                    }
                }
                let now = e.world.time;
                let fresh = e.tracks.iter().filter(|t| t.firm() && now - t.last < 12.0).count();
                println!("{kind:?} {mode:?}: lock {}, worst range {worst:.0} m, scan in {shared} of {all} CPIs, {fresh} new tracks", e.stt.is_some());
                assert!(e.stt.is_some() && worst < 150.0, "{kind:?} {mode:?}");
                if kind == Kind::Array {
                    assert!(shared * 3 > all && fresh >= 4, "{mode:?}: {shared} of {all}, {fresh} tracks");
                } else {
                    assert!(shared == 0 && fresh <= 1, "{fresh}");
                }
            });
        }
    });
}

/// The beam of an array jumps to the tracks, but its heavy plate does not.
#[test]
fn array_plate_turns_slowly() {
    let i = decradar::radars::RADARS.iter().position(|r| r.id == "typhoon").unwrap();
    std::thread::scope(|q| {
        for (scan, lock) in [(60.0, false), (100.0, false), (60.0, true)] {
            q.spawn(move || {
                let c = Controls { mode: Mode::Mprf, radar: Some(i), antenna: decradar::radars::RADARS[i].antenna(), scenario: Scenario::Raid, bars: 2, scan, ..Default::default() };
                let mut e = Engine::new(c, 1);
                let (mut fast, mut visits, mut low, mut high, mut beam) = (0f64, 0, 0f64, 0f64, 0f64);
                let mut old = (e.world.time, 0.0);
                while e.world.time < 40.0 {
                    if lock && e.stt.is_none() && e.world.time > 12.0 {
                        e.command(Cmd::LockBest);
                    }
                    e.step();
                    let v = e.view(0.0);
                    let dt = v.time - old.0;
                    if dt > 0.0 {
                        fast = fast.max((v.plate - old.1).abs() / dt);
                    }
                    old = (v.time, v.plate);
                    visits += usize::from(v.visit);
                    (low, high) = (low.min(v.plate.to_degrees()), high.max(v.plate.to_degrees()));
                    beam = beam.max((v.az - v.plate).abs().to_degrees());
                }
                println!("scan {scan} lock {lock}: plate {low:.1} to {high:.1} deg, {:.0} deg/s at most, beam {beam:.0} deg from the plate, {visits} track beams", fast.to_degrees());
                assert!(fast.to_degrees() < 60.5 && visits > 50);
                if lock {
                    let s = e.stt.expect("lock");
                    assert!((e.view(0.0).plate - s.az.clamp(-0.698, 0.698)).abs() < 0.02);
                } else if scan < 61.0 {
                    assert!(low == 0.0 && high == 0.0);
                } else {
                    assert!(low < -35.0 && high > 35.0 && beam < 70.0);
                }
            });
        }
    });
}

/// MPRF: an aircraft past the edge of the scope does not make a track at a wrong range.
#[test]
fn mprf_makes_no_track_of_an_aircraft_past_the_scope() {
    std::thread::scope(|q| {
        for (scale, far) in [(80.0, 86.0), (80.0, 95.0), (40.0, 62.0), (20.0, 50.0)] {
            for seed in 0..2u64 {
                q.spawn(move || {
                    let i = decradar::radars::RADARS.iter().position(|r| r.id == "f15ex").unwrap();
                    let c = Controls { mode: Mode::Mprf, radar: Some(i), antenna: decradar::radars::RADARS[i].antenna(), scenario: Scenario::Pair, bars: 2, scale, traffic: false, ..Default::default() };
                    let mut e = Engine::new(c, seed);
                    e.world.targets.clear();
                    for k in 0..6 {
                        // The fast ones come nearer by 5 nautical miles at most in this time.
                        e.world.spawn((far + 0.7 * k as f64) * NM, (-40.0 + 15.0 * k as f64).to_radians(), 30_000.0 * FT, 450.0 * decradar::world::KT, [Turn::Hot, Turn::Cold][k % 2], 0.0, 9);
                    }
                    let mut most = 0;
                    while e.world.time < 18.0 {
                        e.step();
                        most = most.max(e.tracks.iter().filter(|t| t.firm()).count());
                    }
                    println!("scale {scale} aircraft at {far} seed {seed}: {most} false tracks");
                    assert!(most == 0, "{scale} {far} {seed}: {most}");
                });
            }
        }
    });
}

/// A selected track has no lock: the scan continues, and an array finds its type.
#[test]
fn select_shows_the_type_with_no_lock() {
    let p = Platform::Airborne;
    std::thread::scope(|q| {
        for (kind, seed) in [(Kind::Array, 0u64), (Kind::Array, 1), (Kind::Flat, 0)] {
            q.spawn(move || {
                let c = Controls { mode: Mode::Mprf, antenna: Antenna { kind, ..Antenna::of(p) }, scenario: Scenario::Raid, bars: 2, traffic: false, ..Default::default() };
                let mut e = Engine::new(c, seed);
                while e.world.time < 22.0 {
                    e.step();
                }
                let t = e.tracks.iter().find(|t| t.firm()).expect("track").clone();
                let l = e.world.look_at(t.pos, t.vel);
                e.command(Cmd::Select(l.az, l.range));
                while e.world.time < 34.0 {
                    e.step();
                    assert!(e.stt.is_none());
                }
                let v = e.view(0.0);
                let now = e.world.time;
                let fresh = e.tracks.iter().filter(|t| t.firm() && now - t.last < 12.0).count();
                let id = v.id.as_ref().and_then(|i| i.name());
                println!("{kind:?} {seed}: selected {:?}, type {id:?}, {fresh} new tracks", v.picked);
                assert!(v.picked == Some(t.id) && fresh >= 4);
                assert!(id.is_some() == (kind == Kind::Array));
                // The first Esc ends the selection, because there is no lock.
                e.command(Cmd::Unlock);
                assert!(e.view(0.0).picked.is_none() && e.view(0.0).id.is_none());
                e.command(Cmd::Select(0.0, 300.0 * NM));
                assert!(e.view(0.0).picked.is_none());
            });
        }
    });
}

/// The beam goes to and fro from the top bar to the bottom bar. Then it goes up to the top left.
#[test]
fn scan_goes_from_the_top_left() {
    for p in [Platform::Airborne, Platform::Ground] {
        let c = Controls { mode: Mode::Mprf, platform: p, antenna: Antenna::of(p), scan: 20.0, bars: 4, tilt: 6.0, traffic: false, ..Default::default() };
        let mut e = Engine::new(c, 1);
        // Each bar with the azimuth at its start and at its end.
        let mut bars: Vec<(usize, f64, f64)> = vec![];
        while bars.len() < 10 && e.world.time < 60.0 {
            let v = e.view(0.0);
            let az = v.az.to_degrees();
            match bars.last_mut() {
                Some(b) if b.0 == v.bar => b.2 = az,
                _ => bars.push((v.bar, az, az)),
            }
            // From two bars to four: the scan must find its order again.
            if bars.len() == 6 && e.ctl.bars == 4 {
                e.control(Controls { bars: 2, ..e.ctl });
            } else if bars.len() == 8 && e.ctl.bars == 2 {
                e.control(Controls { bars: 4, ..e.ctl });
            }
            e.step();
        }
        println!("{p:?} {bars:.0?}");
        assert_eq!(bars[..5].iter().map(|b| b.0).collect::<Vec<_>>(), [3, 2, 1, 0, 3], "{p:?}");
        for (k, b) in bars[1..5].iter().enumerate() {
            let right = k % 2 == 1;
            assert!((b.1 < -15.0) == right && (b.2 > 15.0) == right, "{p:?} {b:?}");
        }
        // The last complete bar has the correct direction again.
        let b = bars[bars.len() - 2];
        assert!((b.2 > 15.0) == (e.ctl.bars - 1 - b.0).is_multiple_of(2), "{p:?} {b:?}");
    }
}

/// MTI in a lock changes the PRF only when the target is blind, so the tone is steady, and the echo does not go on and off.
#[test]
fn mti_lock_is_steady() {
    let p = Platform::Ground;
    let c = Controls { mode: Mode::Pulse, platform: p, antenna: Antenna::of(p), mti: true, scan: 20.0, bars: 1, tilt: 5.0, scale: 40.0, traffic: false, ..Default::default() };
    let mut e = Engine::new(c, 2);
    e.world.targets.truncate(1);
    let t = &mut e.world.targets[0];
    let k = 14.0 * NM / t.pos[0].hypot(t.pos[1]);
    t.pos = [t.pos[0] * k, t.pos[1] * k, 8000.0 * FT];
    run(&mut e, 5.0);
    let l = e.world.look(&e.world.targets[0]);
    e.command(Cmd::Lock(l.az, l.range));
    run(&mut e, 5.0);
    let (mut prf, mut dark, mut all, mut coast) = (vec![], 0, 0, 0.0f64);
    let end = e.world.time + 10.0;
    while e.world.time < end {
        e.step();
        let s = e.stt.expect("no lock");
        let hz = e.echo.as_ref().expect("no sound").prf.round();
        if prf.last() != Some(&hz) {
            prf.push(hz);
        }
        let row = &e.rows.back().unwrap().range;
        let g = (s.range / (40.0 * NM) * row.len() as f64) as usize;
        let top = row[g.saturating_sub(4)..(g + 5).min(row.len())].iter().copied().fold(0.0, f32::max);
        (dark, all, coast) = (dark + usize::from(top < 6.0), all + 1, coast.max(s.coast));
    }
    println!("PRFs {prf:?}, dark rows {dark} of {all}, longest coast {coast:.2} s");
    assert!(prf.len() < 5 && dark * 20 < all && coast < 0.4);
}

/// Auto PRF uses Pulse mode while the target flies across the beam, because it has the Doppler of
/// the ground then. After that, it goes back to a Doppler mode.
#[test]
fn auto_prf_uses_pulse_in_the_notch() {
    use decradar::world::Turn;
    std::thread::scope(|s| {
        for (p, alt, tilt) in [(Platform::Airborne, 20000.0, 0.0), (Platform::Airborne, 9000.0, -7.5), (Platform::Ground, 9000.0, 5.6)] {
            s.spawn(move || {
                let c = Controls { mode: Mode::Mprf, platform: p, antenna: Antenna::of(p), auto_prf: true, scan: 20.0, bars: 1, scale: 40.0, traffic: false, tilt, ..Default::default() };
                let mut e = Engine::new(c, 1);
                e.world.targets.truncate(1);
                let t = &mut e.world.targets[0];
                let k = 15.0 * NM / t.pos[0].hypot(t.pos[1]);
                t.pos = [t.pos[0] * k, t.pos[1] * k, alt * FT];
                run(&mut e, 6.0);
                let l = e.world.look(&e.world.targets[0]);
                e.command(Cmd::Lock(l.az, l.range));
                run(&mut e, 6.0);
                let mut coast = 0.0f64;
                let mut fly = |e: &mut Engine, turn, secs| {
                    e.command(Cmd::Turn(turn));
                    let end = e.world.time + secs;
                    let mut modes = vec![];
                    while e.world.time < end {
                        e.step();
                        coast = coast.max(e.stt.unwrap_or_else(|| panic!("{p:?} {alt}: lock lost in {:?}", e.mode())).coast);
                        if modes.last() != Some(&e.mode()) {
                            modes.push(e.mode());
                        }
                    }
                    modes
                };
                let a = fly(&mut e, Turn::Beam, 14.0);
                let b = fly(&mut e, Turn::Hot, 14.0);
                let miss = (e.stt.unwrap().range - e.world.look(&e.world.targets[0]).range).abs();
                println!("{p:?} {alt} ft: {a:?} then {b:?}, longest coast {coast:.2} s, range error {miss:.0} m");
                assert!(a.contains(&Mode::Pulse) && b.last() != Some(&Mode::Pulse) && coast < 0.8 && miss < 300.0);
            });
        }
    });
}

/// A locked military aircraft does what the switch says. A civil aircraft flies on.
#[test]
fn a_locked_target_reacts() {
    use decradar::world::React;
    let cases = [(React::On, None, 0.0..20.0), (React::Away, None, 150.0..181.0), (React::Beam, None, 70.0..110.0), (React::Away, Some(8), 0.0..20.0)];
    std::thread::scope(|s| {
        for (react, kind, good) in cases {
            s.spawn(move || {
                let mut e = Engine::new(Controls { mode: Mode::Mprf, react, ..Default::default() }, 3);
                if let Some(k) = kind {
                    e.world.targets.iter_mut().for_each(|t| t.kind = k);
                }
                run(&mut e, 14.0);
                e.command(Cmd::LockBest);
                let (mut most, mut locked) = (0f64, false);
                let end = e.world.time + 40.0;
                while e.world.time < end {
                    e.step();
                    if let Some(t) = e.stt.filter(|s| s.locked()).and_then(|s| e.nearest(&s)) {
                        locked = true;
                        most = most.max(e.world.look(t).aspect.to_degrees());
                    }
                }
                println!("{react:?} {kind:?}: largest aspect {most:.0} deg");
                assert!(locked && good.contains(&most), "{react:?} {kind:?}: {most:.0} degrees");
            });
        }
    });
}

/// An array with a selected track: the Doppler displays and the sound come only from the beams to that
/// track. The scan continues, and the other tracks stay.
#[test]
fn array_shows_only_the_selected_track() {
    let p = Platform::Airborne;
    let c = Controls { mode: Mode::Mprf, antenna: Antenna { kind: Kind::Array, ..Antenna::of(p) }, scenario: Scenario::Raid, scan: 60.0, bars: 4, ..Default::default() }.fit();
    let run = |select: bool| {
        let mut e = Engine::new(c, 1);
        while e.world.time < 15.0 {
            e.step();
        }
        let firm = e.tracks.iter().filter(|t| t.firm()).count();
        assert!(firm >= 3, "{firm} tracks");
        if select {
            let t = e.tracks.iter().find(|t| t.firm()).unwrap();
            let d: [f64; 3] = std::array::from_fn(|k| t.pos[k] - e.world.own[k]);
            e.command(Cmd::Select(d[0].atan2(d[1]), d[0].hypot(d[1]).hypot(d[2])));
        }
        let (mut maps, mut last, mut quiet, mut steps) = (0usize, std::ptr::null(), 0usize, 0usize);
        while e.world.time < 23.0 {
            e.step();
            if e.world.time < 17.0 {
                continue;
            }
            let rd = e.view(0.0).rd.map_or(std::ptr::null(), |m| std::sync::Arc::as_ptr(&m));
            maps += usize::from(rd != last);
            last = rd;
            steps += 1;
            quiet += usize::from(e.echo.as_ref().is_none_or(|x| x.iq.iter().all(|v| v.norm_sqr() == 0.0)));
        }
        let tracks = e.tracks.iter().filter(|t| t.firm()).count();
        println!("select {select}: {maps} maps, {quiet} of {steps} steps with no sound, {tracks} tracks, picked {:?}", e.view(0.0).picked);
        (maps as f64, quiet as f64 / steps as f64, tracks, e.view(0.0).picked.is_some())
    };
    let (all, one) = (run(false), run(true));
    assert!(one.3 && !all.3);
    // Some beams go to the selected track each second, and they are a small part of all beams.
    assert!(one.0 > 12.0 && one.0 < 0.5 * all.0, "{} {}", one.0, all.0);
    assert!(one.1 > 0.4 && one.1 < 0.97 && all.1 < 0.1, "{} {}", one.1, all.1);
    assert!(one.2 + 1 >= all.2, "{} {}", one.2, all.2);
}

/// In a lock, the track of the locked target stays on the target: the lock moves it.
#[test]
fn lock_moves_its_track() {
    for mode in [Mode::Pulse, Mode::Mprf] {
        let c = Controls { mode, scenario: Scenario::Beam, ..Default::default() }.fit();
        let mut e = Engine::new(c, 1);
        while e.world.time < 14.0 {
            e.step();
        }
        e.command(Cmd::LockBest);
        let mut worst = 0f64;
        while e.world.time < 44.0 {
            e.step();
            let Some(s) = e.stt.filter(|s| s.locked() && s.coast < 0.3 && !s.memory) else { continue };
            if e.world.time < 24.0 {
                continue;
            }
            let at = e.world.place(s.range, s.az, s.el);
            let near = e.tracks.iter().map(|t| {
                let dt = e.world.time - t.last;
                (0..3).map(|k| (t.pos[k] + t.vel[k] * dt - at[k]).powi(2)).sum::<f64>().sqrt()
            }).fold(f64::INFINITY, f64::min);
            worst = worst.max(near);
        }
        println!("{mode:?}: lock {}, the track is at most {worst:.0} m from the lock", e.stt.is_some());
        assert!(e.stt.is_some() && worst < 300.0, "{mode:?} {worst}");
    }
}

/// A selected track of an array at long range: some beams to it get no echo. The ISAR angle must
/// continue through these short times, and not start again from zero.
#[test]
fn selected_far_track_keeps_its_isar_angle() {
    let p = Platform::Airborne;
    let c = Controls { mode: Mode::Mprf, antenna: Antenna { kind: Kind::Array, ..Antenna::of(p) }, scan: 60.0, bars: 2, scale: 80.0, traffic: false, ..Default::default() }.fit();
    let mut e = Engine::new(c, 1);
    e.world.targets.clear();
    let kind = decradar::ident::find("757").unwrap();
    e.world.spawn(68.0 * NM, 0.5, 9450.0, 460.0 * decradar::world::KT, Turn::Course(-2.0), 0.0, kind);
    while e.world.time < 20.0 {
        e.step();
    }
    let t = e.tracks.iter().find(|t| t.firm()).expect("a track");
    let d: [f64; 3] = std::array::from_fn(|k| t.pos[k] - e.world.own[k]);
    e.command(Cmd::Select(d[0].atan2(d[1]), d[0].hypot(d[1]).hypot(d[2])));
    let (mut most, mut falls) = (0f64, 0);
    while e.world.time < 55.0 {
        e.step();
        if let Some(id) = e.view(0.0).id {
            falls += usize::from(id.turned < most - 0.05);
            most = most.max(id.turned);
        }
    }
    println!("{most:.2} degrees, {falls} results below the largest angle");
    assert!(most > 0.3 && falls == 0, "{most} {falls}");
}

/// A beam that looks up has no ground in it. An aircraft that flies across the line of sight has the
/// Doppler of the ground, but the lock must stay on its clear echo and not go to the memory.
#[test]
fn look_up_lock_needs_no_notch() {
    let p = Platform::Airborne;
    let c = Controls { mode: Mode::Mprf, antenna: Antenna { kind: Kind::Array, ..Antenna::of(p) }, scale: 80.0, alt: 12500.0, speed: 650.0, scan: 20.0, bars: 2, tilt: 3.0, traffic: false, ..Default::default() }.fit();
    let mut e = Engine::new(c, 2);
    e.world.targets.clear();
    let kind = decradar::ident::find("757").unwrap();
    e.world.spawn(46.0 * NM, -0.12, 30000.0 * FT, 460.0 * decradar::world::KT, Turn::Hot, 0.0, kind);
    run(&mut e, 12.0);
    e.command(Cmd::LockBest);
    run(&mut e, 5.0);
    assert!(e.stt.is_some_and(|s| s.locked()), "a lock");
    // The target turns across the line of sight.
    e.world.targets[0].turn = Turn::Beam;
    run(&mut e, 70.0);
    let l = e.world.look(&e.world.targets[0]);
    println!("el {:.1} deg, closure {:.0} kt of {:.0} kt own speed", l.el.to_degrees(), l.closure / decradar::world::KT, e.world.own_speed / decradar::world::KT);
    let (mut steps, mut memory, mut lost) = (0, 0, 0);
    let end = e.world.time + 20.0;
    while e.world.time < end {
        e.step();
        steps += 1;
        match e.stt {
            Some(s) => memory += usize::from(s.memory || s.coast > 0.3),
            None => lost += 1,
        }
    }
    println!("{memory} of {steps} steps in memory, {lost} with no lock");
    assert!(lost == 0 && memory * 20 < steps, "{memory} {lost} {steps}");
}

/// The type label of a track is the latest result: a lock replaces a wrong label from the scan.
#[test]
fn lock_replaces_a_wrong_type_label() {
    let mut e = Engine::new(Controls { mode: Mode::Mprf, scenario: Scenario::Beam, ..Default::default() }.fit(), 1);
    run(&mut e, 14.0);
    for t in &mut e.tracks {
        t.kind = Some(("wrong", 0.9));
    }
    e.command(Cmd::LockBest);
    run(&mut e, 20.0);
    let name = e.view(0.0).id.and_then(|i| i.name()).expect("a type from the lock");
    let labels: Vec<_> = e.tracks.iter().filter_map(|t| t.kind.map(|k| k.0)).collect();
    println!("lock: {name}, labels: {labels:?}");
    assert!(labels.contains(&name) && !labels.contains(&"wrong"), "{name} {labels:?}");
}
