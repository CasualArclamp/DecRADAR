//! Long locks with several seeds: lock time and largest errors. stt MODE air|ground [BAND METRES]
use decradar::{engine::*, wave::Mode, world::*};
fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    // 4: Auto PRF, with MPRF for the search.
    let mode = [Mode::Pulse, Mode::Hprf, Mode::Mprf, Mode::Lprf, Mode::Mprf][a[0].parse::<usize>().unwrap()];
    let ground = a[1] == "ground";
    let mut held = 0;
    let band = |b: &str| Band::ALL.iter().find(|x| x.1 == b).unwrap().0;
    for seed in 0..12 {
        let platform = if ground { Platform::Ground } else { Platform::Airborne };
        let mut antenna = Antenna::of(platform);
        if let (Some(b), Some(d)) = (a.get(2), a.get(3)) {
            antenna = Antenna::new(platform, band(b), d.parse().unwrap());
        }
        // Two more arguments: band and metres of an own track antenna.
        let track = a.get(4).zip(a.get(5)).map(|(b, d)| Antenna::new(platform, band(b), d.parse().unwrap()));
        let c = Controls { auto_prf: a[0] == "4", mode, platform, antenna, track, drive: decradar::servo::Drive::of(track.map_or(0.0, |t| t.size).max(antenna.size)), scan: 30.0, bars: 1, tilt: if ground { 3.0 } else { 0.5 }, ..Default::default() };
        let mut e = Engine::new(c, seed);
        while e.world.time < 10.0 { e.step(); }
        let l = e.world.look(&e.world.targets[0]);
        e.stt = None;
        e.command(Cmd::Lock(l.az, l.range));
        let t0 = e.world.time;
        let (mut worst, mut az) = (0f64, 0f64);
        while e.world.time < t0 + 40.0 && e.stt.is_some() {
            e.step();
            if let (Some(s), true) = (e.stt, e.world.time > t0 + 5.0) && let Some(t) = e.nearest(&s) {
                let l = e.world.look(t);
                worst = worst.max((s.range - l.range).abs());
                az = az.max((s.az - l.az).abs());
            }
        }
        let on = e.stt.and_then(|s| e.nearest(&s).map(|t| t.id));
        held += u32::from(on.is_some());
        println!("{mode:?} {} seed {seed}: {:.0} s, target {on:?}, worst range {worst:.0} m az {:.2} deg", a[1], e.world.time - t0, az.to_degrees());
    }
    println!("{mode:?} {}: held {held} of 12", a[1]);
}
