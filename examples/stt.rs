//! Long locks with several seeds: lock time and largest errors. stt MODE air|ground
use decradar::{engine::*, wave::Mode, world::*};
fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let mode = [Mode::Pulse, Mode::Hprf, Mode::Mprf, Mode::Lprf][a[0].parse::<usize>().unwrap()];
    let ground = a[1] == "ground";
    let mut held = 0;
    for seed in 0..12 {
        let c = Controls { mode, platform: if ground { Platform::Ground } else { Platform::Airborne }, scan: 30.0, bars: 1, tilt: if ground { 3.0 } else { 0.5 }, ..Default::default() };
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
