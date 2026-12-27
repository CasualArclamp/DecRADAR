//! The simulator thread: it runs the engine in real time and gives snapshots to the window.

use crate::audio::{Output, Queue};
use crate::engine::{Cmd, Controls, Engine, VIDEO_AZ, VIDEO_R, View, WfRow};
use crate::sound::Synth;
use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// Levels of the sounds, 0 to 1.
#[derive(Clone, Copy, PartialEq, Debug)]
#[derive(serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct Mix {
    pub echo: f32,
    pub tone: f32,
    pub motor: f32,
    /// Master volume, 0 to 1.
    pub volume: f32,
    pub mute: bool,
}

impl Default for Mix {
    fn default() -> Self {
        Self { echo: 0.6, tone: 0.25, motor: 0.4, volume: 1.0, mute: false }
    }
}

impl Mix {
    /// Gain of the master volume. The square gives an even change to the ear.
    pub fn gain(&self) -> f32 {
        if self.mute { 0.0 } else { self.volume * self.volume }
    }
    /// The three sounds together, before the master volume.
    pub fn blend(&self, s: [f32; 3]) -> f32 {
        (s[0] * self.echo + s[1] * self.tone + s[2] * self.motor).clamp(-0.95, 0.95)
    }
}

pub struct Shared {
    pub controls: Mutex<Controls>,
    pub mix: Mutex<Mix>,
    pub cmds: Mutex<Vec<Cmd>>,
    pub view: Mutex<Option<View>>,
    pub video: Mutex<Vec<f32>>,
    pub rows: Mutex<VecDeque<WfRow>>,
    /// Parts of the ground map.
    pub sar: Mutex<Vec<crate::sar::Out>>,
    pub audio_error: Mutex<Option<String>>,
    pub quit: AtomicBool,
}

impl Shared {
    pub fn new(c: Controls, mix: Mix) -> Arc<Self> {
        Arc::new(Self {
            controls: Mutex::new(c),
            mix: Mutex::new(mix),
            cmds: Mutex::default(),
            view: Mutex::default(),
            video: Mutex::new(vec![0.0; VIDEO_AZ * VIDEO_R]),
            rows: Mutex::default(),
            sar: Mutex::default(),
            audio_error: Mutex::default(),
            quit: AtomicBool::new(false),
        })
    }
}

pub fn run(sh: Arc<Shared>, seed: u64) {
    let queue = Arc::new(Queue::default());
    let out = match Output::start(queue.clone()) {
        Ok(o) => Some(o),
        Err(e) => {
            *sh.audio_error.lock().unwrap() = Some(e);
            None
        }
    };
    let rate = f64::from(out.as_ref().map_or(48_000, |o| o.rate));
    let mut synth = Synth::new(rate);
    let mut e = Engine::new(*sh.controls.lock().unwrap(), seed);
    let mut buf = vec![];
    let (mut clock, mut load) = (Instant::now(), 0f32);
    let (mut taken, mut moved) = (0, Instant::now());
    let mut published = Instant::now() - Duration::from_secs(1);
    let mut gain = 0f32;
    // Simulated time that runs in front of the clock.
    let mut ahead = 0f64;
    while !sh.quit.load(Ordering::Relaxed) {
        let c = *sh.controls.lock().unwrap();
        if c != e.ctl {
            e.control(c);
        }
        for c in std::mem::take(&mut *sh.cmds.lock().unwrap()) {
            e.command(c);
        }
        let now = Instant::now();
        ahead = (ahead - now.duration_since(clock).as_secs_f64()).max(-0.1);
        clock = now;
        // Use the sound card as the clock while it takes samples.
        let t = queue.taken.load(Ordering::Relaxed);
        if t != taken {
            taken = t;
            moved = now;
        }
        let live = out.is_some() && now.duration_since(moved).as_millis() < 500;
        let full = if live { queue.samples.lock().unwrap().len() as f64 > 0.09 * rate } else { ahead > 0.02 };
        if c.paused || full {
            std::thread::sleep(Duration::from_millis(3));
            if !c.paused {
                continue;
            }
        } else {
            let t0 = e.world.time;
            e.step();
            let dt = e.world.time - t0;
            ahead += dt;
            load += 0.05 * ((now.elapsed().as_secs_f64() / dt) as f32 - load);
            buf.clear();
            if let (Some(x), Some(t)) = (&e.echo, &e.tone) {
                synth.render(x, t, &e.clicks, &mut buf);
            }
            let mix = *sh.mix.lock().unwrap();
            if live || (out.is_some() && t0 < 1.0) {
                let mut q = queue.samples.lock().unwrap();
                // The gain moves slowly (5 ms), so that the slider and Mute make no clicks.
                let k = 1.0 - (-1.0 / (0.005 * rate as f32)).exp();
                q.extend(buf.iter().map(|s| {
                    gain += k * (mix.gain() - gain);
                    mix.blend(*s) * gain
                }));
                let extra = q.len().saturating_sub(rate as usize / 2);
                q.drain(..extra);
            }
            let mut rows = sh.rows.lock().unwrap();
            rows.extend(e.rows.drain(..));
            let extra = rows.len().saturating_sub(1200);
            rows.drain(..extra);
            sh.sar.lock().unwrap().append(&mut e.sar.out);
        }
        if published.elapsed().as_millis() >= 14 {
            published = Instant::now();
            *sh.view.lock().unwrap() = Some(e.view(load));
            sh.video.lock().unwrap().copy_from_slice(&e.video);
        }
    }
}
