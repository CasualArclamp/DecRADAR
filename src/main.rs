//! DecRADAR: a radar search and track simulator. With no arguments it opens the window.
//! `--render OUT.wav` writes the sound with no window.
#![cfg_attr(all(windows, not(debug_assertions)), windows_subsystem = "windows")]

use decradar::engine::{Cmd, Engine};
use decradar::gui::{self, Options};
use decradar::sound::Synth;
use decradar::wave::Mode;
use decradar::world::{Platform, Scenario};

const HELP: &str = "\
DecRADAR - radar search and track simulator

  decradar                         open the window
  decradar --render OUT.wav        write the sound to a file, no window

Options:
  --mode M           pulse | hprf | mprf | lprf (default mprf)
  --ground           ground radar with the stepper-driven dish
  --scenario N       1 pair, 2 low intruder, 3 beam turns, 4 tail chase, 5 raid
  --scale N          range scale: 20, 40, 80 or 160 nm
  --scan N           half of the scan width in degrees; 180 is a full turn
  --tilt N           antenna elevation in degrees
  --velocity         HPRF velocity search
  --truth            show the true target positions
  --lock N           lock the best track after N seconds
  --mute             no sound
  --seed N           start value of the noise
  --secs N           length of the file for --render (default 30)
  --volume N         master volume, 0 to 100 (default 100)
  --echo N, --tone N, --motor N    sound levels, 0 to 1
  --shot FILE.png    save a picture after --after seconds, then exit
  --size WxH         window size
";

struct Args {
    opt: Options,
    render: Option<String>,
    secs: f64,
    help: bool,
}

fn parse() -> Result<Args, String> {
    let mut a = Args { opt: Options { seed: 1, after: 10.0, ..Default::default() }, render: None, secs: 30.0, help: false };
    let mut it = std::env::args().skip(1);
    let c = &mut a.opt.controls;
    let mut tilt = None;
    while let Some(arg) = it.next() {
        let mut val = || it.next().ok_or(format!("{arg} needs a value"));
        fn num<T: std::str::FromStr>(s: String) -> Result<T, String> {
            s.parse().map_err(|_| format!("'{s}' is not a correct number"))
        }
        match arg.as_str() {
            "--render" => a.render = Some(val()?),
            "--mode" => {
                c.mode = match val()?.as_str() {
                    "pulse" => Mode::Pulse,
                    "hprf" => Mode::Hprf,
                    "mprf" => Mode::Mprf,
                    "lprf" => Mode::Lprf,
                    o => return Err(format!("unknown mode '{o}'")),
                }
            }
            "--ground" => {
                c.platform = Platform::Ground;
                (c.scan, c.bars, c.tilt) = (180.0, 1, 3.0);
            }
            "--scenario" => {
                let n: usize = num(val()?)?;
                c.scenario = Scenario::ALL.get(n.wrapping_sub(1)).ok_or("--scenario needs 1 to 5")?.0;
            }
            "--scale" => c.scale = num::<f64>(val()?)?.clamp(20.0, 160.0),
            "--scan" => c.scan = num::<f64>(val()?)?.clamp(5.0, 180.0),
            "--tilt" => tilt = Some(num(val()?)?),
            "--velocity" => c.velocity = true,
            "--truth" => a.opt.truth = true,
            "--lock" => a.opt.lock = Some(num(val()?)?),
            "--mute" => a.opt.mix.mute = true,
            "--seed" => a.opt.seed = num(val()?)?,
            "--secs" => a.secs = num(val()?)?,
            "--volume" => a.opt.mix.volume = num::<f32>(val()?)?.clamp(0.0, 100.0) / 100.0,
            "--echo" => a.opt.mix.echo = num(val()?)?,
            "--tone" => a.opt.mix.tone = num(val()?)?,
            "--motor" => a.opt.mix.motor = num(val()?)?,
            "--shot" => a.opt.shot = Some(val()?.into()),
            "--after" => a.opt.after = num(val()?)?,
            "--size" => {
                let s = val()?;
                let (w, h) = s.split_once('x').ok_or("--size needs WxH")?;
                a.opt.size = Some([num(w.into())?, num(h.into())?]);
            }
            "-h" | "--help" => a.help = true,
            o => return Err(format!("unknown option '{o}' (--help shows the options)")),
        }
    }
    if let Some(t) = tilt {
        c.tilt = t;
    }
    Ok(a)
}

fn render(path: &str, a: &Args) -> Result<(), String> {
    let spec = hound::WavSpec { channels: 1, sample_rate: 48_000, bits_per_sample: 16, sample_format: hound::SampleFormat::Int };
    let mut w = hound::WavWriter::create(path, spec).map_err(|e| e.to_string())?;
    let mut e = Engine::new(a.opt.controls, a.opt.seed);
    let mut s = Synth::new(48_000.0);
    let mut buf = vec![];
    let mut locked = false;
    while e.world.time < a.secs {
        if let Some(t) = a.opt.lock
            && !locked
            && e.world.time > f64::from(t)
        {
            e.command(Cmd::LockBest);
            locked = true;
        }
        e.step();
        buf.clear();
        if let (Some(x), Some(t)) = (&e.echo, &e.tone) {
            s.render(x, t, &e.clicks, &mut buf);
        }
        for v in &buf {
            w.write_sample((a.opt.mix.blend(*v) * a.opt.mix.gain() * 32767.0) as i16).map_err(|e| e.to_string())?;
        }
    }
    println!("{path}: {:.1} s, lock: {}", e.world.time, e.stt.is_some());
    w.finalize().map_err(|e| e.to_string())
}

/// A GUI exe has no console. When a terminal started it, attach to that terminal so
/// that --help and --render can print. (From TractionSim.)
fn attach_console() {
    #[cfg(windows)]
    unsafe {
        use windows_sys::Win32::System::Console::{ATTACH_PARENT_PROCESS, AttachConsole};
        AttachConsole(ATTACH_PARENT_PROCESS);
    }
}

fn main() -> eframe::Result {
    attach_console();
    let a = match parse() {
        Ok(a) => a,
        Err(e) => {
            eprintln!("{e}");
            std::process::exit(2);
        }
    };
    if a.help {
        println!("{HELP}");
        return Ok(());
    }
    if let Some(p) = &a.render {
        if let Err(e) = render(p, &a) {
            eprintln!("{e}");
            std::process::exit(1);
        }
        return Ok(());
    }
    gui::run(a.opt)
}
