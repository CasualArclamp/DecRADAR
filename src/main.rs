//! DecRADAR: a radar search and track simulator. With no arguments it opens the window.
//! `--render OUT.wav` writes the sound with no window.
#![cfg_attr(all(windows, not(debug_assertions)), windows_subsystem = "windows")]

use decradar::engine::{Cmd, Engine};
use decradar::gui::{self, Options, Tab};
use decradar::radars::RADARS;
use decradar::sar::Type;
use decradar::sound::Synth;
use decradar::wave::Mode;
use decradar::servo::Drive;
use decradar::world::{Antenna, Band, Feed, Kind, NM, Platform, Scenario};

const HELP: &str = "\
DecRADAR - radar search and track simulator

  decradar                         open the window
  decradar --render OUT.wav        write the sound to a file, no window

Options:
  --mode M           pulse | hprf | mprf | lprf (default mprf)
  --ground           ground radar with the stepper-driven dish
  --band B           L, S, C, X, Ku or Ka
  --freq GHZ         carrier frequency in the band
  --dish N           antenna diameter in metres
  --radar T          f4 | f14 | f14d | f15 | f16 | f15ex | typhoon: a real radar with only its own modes
  --modern           a modern processor for that radar: all modes, and SAR
  --type T           dish | cassegrain | flat | array
  --track B,N        own antenna for the lock: band and diameter in metres
  --power N          peak transmit power in kW
  --feed F           wide | pencil: the search beam of the ground dish
  --select           open the dish selection screen (the default with no radar options)
  --scenario N       1 pair, 2 low intruder, 3 beam turns, 4 tail chase, 5 raid
  --scale N          range scale: 20, 40, 80 or 160 nm
  --scan N           half of the scan width in degrees; 180 is a full turn
  --centre N         middle of the scan, degrees from boresight
  --tilt N           antenna elevation in degrees
  --steer AZ,EL      no scan: the beam stays at this azimuth and elevation
  --velocity         HPRF velocity search
  --sar T            map the ground: strip | spot | dbs | dbs1 | dbs2 | gmti (airborne radar)
  --aim N            azimuth of the middle of a dbs1 or dbs2 sector in degrees
  --res N            SAR resolution in metres
  --range N          SAR range in nautical miles, 5 to 40
  --looks N          strip map looks, 1 to 4
  --left             SAR looks to the left (the sea)
  --place X,Y        place of the spotlight image, metres east and north of the start
  --hear             in a lock, the sound of the engine sideband
  --timeout S        a track with no echo for S seconds goes off the display (0: automatic)
  --mti              Pulse mode: subtract the last scan from the B-scope
  --auto-prf         select HPRF, MPRF or LPRF after the lock
  --truth            show the true target positions
  --hint             mark where the targets are
  --tab T            settings tab: radar | dish | target | sound | view
  --height           show the height display in place of the map
  --keys             show the list of keys
  --about            show the About window
  --fighter FT,NM    spawn an aircraft: altitude and distance
  --course DEG       its compass course. Without this, it flies to the radar
  --collide          it flies to the place where it meets the radar
  --aircraft NAME    its type: F-16, F-15, A-10, B-52, KC-135, C-130, 747, 757, 737, ATR-72, UH-60, Cessna, MiG-29, Su-33
  --no-traffic       no civil aircraft
  --skin NAME        the look of the displays: decsat, amber, green or colour
  --grey-maps        with amber or green: ground maps keep their grey levels
  --sector           show a sector scope (a fan) in place of the B-scope
  --react WHAT       a locked military aircraft: on (flies on), away or beam
  --lock N           lock the best track after N seconds
  --lock-at AZ,NM    with --lock: click this place (degrees, nautical miles)
  --select-at AZ,NM  with --lock: select the track at this place, with no lock
  --hold-at AZ,NM    with --lock: hold this place
  --metric           show km, m and km/h in place of nm, ft and kt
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
    c.traffic = true;
    let (mut tilt, mut scan, mut select, mut any) = (None, None, false, false);
    let (mut band, mut size, mut feed, mut power) = (None, None, None, None);
    let (mut ghz, mut kind, mut track) = (None, None, None);
    while let Some(arg) = it.next() {
        let mut val = || it.next().ok_or(format!("{arg} needs a value"));
        fn num<T: std::str::FromStr>(s: String) -> Result<T, String> {
            s.parse().map_err(|_| format!("'{s}' is not a correct number"))
        }
        any |= !matches!(arg.as_str(), "--metric" | "--skin" | "--grey-maps" | "--sector" | "--mute" | "--volume" | "--echo" | "--tone" | "--motor" | "--size" | "--seed" | "--tab" | "--height" | "--keys" | "--about");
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
                (c.bars, c.tilt) = (1, 3.0);
            }
            "--band" => {
                let b = val()?;
                band = Some(Band::ALL.iter().find(|x| x.1.eq_ignore_ascii_case(&b)).ok_or(format!("unknown band '{b}'"))?.0);
            }
            "--freq" => ghz = Some(num::<f64>(val()?)?),
            "--type" => {
                kind = Some(match val()?.as_str() {
                    "dish" => Kind::Dish,
                    "cassegrain" => Kind::Cassegrain,
                    "flat" => Kind::Flat,
                    "array" => Kind::Array,
                    o => return Err(format!("unknown antenna type '{o}'")),
                });
            }
            "--track" => {
                let v = val()?;
                let (b, n) = v.split_once(',').ok_or("--track needs a band and a diameter, for example Ku,1")?;
                let b = Band::ALL.iter().find(|x| x.1.eq_ignore_ascii_case(b)).ok_or(format!("unknown band '{b}'"))?.0;
                track = Some((b, num::<f64>(n.into())?));
            }
            "--radar" => {
                let v = val()?;
                c.radar = Some(RADARS.iter().position(|r| r.id == v).ok_or(format!("unknown radar '{v}'"))?);
            }
            "--modern" => c.modern = true,
            "--power" => power = Some(num::<f64>(val()?)? * 1e3),
            "--dish" => size = Some(num::<f64>(val()?)?),
            "--feed" => {
                feed = Some(match val()?.as_str() {
                    "wide" => Feed::Wide,
                    "pencil" => Feed::Pencil,
                    o => return Err(format!("unknown feed '{o}'")),
                });
            }
            "--select" => select = true,
            "--no-traffic" => c.traffic = false,
            "--scenario" => {
                let n: usize = num(val()?)?;
                c.scenario = Scenario::ALL.get(n.wrapping_sub(1)).ok_or("--scenario needs 1 to 5")?.0;
            }
            "--scale" => c.scale = num::<f64>(val()?)?.clamp(20.0, 160.0),
            "--centre" => c.centre = num::<f64>(val()?)?.clamp(-180.0, 180.0),
            "--steer" => {
                let s = val()?;
                let (a, e) = s.split_once(',').ok_or("--steer needs AZ,EL")?;
                c.steer = Some((num(a.into())?, num::<f64>(e.into())?.clamp(-60.0, 85.0)));
            }
            "--scan" => scan = Some(num::<f64>(val()?)?.clamp(5.0, 180.0)),
            "--tilt" => tilt = Some(num(val()?)?),
            "--velocity" => c.velocity = true,
            "--sar" => {
                c.sar.on = true;
                c.sar.kind = match val()?.as_str() {
                    "strip" => Type::Strip,
                    "spot" => Type::Spot,
                    "dbs" => Type::Dbs,
                    "dbs1" => Type::Dbs1,
                    "dbs2" => Type::Dbs2,
                    "gmti" => Type::Gmti,
                    o => return Err(format!("unknown SAR type '{o}'")),
                };
                c.sar.res = if c.sar.kind == Type::Spot { 1.0 } else { 3.0 };
            }
            "--res" => c.sar.res = num::<f64>(val()?)?.clamp(0.3, 30.0),
            "--aim" => c.sar.aim = num(val()?)?,
            "--range" => c.sar.range = num::<f64>(val()?)?.clamp(5.0, 40.0),
            "--looks" => c.sar.looks = num::<usize>(val()?)?.clamp(1, 4),
            "--movers" => c.sar.gmti = true,
            "--left" => c.sar.right = false,
            "--place" => {
                let v = val()?;
                let (x, y) = v.split_once(',').ok_or("--place needs X,Y")?;
                c.sar.spot = Some((num(x.into())?, num(y.into())?));
            }
            "--tab" => {
                let v = val()?;
                a.opt.tab = Tab::ALL.iter().find(|t| t.1.eq_ignore_ascii_case(&v)).ok_or(format!("unknown tab '{v}'"))?.0;
            }
            "--height" => a.opt.height = true,
            "--skin" => {
                let v = val()?;
                a.opt.skin = Some(decradar::gui::Skin::named(&v).ok_or("--skin needs decsat, amber, green or colour")?);
            }
            "--grey-maps" => a.opt.grey_maps = true,
            "--sector" => a.opt.sector = true,
            "--keys" => a.opt.keys = true,
            "--about" => a.opt.about = true,
            "--hear" => c.hear = true,
            "--nctr" => c.nctr = true,
            "--timeout" => c.timeout = num(val()?)?,
            "--react" => {
                c.react = match val()?.as_str() {
                    "on" => decradar::world::React::On,
                    "away" => decradar::world::React::Away,
                    "beam" => decradar::world::React::Beam,
                    _ => return Err("--react needs on, away or beam".into()),
                }
            }
            "--mti" => c.mti = true,
            "--auto-prf" => c.auto_prf = true,
            "--truth" => a.opt.truth = true,
            "--hint" => a.opt.hint = true,
            "--lock" => a.opt.lock = Some(num(val()?)?),
            "--lock-at" | "--hold-at" | "--select-at" => {
                let s = val()?;
                let (az, nm) = s.split_once(',').ok_or(format!("{arg} needs AZ,NM"))?;
                let (az, r) = (num::<f64>(az.into())?.to_radians(), num::<f64>(nm.into())? * NM);
                a.opt.place = Some(match arg.as_str() { "--lock-at" => Cmd::Lock(az, r), "--select-at" => Cmd::Select(az, r), _ => Cmd::Hold(az, r) });
            }
            "--isar" => a.opt.isar = true,
            "--aircraft" => {
                let v = val()?;
                a.opt.kind = decradar::ident::find(&v).ok_or(format!("unknown aircraft '{v}'"))?;
            }
            "--collide" => a.opt.collide = true,
            "--course" => a.opt.course = Some(num::<f64>(val()?)?.rem_euclid(360.0)),
            "--fighter" => {
                let s = val()?;
                let (ft, nm) = s.split_once(',').ok_or("--fighter needs FT,NM")?;
                a.opt.fighter = Some((num::<f64>(ft.into())?.clamp(500.0, 60_000.0), num::<f64>(nm.into())?.clamp(2.0, 100.0)));
            }
            "--metric" => a.opt.metric = true,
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
        c.tilt = if c.platform == Platform::Ground { f64::clamp(t, -2.0, 85.0) } else { t };
    }
    if !any {
        // The selection screen starts with the tracking dish.
        c.platform = Platform::Ground;
        (c.bars, c.tilt) = (1, 3.0);
    }
    let base = Antenna::of(c.platform);
    let new = Antenna::new(c.platform, band.unwrap_or(base.band), size.unwrap_or(base.size));
    let part = power.map_or(1.0, |w| w / new.usual_w(c.platform));
    c.antenna = Antenna { power: part, ghz: ghz.unwrap_or(new.ghz), kind: kind.unwrap_or(new.kind), feed: feed.unwrap_or(new.feed), ..new }.fit(c.platform);
    if let Some(r) = c.radar.filter(|_| c.platform == Platform::Airborne) {
        c.antenna = RADARS[r].antenna();
    }
    c.track = track.map(|(b, n)| Antenna::new(c.platform, b, n).fit(c.platform));
    c.drive = Drive::of(c.mass_size());
    c.scan = scan.unwrap_or(c.antenna.scan(c.platform));
    *c = c.fit();
    a.opt.select = select || !any;
    // A run that makes a picture or a sound file does not change the settings file.
    a.opt.save = a.opt.shot.is_none() && a.render.is_none();
    // A start with no options continues with the settings of the last run.
    if std::env::args().len() == 1 && let Some(s) = decradar::gui::settings::Saved::load() {
        s.apply(&mut a.opt);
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
    if let Some((ft, nm)) = a.opt.fighter {
        e.command(Cmd::Spawn(ft * decradar::world::FT, nm * NM, a.opt.kind, a.opt.course.map_or(if a.opt.collide { decradar::world::Turn::Collide } else { decradar::world::Turn::Hot }, |c| decradar::world::Turn::Course(c.to_radians()))));
    }
    while e.world.time < a.secs {
        if let Some(t) = a.opt.lock
            && !locked
            && e.world.time > f64::from(t)
        {
            e.command(a.opt.place.unwrap_or(Cmd::LockBest));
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
