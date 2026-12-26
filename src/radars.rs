//! Real fighter radars, with only the modes that each one had. The public sources give the modes.
//! Many sizes, powers and scan limits are estimates: see `docs/MODEL.md`.
use crate::wave::Mode;
use crate::world::{Antenna, Band, Feed, Kind};

#[derive(Debug)]
pub struct Radar {
    /// Short name for a button, name for a card, name of the radar, and name for the command line.
    pub short: &'static str,
    pub plane: &'static str,
    pub name: &'static str,
    pub id: &'static str,
    pub modes: &'static [Mode],
    /// The radar has a digital processor for MTI, target types and maps of the ground.
    pub digital: bool,
    /// The radar makes images of the ground.
    pub maps: bool,
    /// Largest angle between the antenna and the nose, degrees.
    pub gimbal: f64,
    kind: Kind,
    ghz: f64,
    size: f64,
    peak_w: f64,
    /// Loss against the usual radar of this program, dB. An old receiver has more. A long pulse has less.
    loss_db: f64,
}

pub const RADARS: [Radar; 4] = [
    Radar {
        short: "F-4E",
        plane: "F-4E Phantom II",
        name: "AN/APQ-120",
        id: "f4",
        modes: &[Mode::Pulse],
        digital: false,
        maps: false,
        gimbal: 60.0,
        kind: Kind::Cassegrain,
        ghz: 9.4,
        size: 0.56,
        // 165 kW with pulses of 2 us: the pulses of the simulator are 4 us.
        peak_w: 80e3,
        loss_db: 13.0,
    },
    Radar {
        short: "F-14",
        plane: "F-14A Tomcat",
        name: "AN/AWG-9",
        id: "f14",
        modes: &[Mode::Pulse, Mode::Hprf],
        digital: false,
        maps: false,
        gimbal: 65.0,
        kind: Kind::Flat,
        ghz: 9.5,
        size: 0.91,
        peak_w: 10e3,
        loss_db: -4.0,
    },
    Radar {
        short: "F-15",
        plane: "F-15C Eagle",
        name: "AN/APG-63",
        id: "f15",
        modes: &[Mode::Hprf, Mode::Mprf],
        digital: true,
        maps: false,
        gimbal: 60.0,
        kind: Kind::Flat,
        ghz: 9.8,
        size: 0.91,
        peak_w: 5.2e3,
        loss_db: -1.0,
    },
    Radar {
        short: "EF",
        plane: "Typhoon",
        name: "Captor-E",
        id: "typhoon",
        modes: &[Mode::Hprf, Mode::Mprf, Mode::Lprf],
        digital: true,
        maps: true,
        gimbal: 100.0,
        kind: Kind::Flat,
        ghz: 9.7,
        size: 0.7,
        peak_w: 14e3,
        loss_db: -5.0,
    },
];

impl Radar {
    pub fn antenna(&self) -> Antenna {
        // Airborne X band has 20 kW in this program.
        Antenna { band: Band::X, ghz: self.ghz, kind: self.kind, size: self.size, feed: Feed::Pencil, power: self.peak_w / 20e3, loss_db: self.loss_db }
    }
}
