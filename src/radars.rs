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

pub const RADARS: [Radar; 7] = [
    Radar {
        short: "F-4S",
        plane: "F-4S Phantom II",
        name: "AN/AWG-10A",
        id: "f4",
        modes: &[Mode::Pulse, Mode::Hprf],
        digital: false,
        maps: false,
        gimbal: 60.0,
        kind: Kind::Cassegrain,
        ghz: 9.6,
        size: 0.81,
        // 1 kW mean power at a duty cycle of 44 %.
        peak_w: 2.3e3,
        loss_db: -0.9,
    },
    Radar {
        short: "F-14A",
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
        short: "F-14D",
        plane: "F-14D Tomcat",
        name: "AN/APG-71",
        id: "f14d",
        modes: &[Mode::Pulse, Mode::Hprf, Mode::Mprf],
        digital: true,
        maps: true,
        gimbal: 65.0,
        kind: Kind::Flat,
        ghz: 9.5,
        size: 0.91,
        peak_w: 10e3,
        loss_db: -6.0,
    },
    Radar {
        short: "F-15C",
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
        short: "F-16C",
        plane: "F-16C Fighting Falcon",
        name: "AN/APG-68(V)9",
        id: "f16",
        modes: &[Mode::Hprf, Mode::Mprf],
        digital: true,
        maps: true,
        gimbal: 60.0,
        kind: Kind::Flat,
        // The antenna is 0.74 m by 0.48 m. This is a circle of the same area.
        ghz: 9.86,
        size: 0.6,
        peak_w: 17.5e3,
        loss_db: 0.0,
    },
    Radar {
        short: "F-15EX",
        plane: "F-15EX Eagle II",
        name: "AN/APG-82(V)1",
        id: "f15ex",
        modes: &[Mode::Hprf, Mode::Mprf, Mode::Lprf],
        digital: true,
        maps: true,
        gimbal: 60.0,
        kind: Kind::Array,
        ghz: 9.8,
        size: 0.91,
        peak_w: 20e3,
        loss_db: -6.0,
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
        kind: Kind::Array,
        ghz: 9.7,
        size: 0.7,
        peak_w: 14e3,
        loss_db: -5.0,
    },
];

impl Radar {
    pub fn antenna(&self) -> Antenna {
        // Airborne X band has 20 kW in this program. The array of the Captor-E is on a mount that turns it.
        Antenna { band: Band::X, ghz: self.ghz, kind: self.kind, size: self.size, feed: Feed::Pencil, power: self.peak_w / 20e3, loss_db: self.loss_db, turn: if self.id == "typhoon" { 40.0 } else { 0.0 } }
    }
}
