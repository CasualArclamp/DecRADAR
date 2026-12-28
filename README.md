# DecRADAR

[![release](https://img.shields.io/github/v/release/CasualArclamp/DecRADAR?logo=github&label=release)](https://github.com/CasualArclamp/DecRADAR/releases/latest) [![downloads](https://img.shields.io/github/downloads/CasualArclamp/DecRADAR/total?logo=github&label=downloads)](https://github.com/CasualArclamp/DecRADAR/releases)

DecRADAR is a radar search and track simulator for Windows, written in Rust. It has an
airborne radar and a ground radar. The displays and the sounds come from calculated I/Q samples.

![A lock on a target in MPRF, with its type](docs/window.png)

A spotlight SAR image of an airport:

![A spotlight SAR image of an airport](docs/sar.png)

An ISAR image of a 757 in a lock:

![An ISAR image and the type of a locked target](docs/isar.png)

Doppler beam sharpening with the F-16C radar and the green display:

![Doppler beam sharpening with the green display](docs/dbs.png)

The GMTI map of vehicles and ships that move:

![The GMTI map](docs/gmti.png)

The selection screen:

![The antenna selection screen](docs/select.png)

## What it does

- It has four track modes: Pulse, PD HPRF, PD MPRF and PD LPRF.
- It has a SAR mode for the airborne radar: strip map, spotlight, Doppler beam sharpening and GMTI for
  objects that move.
- It shows a B-scope, a range-Doppler map, a map or height display, and a waterfall.
- It detects targets with an FFT and CFAR, and it resolves range and velocity ambiguities.
- It tracks while it scans, and it can lock one target.
- Civil aircraft always fly: airliners on airways, and Cessnas at low altitude.
- In a lock, it finds the type of the aircraft (NCTR) and makes an ISAR image of it in a turn.
- You select the antennas at the start: frequency, diameter and type. They set the beam, the gain and
  the inertia. Search and track can use different antennas.
- You can use the radars of the F-4S, F-14A, F-14D, F-15C, F-16C, F-15EX and Typhoon, with only the modes that
  they had. A modern processor adds the other modes and SAR to the old antennas.
- The ground radar has a dish with stepper motors, which can ring and lose steps. A small dish in
  the window shows its movement.
- In Pulse mode the dish can also lock the ground, as a real dish can.
- You hear the target echo, the PRF tone and the dish motors.

## Use

1. Download the exe file from the [latest release](https://github.com/CasualArclamp/DecRADAR/releases/latest). There is nothing to install.
2. Start it. Windows can show a warning, because the file has no signature.
3. Select an antenna and push `START RADAR`.
4. Select a mode.
5. Click a track on the B-scope to select it, and double-click it to lock it.

## Build

1. Install [Rust](https://rustup.rs) 1.95 or later, with the MSVC build tools.
2. Run `powershell -ExecutionPolicy Bypass -File scripts\build-portable.ps1`. The script writes `exe\decradar.exe`.
3. Run `cargo test --release` for the tests.

Only Windows is tested.

## A simulator, not a real radar

DecRADAR is for learning and for fun. It has no connection to radio hardware. The names of real radars and aircraft
only show which type a preset looks like. Their values come from public sources, and most of them are estimates.
No manufacturer or air force has a part in this project.

## More information

- [docs/USAGE.md](docs/USAGE.md): the window, the keys and the command line.
- [docs/MODEL.md](docs/MODEL.md): the radar model and its limits.
- [docs/CREDITS.md](docs/CREDITS.md): the authors of the 3D models.
- [docs/THIRD-PARTY.txt](docs/THIRD-PARTY.txt): the licences of the Rust crates and the fonts.

## Licence

GPL-3.0-or-later. See [LICENSE](LICENSE).
