# DecRADAR

DecRADAR is a radar search and track simulator for Windows, written in Rust. It has an
airborne radar and a ground radar. The displays and the sounds come from calculated I/Q samples.

![The DecRADAR window](docs/window.png)

![A SAR strip map](docs/sar.png)

![An ISAR image and the type of a locked target](docs/isar.png)

![The GMTI map](docs/gmti.png)

![The dish selection screen](docs/select.png)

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

1. Run `scripts\build-portable.ps1`. The script writes `exe\decradar.exe`.
2. Start `exe\decradar.exe`.
3. Select a dish and push `START RADAR`.
4. Select a mode.
5. Click a track on the B-scope to select it, and double-click it to lock it.

## More information

- [docs/USAGE.md](docs/USAGE.md): the window, the keys and the command line.
- [docs/MODEL.md](docs/MODEL.md): the radar model and its limits.
- [docs/CREDITS.md](docs/CREDITS.md): the authors of the 3D models.

## Licence

GPL-3.0-or-later. See [LICENSE](LICENSE).
