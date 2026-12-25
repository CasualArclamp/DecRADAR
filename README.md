# DecRADAR

DecRADAR is a radar search and track simulator for Windows, written in Rust. It has an
airborne radar and a ground radar. The displays and the sounds come from calculated I/Q samples.

![The DecRADAR window](docs/window.png)

## What it does

- It has four modes: Pulse, PD HPRF, PD MPRF and PD LPRF.
- It shows a B-scope, a range-Doppler map, the PRF blind zones and a waterfall.
- It detects targets with an FFT and CFAR, and it resolves range and velocity ambiguities.
- It tracks while it scans, and it can lock one target.
- The ground radar has a dish with stepper motors, which can ring and lose steps.
- You hear the target echo, the PRF tone and the dish motors.

## Use

1. Run `scripts\build-portable.ps1`. The script writes `exe\decradar.exe`.
2. Start `exe\decradar.exe`.
3. Select a mode and a radar.
4. Click a track on the B-scope to lock it.

## More information

- [docs/USAGE.md](docs/USAGE.md): the window, the keys and the command line.
- [docs/MODEL.md](docs/MODEL.md): the radar model and its limits.

## Licence

GPL-3.0-or-later. See [LICENSE](LICENSE).
