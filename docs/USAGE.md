# Use of DecRADAR

## Displays

| Display | Contents |
|---|---|
| B-SCOPE | Azimuth (horizontal) and range (vertical). HPRF velocity search shows closure. |
| RANGE-DOPPLER | The folded map of one CPI. Pulse mode shows an A-scope here. |
| PRF BLIND ZONES | Blue: PRFs that can see a target at this range and closure. Red: too few. |
| WATERFALL | Doppler or range against time, 60 rows each second. |

On the B-scope, a bar is a detection and a square is a track. The line from a square shows the
movement in 30 seconds. The number is the altitude in thousands of feet. `Truth` shows the true
target positions in red, or in white on the blind zone chart.

## Keys

| Key | Action |
|---|---|
| Left click | Lock the track or plot at this place |
| Right click | Move the cursor. The echo sound uses its range in search |
| `1` to `4` | Pulse, HPRF, MPRF, LPRF |
| `L` | Lock the best track |
| `Esc` | Release the lock |
| `Space` | Pause |
| `T` | Truth on or off |
| `M` | Mute |

## Things to try

1. Select `Beam turns` and MPRF, and lock the target. The lock breaks when the target flies across.
2. Select `Low intruder` with a tilt of -6°. Compare Pulse with MPRF.
3. Select `Tail chase` and HPRF. The target is in the sidelobe clutter.
4. Select `Ground dish`, and set `Max speed` to 150°/s and `Accel` to 600°/s². The motors lose
   steps and the bearings become wrong. Push `Home` to correct the step count.

## Sounds

- `Volume`: the level of all sounds together.
- `Echo`: the I/Q signal of the tracked range gate. The pitch goes up with the closure.
- `PRF tone`: the pulse rate that a warning receiver in the target hears. The program divides the
  PRF by 8 in MPRF and by 64 in HPRF, because those rates are too high for a tone.
- `Motors`: one knock for each motor step.

## Command line

`decradar --help` shows all options. `--render OUT.wav` writes the sound with no window.
`--shot FILE.png` saves a picture of the window.
