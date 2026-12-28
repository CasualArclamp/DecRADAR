# Use of DecRADAR

## Dish selection

The program starts with this screen. Click a dish, or build your own:

| Control | Effect |
|---|---|
| `Antenna` | `SRC search` or `TRK track`: the antenna that the other controls and the cards change |
| `Track with` | `SRC antenna`: one antenna for all. `Own antenna`: a second one for the lock |
| `Band` | L, S, C, X, Ku or Ka: transmitter power and loss in the air |
| `Carrier` | The frequency in the band. A higher frequency makes a narrower beam |
| `NCTR` | Array only. `In the scan` shows the type beside each track, with no lock |
| `Time-out` | A track with no echo for this time goes off the display. `Auto`: 8 s for an array with track beams, and 3.6 scans for other antennas. A scan always gets one more pass before it loses a track |
| `Type` | `Dish`, `Cassegrain` (more gain, higher sidelobes), `Flat` (low sidelobes) or `Array` (nose antenna only, shown as a plate with a grid of elements) |
| `Diameter` | Beam width and gain. A large dish is heavy, so it turns slowly |
| `TX power` | Peak power of the transmitter. 16 times the power doubles the range. The ground echoes also become stronger |
| `Feed` | `Wide search`: a search beam that is five times as high. `Pencil`: the narrow beam also in search |

Two antennas are on one mount and point in the same direction. The lock starts with the SRC antenna.
It changes to the TRK antenna when the angle is good and the TRK echo is strong enough. The small
dish shows the antenna in use.

`RESULT` shows the beam, the gain and the detection range. A double click on a dish starts the radar
immediately. `Select a dish` in the window opens this screen again. A new dish starts the scenario
again, and the first targets are nearer for a radar with a short range.

### Real radars

The second row has the radars of seven fighters. Each one has only the modes that it had. Most of the other values are
estimates: see [MODEL.md](MODEL.md#real-radars).

| Card | Radar | Modes | Scan limit |
|---|---|---|---|
| `F-4S Phantom II` | AN/AWG-10A | Pulse, HPRF | ±60° |
| `F-14A Tomcat` | AN/AWG-9 | Pulse, HPRF | ±65° |
| `F-14D Tomcat` | AN/APG-71 | Pulse, HPRF, MPRF, Auto PRF, SAR | ±65° |
| `F-15C Eagle` | AN/APG-63 | HPRF, MPRF, Auto PRF | ±60° |
| `F-16C Fighting Falcon` | AN/APG-68(V)9 | HPRF, MPRF, Auto PRF, SAR | ±60° |
| `F-15EX Eagle II` | AN/APG-82(V)1 | HPRF, MPRF, LPRF, Auto PRF, SAR | ±60° |
| `Typhoon` | Captor-E | HPRF, MPRF, LPRF, Auto PRF, SAR | ±100° |

The buttons of the other modes are dark. The F-4S and the F-14A also have no MTI and do not find the
type of a target. The F-15EX and the Typhoon have the generic `Array` antenna, with track beams, `NCTR` in the scan and a
scan during a lock. The F-15EX has the antenna of the AN/APG-63(V)3, the radar of the last F-15C (Golden Eagle).

`Modern DSP` in the bar at the top puts a modern digital processor behind the old antenna. Then the radar has
all modes, and SAR. The antenna and its scan limit stay the same. These antennas cannot look to the side, so
they make spotlight, DBS and GMTI images, but no strip map.

`Radar` in the `ANTENNA` section changes the radar in the window. `Own` gives the nose antenna again. The
power of a real radar can change, but not its antenna.

`--radar f4`, `f14`, `f14d`, `f15`, `f16`, `f15ex` or `typhoon` selects a real radar, and `--modern` adds the modern
processor.

## Window

The bar at the top has the modes and the switches that you use most. `Keys` shows the list of keys. The
column at the left has these tabs:

| Tab | Contents |
|---|---|
| `Radar` | Scan or ground map settings, the aircraft and the antenna |
| `Dish` | The stepper motors, ground dish only |
| `Target` | The scenario, orders for the target, and a new aircraft |
| `Sound` | The level of each sound |
| `View` | Units, marks, clutter, guard channel, waterfall type, gain and the signal chain |

## Displays

| Display | Contents |
|---|---|
| B-SCOPE | Azimuth (horizontal) and range (vertical). HPRF velocity search shows closure. |
| RANGE-DOPPLER | The folded map of one CPI. HPRF has 5 gates and shows the speeds to 1200 kt. LPRF shows 10 nm around the target in a lock. The two blue lines are the clutter notch, and LPRF has them only at the ranges where the beam sees the ground. Pulse mode shows an A-scope here. |
| MAP | The ground, the beam and the tracks. North is up. Click a track to select it, and double-click it to lock it. |
| HEIGHT | Click `HEIGHT` in the title to show it in place of the map. Height against distance over the ground. Blue: the beam. Brown: the ground in the direction of the beam. |
| WATERFALL | Doppler or range against time, 60 rows each second. In a lock, a green box shows the line of the locked target. |

On the B-scope, a bar is a detection and a square is a track. The line from a square shows the
movement in 30 seconds. The number is the altitude in thousands of feet. `Truth` shows the true
target positions in red.

`Hint` marks where the targets are, so that you can find them. The mark shows the range and the
elevation. An arrow at the edge shows a target that is not on the scope: change `Scale nm`, `Scan`
or `Tilt`. On the A-SCOPE, a mark appears only when the target is in the beam.

`Centre` moves the middle of a ±20° or ±60° scan away from boresight, and the B-scope moves with it. A
ground dish can look in all directions. The airborne antenna turns to 70° only, so its limit is 50°
with ±20° and 10° with ±60°.

In a lock, the beam stays on the target, so the B-scope shows live echoes in that direction only. In
the Doppler modes, the older echoes go dark in some seconds. In HPRF and MPRF the range is folded, so
the B-scope shows only the interval around the target.

The strip at the top shows the azimuth, the elevation and the height in large digits. In a scan, the
height is that of the beam centre at the range of the cursor. In a lock, it is the height of the target.

The dish on the ground can look up to 85° with `Tilt`. High up, the beam covers much more azimuth, so a
scan needs fewer beam positions.

Select a type below `NEW AIRCRAFT`. `Spawn` puts it in the direction of the beam, at the `Altitude` and `Distance` of the two
sliders. The distance is over the ground. `Flies` selects its direction: to the radar, away from it, or a compass `Course` (0° is north, the top of
the map). `Collide` aims ahead of you, so the aircraft stays at one azimuth and comes straight down the B-scope.
An aircraft that flies `To me` points at you, and passes to one side while you fly on. The aircraft flies to the radar by default and stays at its altitude. To
see it, set `Tilt` to the elevation that `Hint` shows.

`A locked target` in the Target tab sets what a military aircraft does when the radar locks it:

- `Flies on`: it does not change its course.
- `Turns away`: it turns its tail to the radar.
- `Beams`: it flies across the line of sight. Its Doppler then goes to the clutter notch.

The turn starts 2 seconds after the lock. When the lock ends, the aircraft goes back to its order. Civil aircraft always fly on.

`Civil traffic` in the Target tab keeps 8 airliners and 4 Cessnas in the air. A new one comes from the edge
when one is far away. The map shows the airways as thin blue lines with a triangle at each waypoint.

- Airliners (737, 757, 747 and ATR-72) fly from waypoint to waypoint. Eastbound flights use the odd levels,
  and westbound flights use the even ones.
- The Cessnas fly at 2000 to 4600 ft and 110 kt, not on the airways. Their speed is near that of the ground,
  so they are difficult to find. Select a low `Tilt`.
- `Hint` shows their type. The `Hot`, `Beam` and `Cold` buttons do not change their routes.

On the HEIGHT display, a track in the direction of the beam is white, and the other tracks are grey.
Pulse mode shows no single echoes there, because most of them are the ground.

## Keys

| Key | Action |
|---|---|
| Left click | Select the track at this place and show its ID display. The scan continues |
| Double click | Lock the track or plot at this place (STT). Pulse mode: the strongest echo there |
| Drag on RANGE-DOPPLER | Lock the strongest signal in the box |
| Shift + click | Hold this place. The dish stays there and tracks nothing |
| Right click | Move the cursor |
| Arrow keys | Move the cursor, slowly with `Shift`. A held dish follows it |
| `Enter` | Lock at the cursor. `Shift` + `Enter` holds the place |
| `Ctrl` + arrow keys | Move the scan centre and the tilt. SAR: up and down change the range |
| `S` | Manual steering, and back to the scan |
| `1` to `5` | Pulse, HPRF, MPRF, LPRF, SAR |
| `N` | Map or height display, and in a lock also the type (ID) |
| `R` | In a lock: the large ISAR page |
| `F1` | Show the keys |
| `L` | Lock the best track |
| `Esc` or `Unlock` | Release the lock or the hold, and scan again. SAR spotlight: back to the strip map |
| `Space` | Pause |
| `I` | MTI on or off, Pulse mode |
| `P` | Auto PRF on or off |
| `H` | Hint on or off |
| `T` | Truth on or off |
| `M` | Mute |

## SAR

SAR makes a picture of the ground while the aircraft flies. Only the airborne radar has it: `SAR` changes a
ground dish to the airborne radar.

| Type | Image |
|---|---|
| `Strip` | The antenna looks to the side, and the image grows with the flight. Detail 10, 3 or 1 m |
| `Spotlight` | The antenna stays on one place. The image becomes sharp in some seconds. Detail 3, 1 or 0.3 m |
| `DBS` | A fast and coarse map in front of the aircraft, ±60°. It has no fine detail at the nose |
| `DBS1` | A 60° sector, two times as sharp as `DBS` |
| `DBS2` | A 30° sector, four times as sharp as `DBS` |
| `GMTI` | A wide map of what moves, ±60°, on a dim ground map. Each sweep takes about 3 s |

- Click a place on the image or on the map to make a spotlight image of it. `Strip` or `Esc` goes back.
- Near the flight path, the angle to the place changes slowly. The radar then makes a `DBS spotlight` image: it looks
  for up to 20 s, and the image is finer in range than along. Directly ahead, the left and the right side overlap.
- `Next place` selects the next airfield, town, depot, lake or ship at anchor in front of the aircraft.
- With no selected place, the radar stays on the place of its first image. It goes to the next place when the antenna cannot see the first one.
- Some airfields are airports with airliners, and others are air bases with bombers, fighters and helicopters.
- `Look` selects the land at the right or the sea at the left. The flight is always to the north.
- `DBS1` and `DBS2` are in the line `Sharpness` when the type is `DBS`. `Centre` turns the sector, and `Range` moves
  it. `Ctrl` and the arrow keys do the same.
- `Looks` averages some images. More looks make less grain.
- Drag a box on a spotlight image to scan that part again in fine detail. The image around the box does not change.
  The radar looks at the box for as long as the finest detail (0.15 m) needs, to one minute. The image
  itself has 14 s at most, so the box is finer when the aperture time limits the image. Zoom in when the label of the box tells you to.
  The radar first completes the image. Then it scans the box with a resolution of up to 0.15 m, and the text
  above the box shows the progress. Zoom in to see all the detail. `remove` removes the box.
- The knobs `Bright` and `Contrast` at the lower right change the image. Drag a knob up or down, or use the
  wheel. A double-click sets the usual value. `Gain` in the `View` tab also makes the image brighter.
- The wheel zooms an image or the map at the pointer. Hold the middle button to move the picture.
- To go back to the usual picture, double-click the middle button or click `reset`.
- A zoomed strip stays at its place on the ground while the aircraft flies on.
- `Units` in the `View` tab changes between nm, ft and kt, and km, m and km/h. In metric units, the range scales are 36, 72,
  144 and 288 km. The option `--metric` does the same. The other command line options stay in nm, ft and kt.
- `Hint` marks objects that move. The square is their place in the image, and the red cross is their true place.

An object that moves to or from the radar shows at a wrong place, as in a real SAR image. Vehicles thus
show beside their road. An object that moves along the flight is not sharp.

### GMTI

GMTI (ground moving target indication) finds vehicles, trains and ships that move. Select the type `GMTI`
for the wide map, or set `Movers` to `GMTI` on a strip or a spotlight image.

- Red goes away from the radar, and blue comes nearer. The dots on the wide map have a trail.
- On an image, the symbol is at the true place. The thin line goes to the wrong place in the image.
- In a strip or a spotlight image, GMTI also puts the object in focus at its true place. The thin line then
  goes away. In a strip, the object can come into a part that you see already.
  An object that moves at less than about 1.5 m/s to or from the radar stays as it is.
- `MOVERS` shows the range, the azimuth, the speed and the expected error of the place.
- The radar measures only the speed to or from it. It cannot see an object that moves across the beam, or
  that is slower than about 5 km/h.
- Click an object on the wide map to make a spotlight image of its place.

## Manual steering

Set `Steering` to `Manual` or push `S` to search the sky by hand. The scan stops, and the beam stays where
you point it.

- The arrow keys move the beam left, right, up and down. `Shift` makes the movement slow.
- The sliders `Azimuth` and `Elevation` show the direction, and you can also drag them.
- The radar continues to detect. A target that stays in the beam for some seconds becomes a track.
- `Enter` locks the target nearest to the middle of the beam. After the lock, the beam stays there.
- The beam stays on the B-scope. For a full circle, use a dish on the ground and set `Scan` to `360°`.
- A dish on the ground turns with its motors, so it can be behind the keys. Its limit is 85° up.
- An antenna in the nose goes to 60° up or down, and to 100° from the nose. In Pulse mode, `MTI` has no
  last scan to subtract in manual steering.
- LPRF of an aircraft radar is almost blind to the side of the nose when the beam sees the ground. Point the beam up,
  or use MPRF or HPRF there.

## Select a signal with a box

A strong target has a body line and weaker lines from its engine blades. A lock can go to a blade
line. Then the speed is wrong, and the green box on RANGE-DOPPLER is not on the brightest line. In
HPRF and MPRF, the radar finds this and moves to the body line in some seconds. To select a signal
yourself, drag a box over it. A click makes a small box.

- In a lock or a hold, the lock moves to the strongest echo in the box. The ground line does not count.
- In a scan, the radar locks the track or plot in the box. Push `Space` first, because the map changes fast.
- In Pulse mode, drag the box on the A-SCOPE.

## Type of the target

Each target is one of 14 aircraft: F-16, F-15, A-10, B-52, KC-135, C-130, 747, 757, 737, ATR-72, UH-60, Cessna 172, MiG-29 or Su-33.
The scenarios use the MiG-29 and the Su-33 as the fighters. FlightGear has no Su-27: the Su-33 is the carrier version of it.
In a lock, the ID display takes the place of the map. It also appears when you select a track with one click.
An `Array` then finds the type with its track beams, and other antennas need a lock for it. `Esc` ends the selection. Click `MAP` or `HEIGHT` in its title to go back.

- NCTR gives the type with its probability. Green is a safe decision, and `UNKNOWN` is not safe.
- `ENGINE LINES` shows the lines of the compressor, the propeller or the rotor. The radar sees a compressor
  only near the nose or the tail.
- A box marks each group of lines that the type must have. Green: the radar found lines there. Amber
  (`fold`): the group is farther than half the burst PRF, so it shows at a wrong place. Grey: no line.
- The part at the right is one group, cut out and made wide. Its thin lines show where the type must have
  lines.
- `RANGE PROFILE` shows the echo along the aircraft. Blue is the measurement, and amber is the library.
- ISAR makes an image of the target when its view angle changes. The target turns, or it flies across while
  you fly straight. A slow change needs more time: 10 to 30 seconds for a target far away. The image becomes
  sharper until the angle is complete. A target that flies directly to the radar gives no image. To get one,
  use `Beam` or `Cold` in the `Target` tab, or the scenario `Beam turns`.
- Click the ID display or push `R` for the large page. A click, `R` or `Esc` goes back to the scopes.
- The amber arrow at the edge of the image shows the direction of the nose.
- `Hear` plays the sideband that has the box at the right. The radar moves it to the audio band, and
  the PRF tone stops. Push the button again to go back to the usual sound. `no lines` shows that the
  radar does not see the engine.
- The image shows the side that the radar sees. From below, the engines are complete below the wings. From above, the wings
  hide their rear part.
- Pulse mode has no Doppler, so it has no ISAR image and no engine lines.

## A target that turns across the beam

When a target turns across the beam, its closure is the same as that of the ground. The ground then hides
the echo. The strip shows `MEMORY`: the lock continues on the last good path and waits for an echo that
is as strong as the target. When the target turns again, the lock goes back to it. After 25 seconds with no
echo, the lock ends.

The airborne antenna turns to 100° from the nose. A lock ends there with `LOCK LOST AT GIMBAL LIMIT`. A dish on
the ground has no limit.

## Auto PRF

With `Auto PRF`, the radar selects the mode after the lock. The mode that you selected stays for the
search, and it comes back after the lock.

| Mode | When |
|---|---|
| HPRF | The target is more than 20 nm away and closes fast |
| LPRF | The target is less than 10 nm away, and the beam does not touch the ground |
| Pulse | The target flies across the beam and is in the notch, and its echo is stronger than the ground |
| MPRF | All other targets, for example a target that turns away |

The ranges are smaller for a radar with a short range. `Auto PRF` does nothing if you select Pulse mode yourself. If you
select a mode in a lock, `Auto PRF` goes off.

## Ground echoes in Pulse mode

Pulse mode has no Doppler, so it can lock a hill, a building or a mast. Click a bright place on the
B-scope. The range gate takes the strongest echo within 0.5 nm, and the lock can move to a stronger
echo near it. `STATIONARY ECHO` appears when the echo has no speed. With `Hold`, the `Tilt` control
moves the dish up and down.

A clutter map keeps the level of the last scan. An echo that does not become much stronger makes no
track, so only targets that move get a track.

`MTI` subtracts the last scan from the B-scope. The ground becomes dark, and a target that moves
stays bright. The first scan shows all echoes, because there is no scan before it. A target above
strong ground stays hidden when its echo is weaker than the ground. If you see no target, set `Tilt`
to the elevation that `Hint` shows.

In a lock, `MTI` cancels the steady echoes from pulse to pulse. The lock then follows only echoes that move,
and it does not go to the ground. To lock the ground, set `MTI` to off.

## Small dish

The picture at the bottom left shows the true position of the dish. The two dials show the motor
shafts. A dial shows a ring in place of a pointer when the shaft turns too fast to see.

## Things to try

1. Set `Auto PRF` to on, and lock a target far away. The radar changes to HPRF. Then push `Cold`, and
   the radar changes to MPRF before the echo comes into the clutter.
2. Select `Beam turns` and MPRF, and lock the target. The lock breaks when the target flies across.
3. Select `Low intruder` with a tilt of -6°. Compare Pulse with MPRF.
4. Select `Tail chase` and HPRF. The target is in the sidelobe clutter.
5. Select the `Tracking` dish, and set `Max speed` to 150°/s and `Accel` to 600°/s². The motors lose
   steps and the bearings become wrong. Push `Home` to correct the step count.
6. Select Pulse, and lock the ground. Then lock a target that flies low over a hill.
7. Select the `Millimetre` dish. Its beam is 0.75° wide, but the air takes much of its power.
8. Select SAR with 3 m, and wait for an airfield. Click it to make a spotlight image, and select 0.3 m.

## Sounds

- `Volume` in the top bar, beside `Mute`: the level of all sounds together.
- `Echo`: the I/Q signal of the tracked range gate. The pitch goes up with the closure. In a scan you hear only the echoes
  that become plots, from the samples of their range gate. You hear them one dwell after the beam (less than 0.2 s).
  A strong echo is louder: 10 dB more echo gives 7 dB more sound, up to 45 dB.
- `PRF tone`: the pulse rate that a warning receiver in the locked target hears. It is quiet in a scan. The program divides the
  PRF by 8 in MPRF and by 64 in HPRF, because those rates are too high for a tone.
- `Motors`: one knock for each motor step.

## Command line

`decradar --help` shows all options. `--render OUT.wav` writes the sound with no window.
`--shot FILE.png` saves a picture of the window. `--band`, `--freq`, `--dish`, `--type`, `--power`
and `--feed` select the antenna, and `--track Ku,1` adds a track antenna.
`--sar strip`, `spot`, `dbs`, `dbs1`, `dbs2` or `gmti` starts a ground map, with `--aim`, `--res`, `--range`, `--looks`, `--left`, `--movers` and `--place`.
The selection screen opens only when there are no radar options.
`--hear` plays the engine sideband in a lock. `--timeout S` sets the track time-out in seconds. `--aircraft` selects the type for `--fighter`, and `--isar` shows the large ISAR page in a lock.
`--course` gives the aircraft of `--fighter` a compass course in degrees, and `--collide` a collision course.

## Settings

The program remembers its settings. It writes them to `decradar-settings.json` beside the exe, 2 seconds
after a change and when it closes. A start with no options reads the file. A start with options uses only
the options, and then writes them to the file. A run with `--shot` or `--render` does not change the file.
Delete the file to get the usual settings again.

In a lock, the numbers of the status strip are averages, and they change three times a second.
The plot of a track beam of an array stays on the displays for 3 seconds. A plot of the scan stays for two scans.

With an `Array`, a click on a track selects it. The range-Doppler map, the waterfall and the sound then come
only from the beams to that track, about four each second. The scan continues, and the other tracks stay.
Click an empty place to see and hear the scan again.

## Sector scope

`Scope` in the `View` tab (or `--sector`) changes the B-scope into a sector scope. The sector scope is a fan with the
radar at its point. The curved lines are ranges, and the straight lines are bearings.

- The sector scope is true to shape: two targets that are near to each other look near.
- The B-scope gives more space to near targets.
- Clicks, the cursor, the lock and all skins work the same on the two scopes.
- A velocity search has no range, so it stays a B-scope.

## Skins

A skin gives the four displays the look of a radar era. Select it with `Skin` in the `View` tab, or with `--skin NAME`.
The status strip, the top bar and the settings column keep the DecSAT look.

| Skin | Look | Default for |
|---|---|---|
| `DecSAT` | The usual colours | `Own` |
| `Amber` | An analogue tube with one colour. It shows the echoes only, with no track symbols | F-4S |
| `Green` | A green raster display with a bezel | F-14A, F-14D, F-15C, F-16C |
| `Colour` | A colour display with a bezel. A red track is a military type, a green track is a civil type, and a yellow track has no type | F-15EX, Typhoon |

The selection of a real radar sets its skin. The eras are estimates. `Modern DSP` adds the track symbols to the `Amber` skin.

The bezel of the B-scope and of the SAR image has buttons that work. Their labels are on the display, and a label in
reverse video shows a function that is on.

- Top: `PUL`, `HPRF`, `MPRF`, `LPRF`, `SAR`, and `AUTO` (Auto PRF) or `MTI`.
- Bottom: `STT` (lock the best track), `UNLK`, `ID`, `MAN` (manual steering), `HINT`, `FRZ` (pause).
- Left: `RNG+`, `RNG-`, the scan width, the number of bars.
- Right: `TLT+`, `TLT-` (tilt), `GN+`, `GN-` (gain).
- In `SAR`, the left side has `STRP`, `SPOT`, `DBS`, `GMTI` and `MOV` (movers). Push `DBS` again for `DBS1` and `DBS2`.
- In `SAR`, the right side has the detail, the look side, `NEXT` (next place), `DESG`, `RNG+` and `RNG-`.

On a DBS or GMTI map, the arrow keys move a cursor across the ground. `Shift` makes it slow. `Enter` or `DESG` makes a
spotlight image of the place below the cursor. A click on the map does the same.

A new spotlight image moves across the last image in 0.6 s. The display does not go dark. The edge of the new part
is a line at the azimuth of the antenna: with the antenna 45° to the right, the line is at 45°.

In a DBS sweep the antenna turns slowly near the nose and quickly at the sides, because the radar needs more time for
each beam width where the Doppler change is small.

With `Amber` or `Green`, `Ground map` in the `View` tab selects the colour of the SAR and ISAR pictures: the skin colour
or `B/W` (`--grey-maps`).
