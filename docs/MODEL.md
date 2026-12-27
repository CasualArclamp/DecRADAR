# The radar model

## Signal

The engine calculates one complex sample for each range gate and each pulse, at the output of the
matched filter. It does not calculate the transmitted waveform. The receiver is linear, so the
result is the same, and the calculation is much smaller. These effects are in the samples:

- the radar equation, the loss in the air, the antenna pattern and slow target fading;
- the echo phase from the true range, thus the Doppler shift and its folds;
- the range folds, and the loss while the transmitter is on (eclipse);
- lines from the engine blades, the propellers and the rotors, with the levels, the engine speed and the
  view rule of the ID burst. A jet has a line at the blade rate (19 dB below the body) and one at two times
  the blade rate (26 dB below) on each side, and the radar sees them only near the nose and the tail. The
  shaft lines beside them are only in the ID burst. A propeller has ten lines each side, at all angles;
- receiver noise in the sum channel, in the two monopulse channels and in the guard channel.

## Clutter

The ground is a set of patches with a delay, a Doppler band and a power. Their sum is a complex
normal process. The engine adds the patch powers into a folded spectrum and makes the samples from
it. Main-lobe clutter, sidelobe clutter and the altitude return come from the same patches. The
ground radar sees the ground to the radio horizon, and hills behind it.

The ground radar does not move, so 90 % of its ground echo is steady. Each patch keeps the amplitude
and the phase of its place. Some patches have a building or a mast of 300 to 30 000 m². The other
10 % moves with the wind.

## Antenna

| Band | Wavelength | Peak power (ground) | Loss in air at sea level, one way |
|---|---|---|---|
| L | 23 cm | 100 kW | 0.005 dB/km |
| S | 10 cm | 80 kW | 0.006 dB/km |
| C | 5.35 cm | 60 kW | 0.008 dB/km |
| X | 3 cm | 40 kW | 0.012 dB/km |
| Ku | 1.87 cm | 20 kW | 0.025 dB/km |
| Ka | 0.86 cm | 8 kW | 0.09 dB/km |

The beam width in degrees is k × wavelength / diameter, from 0.3° to 12°. The wavelength comes from the
carrier frequency; the table shows it for the usual frequency of the band. The gain is
efficiency × (π × diameter / wavelength)².

| Type | k | Efficiency | Sidelobes, near and far |
|---|---|---|---|
| Dish | 70 | 0.60 | -30 and -40 dB |
| Cassegrain | 65 | 0.66 | -26 and -38 dB |
| Flat | 70 | 0.61 | -35 and -48 dB |
| Array | 70 | 0.61 | -35 and -48 dB |

The wide search feed lights one fifth of the dish height. So the beam is five times as high (30°
maximum), and the gain is 7 dB lower. A lock starts with the search beam and changes to the pencil
beam, or to the track antenna, when the angle is good. The track antenna must also get an echo of
14 dB or more. The nose antenna has half of the power.

## Array

`Array` is a generic phased array from the textbooks. It is not a model of a real radar. The plate is fixed in
the nose, and the beam moves to ±60° with no motors.

- From an angle θ, the plate looks smaller by cos θ. The beam becomes wider by 1 / cos θ in that direction.
- The gain decreases by cos θ to the power 1.5, one way. At 60° this is 4.5 dB, and 9 dB for the echo.
  The detection range there is 60 % of the range on the axis.
- The scan steps become larger with the beam, so the edges of the scan have fewer beams.
- The beam can jump. Between two beams of the scan, one beam can go to a track. A new track gets a second
  look immediately, and each track gets a look each second. Not more than each second beam goes to a track.
- The B-scope shows a track beam in amber. Pulse mode has no track beams. In HPRF, the next scan must confirm
  a new track, because a wrong range from the FM slope comes again in a second look.
- `NCTR` set to `In the scan`: the spare track beams go to one track until the radar knows its type, for 10 s
  at most. The radar measures the engine lines and the range profile during these beams, as in a lock.
- A good lock does not stop the scan. Each second CPI goes to the scan and to the track beams, so the lock gets
  half of the time. The pictures and the sound are those of the lock. NCTR in the scan waits during a lock.

The model does not have these parts: nulls against interference, and failed elements.

## Real radars

The values are in `src/radars.rs`. Public sources give the X band and most of the modes. A forum gives
1 kW mean power, a duty cycle of 44 % and a largest range of 62 nm for the AN/AWG-10. The MPRF of the AN/APG-71,
the LPRF of the AN/APG-82(V)1 and the other values are estimates:

| Radar | Antenna | Peak power | Loss against the nose antenna | Range, 5 m² |
|---|---|---|---|---|
| AN/AWG-10A | Cassegrain, 0.81 m | 2.3 kW | -0.9 dB | 63 nm |
| AN/AWG-9 | Flat, 0.91 m | 10 kW | -4 dB | 110 nm |
| AN/APG-71 | Flat, 0.91 m | 10 kW | -6 dB | 122 nm |
| AN/APG-63 | Flat, 0.91 m | 5.2 kW | -1 dB | 83 nm |
| AN/APG-68(V)9 | Flat, 0.6 m (0.74 m by 0.48 m in the aircraft) | 17.5 kW | 0 dB | 71 nm |
| AN/APG-82(V)1 | Array, 0.91 m | 20 kW | -6 dB | 143 nm |
| Captor-E | Array, 0.70 m | 14 kW | -5 dB | 100 nm |

The loss contains the receiver, the integration and the pulse length. The pulses and the PRFs are those of this
program, not those of the real radars. The Captor-E and the AN/APG-82(V)1 use the generic `Array` of this program: see above. The
array of the Captor-E is on a mount that turns it by 40° to each side, so its beam reaches ±100°. The mount
turns at 60°/s at most. In a scan to ±60° it does not move. In a wider scan it turns slowly with the scan, and in
a lock it turns to the target. It does not follow the track beams. The scan loss comes from the angle between
the beam and the plate. These are not models of the real arrays. `Modern DSP` assumes that the processor measures the phase of each
transmitted pulse. The Doppler modes and SAR need this.

## Modes

| Mode | PRF | CPIs in one dwell | Range | Velocity |
|---|---|---|---|---|
| Pulse | 0.35 to 1.9 kHz | 2 PRFs, 14 to 28 pulses | Direct | From the range change |
| LPRF | 0.46 to 2 kHz | 1 × 64 pulses | Direct | From the range change |
| MPRF | 9.9 to 16.4 kHz | 8 × 64 pulses | 3 of 8 PRFs agree | 3 of 8 PRFs agree |
| HPRF | 187 to 215 kHz | 3 × 2048 pulses | FM ranging | Direct |

HPRF measures the range with FM: two of the three CPIs have a frequency slope, and the echo moves by an
amount that shows the range. The slope also moves the ground, and far ground moves the most. When the beam
of the aircraft radar sees the ground, the slope goes down. The ground then moves away from the targets that
come nearer. A target with a low closing speed at a long range can still go into the notch.

The scan starts at the top left. The beam goes from left to right, and then from right to left on the next bar
below. The lowest bar ends at the left, and the beam goes up to the top left again. A scan with one bar goes to
and fro, and a 360° scan turns in one direction.

LPRF keeps its PRF for one scan of all bars (2 s or more), and uses the other PRF in the next scan. A target that is blind at one
PRF then shows at the other. The line of an aircraft stays at one place while the beam passes it.

The clutter notch removes the ground in the main beam. In LPRF, each gate has the ground of a known range, so the
aircraft radar calculates how strong the ground can be there: from the altitude, the beam and the power. Gates in
which the ground is below the noise have no notch. Ground beyond the pulse interval folds in, so a level beam
still needs the notch. The radar also measures the ground level around each gate, and a gate with no more than the
noise has no notch.

On the 160 nm scale, Pulse has 14 pulses and LPRF has 32. In a lock the engine selects a PRF that
keeps the echo clear of the transmitter pulse, the clutter and the altitude return.

`Auto PRF` changes between HPRF, MPRF, LPRF and Pulse in a lock. HPRF stays while the closure is more than
120 m/s above the speed of the own aircraft (ground radar: above zero). HPRF measures the range only
roughly, so the radar measures it again after HPRF: eight CPIs with different PRFs must agree. MPRF
corrects a speed that is wrong by complete folds, because such a speed makes a constant range error.

A target that flies across the beam has the speed of the ground, so its echo goes into the notch. Then
`Auto PRF` calculates the level of the echo in Pulse mode from its usual level in the lock. It also calculates
the ground in the same gate from the altitude and the beam. When the echo is at least six times the mean ground
and two times the noise, the lock changes to Pulse mode. It goes back when the speed is clear of the notch.

A Pulse scan uses two PRFs in each beam position. Ground beyond the range scale folds into the first
one, but the pulse interval of the second one is longer than the range of all ground echoes. The radar
keeps the lower level of the two, so the folded ground disappears. A Pulse plot must also be new:

- It is stronger than the last scan at this place, or far above the gates around it.
- An airborne radar removes the echo from the ground straight down (the altitude line).

A Pulse track must agree with the range of its plots, because the range is exact and the angle is not.

The airborne antenna turns to 100° from the nose, and the antennas of the real radars turn less. A lock ends there.

`MTI` in Pulse mode subtracts the level of the last scan, in dB, from the level of this scan. It
uses the highest level of the near cells, so that the wind and small beam errors leave no edges.
Each bar has its own map, because each bar sees other ground.

In a lock, `MTI` removes the slow part of the I/Q samples of each gate: a constant, a line, a parabola and more
curves when the ground has more speeds. A target is blind when its Doppler is near
a multiple of the PRF, because the filter then removes its echo too. The radar measures what the filter removes at
the target. When the echo is gone and that part is strong, the radar changes to the other PRF (667 or 600 Hz), at
most two times each second. The tone and the echo are thus steady. The pictures of a Pulse lock join the echoes of
the last 0.12 s, so that a weak echo does not go on and off, but the tracker uses each echo alone. The B-scope also subtracts what the locked beam saw in
the last four seconds.

## Plots and tracks in a scan

The dish turns while it sends the PRFs of one dwell. Each PRF has its own beam angle, and the plot has the mean
angle of all PRFs with the echo. Two plots of one target in the same pass become one. A plot on the B-scope is
as wide as its angle error, and not as wide as the beam. In the Doppler modes, a Kalman filter makes the tracks.

## Dish

Each axis has a 1.8° motor, a gear and microsteps. The dish is a mass on an elastic gear with a
resonance at 9 Hz for 2.5 m. A larger dish has a lower resonance and more inertia. The controller
counts its steps and has no encoder. A motor loses steps when the friction and
the acceleration need more torque than it has at that speed.

## Limits

- The hardware values are estimates for a typical radar. They are not data of a real type.
- The own aircraft flies straight. There is no jamming, rain or sea.
- The compressed pulse has no range sidelobes.
- For the airborne radar, the clutter samples of two CPIs are independent. Real ground clutter stays
  the same for longer. The HPRF ramps of the ground radar have this limit also.
- Pulse mode can lose a target in front of strong clutter. This is correct for this mode.

## Strong ground and engine lines

The ground near the radar is up to 120 dB above the noise, and some of it leaks into all Doppler
filters of its gate. In MPRF and LPRF, an echo must be stronger than the ground in its gate minus
78 dB. This removes the false plots near the radar.

On an engine blade line, the Doppler speed does not agree with the change of the range. The radar
moves the lock when 12 CPIs show a line that is 7 dB stronger and agrees better with the range.

When the lock has no echo, but an echo with the usual strength is near in range at another Doppler, the
lock was on a wrong line. After 6 CPIs the radar moves the lock to that echo. In MPRF the range rate then
shows the correct fold of the speed in less than 1 s.

An LPRF lock starts from a plot that has no speed, so its first range gate is wide. For the first echo,
an echo near the range of the plot is better than a stronger aircraft far from it.

## Speed in LPRF

In LPRF, the Doppler repeats many times, for example each 15.6 kt in Ka band at 1.9 kHz. The change of
the range shows which repetition is correct, and the Doppler gives the exact speed in it. A line fit
through the ranges checks this each 3 seconds. The radar needs a correct speed to select a PRF that
keeps the echo out of the ground.

## High elevation

The monopulse antenna compares two beams that point half a beam width to each side of the axis. Their
difference is zero on the axis, has a peak near 0.5 beam widths and falls at the edge of the beam. The
ratio of difference and sum is a `tanh` curve. The receiver uses a calibration curve to get the angle, so
noise makes a larger angle error at the edge of the beam than on the axis. In each sidelobe, the ratio
goes through zero and changes its sign, so a sidelobe echo can look like an echo on the axis.

A guard channel solves this. It has a small horn antenna with a gain 4 dB above the sidelobes. An echo
that is stronger in the guard channel than in the sum channel came through a sidelobe, and the radar
rejects it (sidelobe blanking). The patterns have no deep nulls between the lobes.

![Sum and difference patterns](monopulse.png)

The beam pattern and the monopulse angles are angles from the beam axis, not differences of azimuth.
At 85°, one degree across the beam is 11° of azimuth. The dish then needs a fast azimuth motor to follow
a target that passes overhead, as a real dish does.

Straight overhead, the closure is near zero, so the ground filter removes the body line. The lock then
predicts a straight flight for some seconds. In a scan, only the engine lines remain there, and they
can make extra tracks. In other directions, the radar removes the engine lines at the place of a
stronger echo.

## Memory in the ground clutter

When the echo disappears near the speed of the ground, the lock keeps the usual angle rates and takes the
speed of the ground. An echo can end the memory only when all of these are true:

- It is not more than 15 dB weaker than the usual echo.
- It is near the predicted range and direction.
- Its range and speed agree in 5 CPIs.

In a good lock, an echo from a direction that does not agree with the prediction is not used. This keeps
the beam from the ground when the echo is weak.

The ground straight down also hides echoes. The width of this zone in Hz is larger in the high bands, and
the PRF selection in a lock uses that width.

In the memory, the angle rate grows as the target comes nearer: a straight flight keeps the product of
range, range and angle rate constant. With a constant rate, the beam is behind the target after a long
memory.

A beam that looks up has little ground in it. In a lock from the air in MPRF or HPRF, the radar measures
the ground in the filters of the notch, in the gates near the gate of the lock. An echo in the notch that
is 12 dB or more above this level is the target, and the lock stays on it. The PRF of a lock keeps the echo
out of the transmitter pulse and off the altitude line, also when the echo is in the notch with each PRF.

## SAR

The engine makes I/Q samples for each range gate and each pulse, after the radar adds groups of pulses
(presum). It starts with a scene: a reflection value and a height for each cell of the ground. The scene
gives the brightness, the shadows and the random phase.

- Strip map: each ground line goes into the samples with its phase history and its change of range. The
  processor corrects the change of range and compresses the azimuth with a matched filter.
- Spotlight: an FFT in two directions makes the image. The resolution improves as the aperture grows.
- Spotlight near the flight path (less than 17° from the nose): the angle changes slowly, so the resolution along the
  image is coarser than in range, 4 times at most. The aperture takes up to 20 s. The ground on the other side of
  the flight path has the same range and Doppler. If the beam covers it, its echo falls on the image. Vehicles on that side
  are not in the model. The middle of the image stays 0.6° or more from the flight path. Its distance from the point below the aircraft
  is 0.2 times the altitude or more.
- Beam sharpening: an FFT of 64 pulses divides the beam into narrow parts. Near the nose, all parts have
  the same Doppler, so the radar shows the beam with no division. The parts are 1/23 of the beam. `DBS1` uses 128 pulses (1/46)
  and `DBS2` 256 pulses (1/92). Their image stays on the ground during a sweep. The model leaves out the bend of the
  phase in these longer dwells, which a real processor removes.

The planes, the buildings and the ships at anchor are height maps of 3D models, with cells of 0.15 to 0.4 m
(`tools/models.py`). Smooth skin is dark, and edges and small parts are bright. A height map has no space
below a wing, so no echo comes from there, and the shadow of a wing goes down to the ground.

Objects that move go into the samples pulse by pulse, with their true range. Their wrong place in the image
comes from their Doppler, and the program does not draw it. Noise comes from the radar equation, so a small
antenna, a high band or a long range makes a darker and noisier image. The finest strip detail is half of
the antenna length.

GMTI receives with three parts of the antenna. For each gate and each Doppler filter, the program measures
the ground in the three channels near the gate, and removes it (space-time adaptive processing). What stays
is an object that moves, and the three channels give its true direction. The program uses its true place
only for `Hint`. In a test, 95 % of the movers on the wide map are correct, with a middle error of 22 m. A
strip or a spotlight image and GMTI use the same pulses, but the program makes their samples separately.
The PRF is correct for the speeds, and the program does not show the echoes from beyond the clear range.

The scene is only for SAR and the map. The clutter of the other modes uses the patches in "Clutter".
GMTI knows the height of the ground from a terrain map. Without it, a fixed object on a hill looks like an
object that moves.

In a spotlight image, GMTI also corrects the objects that move. Buildings are as strong as vehicles, so the
program first compares two halves of the antenna, which pass the same point one after the other. Fixed ground
is equal in both and goes away (35 dB). Objects that move stay. The program removes the measured motion
from the raw samples and tries near values of the speed, and keeps the sharpest result. The object is then
compact. The program takes it out of the raw samples and puts it at its true place.

A strip image uses the same method for each object, with the pulses around the moment at which its Doppler
is zero. The Doppler then gives the exact change of range, so the program tries only values of the speed
along the flight. The true place comes from the direction that GMTI measures. The image waits a short time
for the correction. If the true place is in a part that you see already, the program adds the object there.
A train is longer than the area that the program corrects, so it can stay out of focus.

The aircraft flies exactly straight, so there is no motion error and no autofocus.

## Type of the target

Each aircraft is a group of points on its 3D model. An edge reflects more than smooth skin, and the body
hides the points behind it. In a lock, the radar puts two kinds of pulses between the pulses of the track:

- Wideband pulses with a resolution of 0.3 or 0.5 m (less fine in the low bands). They give the range
  profile. While the target turns, the program adds the pulses with the correct phase for each pixel, and
  this is the ISAR image. A turn of 2 to 4° in X band gives the same resolution in the two directions.
  Each aircraft has a map of its upper side and one of its lower side, with the wheels up. A line from each part to the
  radar, with the true elevation, shows if the body hides that part.
  An image uses the pulses of the last 45 seconds.
- A burst of 2048 pulses at 20.48 kHz. Its spectrum shows the engine lines. For the sideband sound,
  the burst is continuous. A notch removes the body line, and a filter keeps one sideband.

NCTR compares the profile and the lines with the values of all 11 types. It does not use the true type.
In a test of 66 looks at 10 and 25 nm, 65 gave the correct type and none gave a wrong type.

These points are not as in a real radar:

- The library comes from the same models as the targets, so the result is better than with real aircraft.
- The number of blades and the engine speeds are approximate values.
- The program removes the movement of the target exactly. A real radar needs autofocus for that.
- A target turns with no bank angle.
- The time for the extra pulses does not make the track weaker.
- The track itself uses one point with a strength that changes, not the points of the model.

A sharp ISAR image also counts in the decision. The radar puts the image in cells of 2 m and compares
it with the parts of each type in the same view, with shifts of up to 6 m. This gives the type from the
side, where the engine lines are absent and the range profiles of two airliners are almost the same.
The image counts when its resolution across is better than 3 m and it is not older than 20 s.
