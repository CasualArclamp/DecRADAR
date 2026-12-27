//! The dish of the ground radar: one stepper motor and one reduction gear for each axis.
//!
//! The controller counts the steps that it orders, and it takes this count as the dish
//! angle (no encoder). The dish hangs on the elastic gear, so each step makes it ring,
//! and slow step rates near the resonance shake it. When a motor has too little torque
//! for the ordered speed and acceleration, it loses steps, and the count is then wrong.

use std::f64::consts::TAU;

/// Motor step angle, degrees.
pub const MOTOR_STEP: f64 = 1.8;
/// Speed at which the motor torque is half, full steps/s.
const CORNER: f64 = 1200.0;
/// Friction, as a part of the holding torque.
const FRICTION: f64 = 0.2;
/// Resonance of a dish of 2.5 m on its gear, Hz, and its damping ratio.
const RESONANCE: f64 = 9.0;
const DAMPING: f64 = 0.10;
const DT: f64 = 1.0 / 8000.0;

#[derive(Clone, Copy, PartialEq, Debug)]
#[derive(serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct Drive {
    /// Reduction gear ratio.
    pub gear: f64,
    /// Microsteps in one full step.
    pub micro: f64,
    /// Limits at the dish, deg/s and deg/s2.
    pub speed: f64,
    pub accel: f64,
    /// Dish diameter, metres: a large dish is heavy and shakes slowly.
    pub size: f64,
}

impl Default for Drive {
    fn default() -> Self {
        Self { gear: 36.0, micro: 2.0, speed: 60.0, accel: 150.0, size: 2.5 }
    }
}

impl Drive {
    /// Good limits for a dish of this diameter.
    pub fn of(size: f64) -> Self {
        let k = 2.5 / size;
        let tens = |v: f64| (v / 10.0).round() * 10.0;
        let d = Self { speed: (60.0 * k.powf(0.75)).round().clamp(10.0, 100.0), size, ..Self::default() };
        // The torque that stays at full speed, with a margin of 10 %.
        let torque = 0.9 / (1.0 + d.speed / (MOTOR_STEP / d.gear) / CORNER) - FRICTION;
        let most = (d.strength() * torque / 10.0).floor() * 10.0;
        Self { accel: tens(150.0 * k.powf(1.5)).min(most).clamp(20.0, 400.0), ..d }
    }
    /// Acceleration that uses the full motor torque at a gear of 36, deg/s2. A large dish
    /// has a larger motor, but its inertia grows more.
    fn strength(&self) -> f64 {
        600.0 * (2.5 / self.size).powf(1.5)
    }
    /// Dish angle of one ordered step, radians.
    pub fn step(&self) -> f64 {
        (MOTOR_STEP / self.gear / self.micro).to_radians()
    }
}

/// One motor step, for the sound: time in seconds from the start of the run.
#[derive(Clone, Copy, Debug)]
pub struct Click {
    pub t: f64,
    pub level: f32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Axis {
    /// Angle from the step count: what the controller believes, radians.
    pub count: f64,
    /// Angle of the motor after the gear (lost steps make it differ from the count).
    pub motor: f64,
    /// True angle and speed of the dish.
    pub dish: f64,
    pub dish_rate: f64,
    /// Ordered speed, rad/s.
    pub rate: f64,
    phase: f64,
    pub lost: u32,
    stall: f64,
}

impl Axis {
    pub fn at(a: f64) -> Self {
        Self { count: a, motor: a, dish: a, ..Default::default() }
    }

    /// Run for `dur` seconds to the angle `cmd`, which moves with the speed `feed`.
    pub fn run(&mut self, d: &Drive, cmd: f64, feed: f64, limit: f64, dur: f64, clicks: &mut Vec<Click>) {
        let step = d.step();
        let vmax = d.speed.to_radians().min(limit);
        let acc = d.accel.to_radians();
        let w = TAU * (RESONANCE * (2.5 / d.size).powf(0.8)).min(25.0);
        let steps = (dur / DT).round().max(1.0) as usize;
        for i in 0..steps {
            let goal = cmd + feed * i as f64 * DT;
            let e = goal - self.count;
            // Fast approach that can still stop at the goal; soft near the end.
            let stop = (2.0 * 0.8 * acc * e.abs()).sqrt().min(e.abs() * 18.0);
            let want = if e.abs() < 0.6 * step { feed } else { feed + stop * e.signum() }.clamp(-vmax, vmax);
            let before = self.rate;
            self.rate += (want - self.rate).clamp(-acc * DT, acc * DT);
            self.phase += self.rate * DT / step;
            if self.phase.abs() >= 1.0 {
                let s = self.phase.signum();
                self.phase -= s;
                self.count += s * step;
                // Torque: friction plus inertia, against the pull-out curve.
                let full = self.rate.abs().to_degrees() / (MOTOR_STEP / d.gear);
                let inertia = ((self.rate - before) / DT).abs().to_degrees() / (d.strength() * d.gear / 36.0);
                let need = FRICTION + inertia;
                let have = 1.0 / (1.0 + full / CORNER);
                self.stall = if need > have { self.stall + 1.0 } else { 0.0 };
                if self.stall > 0.0 && self.stall % 2.0 == 1.0 {
                    self.lost += 1;
                } else {
                    self.motor += s * step;
                }
                clicks.push(Click { t: i as f64 * DT, level: (1.0 / d.micro.sqrt()) as f32 });
            }
            let a = w * w * (self.motor - self.dish) - 2.0 * DAMPING * w * (self.dish_rate - self.rate);
            self.dish_rate += a * DT;
            self.dish += self.dish_rate * DT;
        }
    }

    /// Find the home switch: the count is correct again.
    pub fn home(&mut self) {
        self.count = self.motor;
        self.lost = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reaches_the_goal_and_rings() {
        let d = Drive::default();
        let mut a = Axis::default();
        let mut c = vec![];
        let goal = 40f64.to_radians();
        a.run(&d, goal, 0.0, 9.0, 1.4, &mut c);
        assert!((a.count - goal).abs() < 2.0 * d.step(), "{}", a.count.to_degrees());
        assert_eq!(a.lost, 0);
        assert_eq!(c.len(), (a.count / d.step()).round() as usize);
        let mut worst = 0f64;
        for _ in 0..40 {
            a.run(&d, goal, 0.0, 9.0, 0.01, &mut c);
            worst = worst.max((a.dish - a.motor).abs());
        }
        assert!(worst > 0.2 * d.step(), "no ringing");
        a.run(&d, goal, 0.0, 9.0, 2.0, &mut c);
        assert!((a.dish - a.motor).abs() < 0.05 * d.step());
    }

    #[test]
    fn good_limits_lose_no_steps() {
        for size in (3..=90).map(|s| f64::from(s) / 10.0) {
            let mut a = Axis::default();
            // Also from a turn in the other direction, as at the end of a scan line.
            a.run(&Drive::of(size), -3.0, 0.0, 9.0, 0.5, &mut vec![]);
            a.run(&Drive::of(size), 3.0, 0.0, 9.0, 14.0, &mut vec![]);
            assert_eq!(a.lost, 0, "{size} m");
            assert!((a.count - 3.0).abs() < 0.001, "{size} m");
        }
        // The same limits are too much for a large dish.
        let mut a = Axis::default();
        a.run(&Drive { size: 6.0, ..Default::default() }, 3.0, 0.0, 9.0, 4.0, &mut vec![]);
        assert!(a.lost > 0);
    }

    #[test]
    fn too_fast_loses_steps() {
        let d = Drive { speed: 120.0, accel: 600.0, ..Default::default() };
        let mut a = Axis::default();
        a.run(&d, 2.0, 0.0, 9.0, 3.0, &mut vec![]);
        assert!(a.lost > 10);
        assert!((a.count - a.motor).abs() > 0.01);
        a.home();
        a.run(&d, 0.5, 0.0, 9.0, 0.0, &mut vec![]);
        assert!((a.count - a.motor).abs() < 1e-3);
    }
}
