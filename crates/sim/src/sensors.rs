//! What the simulated motors report about their effort: load and electrical power.
//!
//! The values of `Readings::exact_load` change nothing: the load is the true one and there is
//! no power. The other choices give readings as cheap hardware does, with static friction,
//! noise and coarse steps.

use crate::motor::{FRICTION, MOVING, Servo};
use rand::{RngExt, SeedableRng, rngs::StdRng};

/// How a simulated driver uses electricity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PowerMeter {
    /// A servo that draws current in proportion to its torque. Its heat grows with the square
    /// of the torque.
    Servo,
    /// A stepper motor with a constant-current driver. Its heat is the same at rest and in
    /// motion, whatever it carries.
    Stepper,
}

/// What the motors of a simulated machine report.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Readings {
    pub load: bool,
    pub power: Option<PowerMeter>,
    /// Static friction that stays in the load reading at rest, as a fraction of rated torque.
    /// It points the way that the motor turned last.
    pub rest_friction: f64,
    /// Standard deviation of the load reading, and the step between two values that it can
    /// give. Both as a fraction of rated torque.
    pub load_noise: f64,
    pub load_step: f64,
    /// The step between two positions that the motor can report, in radians. Zero is exact.
    pub position_step: f64,
    /// Seed of the noise, so that a run can be repeated.
    pub seed: u64,
}

/// Power that the electronics take, in watts for each newton meter of rated torque.
const IDLE: f64 = 0.2;
/// Heat at rated torque, in watts for each newton meter of rated torque.
const HEAT: f64 = 2.0;
/// Share of the electrical power that becomes work, and the other way around.
const EFFICIENCY: f64 = 0.85;
/// How much more friction there is in the positive direction than in the negative one.
const UNEVEN: f64 = 0.1;
/// Noise and step of the power reading, in watts for each newton meter of rated torque.
const POWER_NOISE: f64 = 0.02;
const POWER_STEP: f64 = 0.03;

impl Readings {
    /// The true load and nothing else.
    pub fn exact_load() -> Self {
        Self {
            load: true,
            power: None,
            rest_friction: 0.0,
            load_noise: 0.0,
            load_step: 0.0,
            position_step: 0.0,
            seed: 0,
        }
    }

    /// A load reading as a hobby servo gives it.
    pub fn cheap_load() -> Self {
        Self {
            rest_friction: 0.04,
            load_noise: 0.004,
            load_step: 0.001,
            ..Self::exact_load()
        }
    }

    /// Electrical power and no load.
    pub fn power(meter: PowerMeter) -> Self {
        Self {
            load: false,
            power: Some(meter),
            ..Self::cheap_load()
        }
    }

    /// The readings with this name, for a start option: "load" (exact), "cheap-load",
    /// "servo-power", "stepper-power" or "none".
    pub fn by_name(name: &str) -> Option<Self> {
        Some(match name {
            "load" => Self::exact_load(),
            "cheap-load" => Self::cheap_load(),
            "servo-power" => Self::power(PowerMeter::Servo),
            "stepper-power" => Self::power(PowerMeter::Stepper),
            "none" => Self::nothing(),
            _ => return None,
        })
    }

    /// Neither load nor power.
    pub fn nothing() -> Self {
        Self {
            load: false,
            ..Self::exact_load()
        }
    }
}

/// The readings of one simulated bus, with the state of its noise.
pub(crate) struct Sensors {
    readings: Readings,
    noise: StdRng,
}

impl Sensors {
    pub fn new(readings: Readings) -> Self {
        Self {
            readings,
            noise: StdRng::seed_from_u64(readings.seed),
        }
    }

    pub fn reports_load(&self) -> bool {
        self.readings.load
    }

    pub fn position(&self, servo: &Servo) -> f64 {
        match self.readings.position_step {
            step if step > 0.0 => (servo.position / step).round() * step,
            _ => servo.position,
        }
    }

    pub fn load(&mut self, servo: &Servo) -> Option<f64> {
        if !self.readings.load {
            return None;
        }
        let resting = servo.torque_on && servo.velocity.abs() <= MOVING;
        let stuck = if resting {
            self.readings.rest_friction * servo.direction
        } else {
            0.0
        };
        let value = servo.load + stuck;
        Some(self.coarse(value, self.readings.load_noise, self.readings.load_step))
    }

    /// Power of a motor whose rated torque is `rated` newton meters.
    pub fn power(&mut self, servo: &Servo, rated: f64) -> Option<f64> {
        let meter = self.readings.power?;
        let moving = servo.velocity.abs() > MOVING;
        let extra = if moving { FRICTION * UNEVEN } else { 0.0 };
        let effort = if servo.torque_on {
            servo.load + extra
        } else {
            0.0
        };
        let heat = match meter {
            PowerMeter::Servo => HEAT * effort * effort,
            PowerMeter::Stepper => HEAT,
        };
        let work = effort * servo.velocity;
        let drawn = if work > 0.0 {
            work / EFFICIENCY
        } else {
            work * EFFICIENCY
        };
        let value = rated * (IDLE + heat + drawn);
        Some(self.coarse(value, rated * POWER_NOISE, rated * POWER_STEP))
    }

    /// Adds noise of this standard deviation, then rounds to the step.
    fn coarse(&mut self, value: f64, deviation: f64, step: f64) -> f64 {
        let mut value = value;
        if deviation > 0.0 {
            // The sum of 12 even random numbers is close to a bell curve of deviation 1.
            let bell: f64 = (0..12).map(|_| self.noise.random::<f64>()).sum::<f64>() - 6.0;
            value += deviation * bell;
        }
        if step > 0.0 {
            value = (value / step).round() * step;
        }
        value
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn moving(load: f64, velocity: f64) -> Servo {
        let mut servo = Servo::at(0.0);
        servo.load = load;
        servo.velocity = velocity;
        servo.direction = velocity.signum();
        servo
    }

    fn mean(sensors: &mut Sensors, servo: &Servo) -> f64 {
        (0..4000)
            .map(|_| sensors.power(servo, 10.0).unwrap())
            .sum::<f64>()
            / 4000.0
    }

    #[test]
    fn the_exact_load_is_the_true_one_and_there_is_no_power() {
        let mut sensors = Sensors::new(Readings::exact_load());
        let servo = moving(0.3, 0.0);
        assert_eq!(sensors.load(&servo), Some(0.3));
        assert_eq!(sensors.power(&servo, 10.0), None);
        assert_eq!(Sensors::new(Readings::nothing()).load(&servo), None);
    }

    #[test]
    fn a_position_comes_in_steps_when_the_motor_has_them() {
        let mut readings = Readings::exact_load();
        assert_eq!(Sensors::new(readings).position(&Servo::at(0.34)), 0.34);
        readings.position_step = 0.25;
        assert_eq!(Sensors::new(readings).position(&Servo::at(0.34)), 0.25);
    }

    #[test]
    fn static_friction_points_the_way_of_the_last_motion() {
        let mut sensors = Sensors::new(Readings {
            load_noise: 0.0,
            ..Readings::cheap_load()
        });
        let mut servo = moving(0.3, 0.0);
        servo.direction = -1.0;
        assert!((sensors.load(&servo).unwrap() - 0.26).abs() < 1e-9);
    }

    /// A stepper at rest shows nothing of its load, and a servo does.
    #[test]
    fn only_the_servo_shows_its_load_at_rest() {
        for (meter, shows) in [(PowerMeter::Servo, true), (PowerMeter::Stepper, false)] {
            let mut sensors = Sensors::new(Readings::power(meter));
            let light = mean(&mut sensors, &moving(0.0, 0.0));
            let heavy = mean(&mut sensors, &moving(0.5, 0.0));
            assert_eq!((heavy - light).abs() > 1.0, shows, "{meter:?}");
        }
    }

    #[test]
    fn a_stepper_shows_its_load_while_it_lifts() {
        let mut sensors = Sensors::new(Readings::power(PowerMeter::Stepper));
        let up = mean(&mut sensors, &moving(0.56, 0.4));
        let down = mean(&mut sensors, &moving(0.44, -0.4));
        // Half the difference over the speed is near the 5 newton meters of weight.
        let torque = (up - down) / 2.0 / 0.4;
        assert!((torque - 5.0).abs() < 0.3, "{torque}");
    }
}
