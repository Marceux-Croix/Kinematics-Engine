//! Motors that count their steps: open-loop steppers behind the `MotorBus` interface.
//!
//! Such a motor has no sensor. Its position is the number of the steps that were sent. When
//! something blocks it or the load is too large, the rotor stays behind, and it falls back into the
//! magnetic field a whole number of cycles (4 full steps each) later. The count does not show it:
//! from then on it is off by that angle.
//!
//! The rotor itself is the usual simulated motor. This bus only keeps the count, so a normal
//! simulated motor does not change.

use crate::{Readings, SimMotorBus, SimWorld, bus::range, motor::MOVING};
use device::{DeviceError, MotorBus, MotorId, MotorInfo, MotorState};
use std::{f64::consts::TAU, time::Duration};

/// A motor that did not begin to turn after this time is held.
const HELD: Duration = Duration::from_millis(100);

/// Steps that a motor loses at a chosen moment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slip {
    /// The number of the motor.
    pub motor: usize,
    /// It loses them when it gets its goal with this number. The first goal has number 0.
    pub goal: usize,
    /// So many cycles of 4 full steps. With a positive number, the motor stands below its count.
    pub cycles: i32,
}

/// How the simulated steppers lose steps. A motor that something blocks always loses them.
#[derive(Clone, Debug, PartialEq)]
pub struct Stepping {
    /// Turn of the output for 4 full steps, in radians. It is smaller behind a gearbox.
    pub cycle: f64,
    /// Steps that are lost at chosen moments.
    pub slips: Vec<Slip>,
    /// With more load than this while it turns, a motor loses one cycle in each move. A fraction of
    /// rated torque.
    pub strongest: Option<f64>,
}

impl Stepping {
    /// Motors with 200 steps for a turn that drive the joint through a gearbox with this ratio.
    pub fn geared(ratio: f64) -> Self {
        Self {
            cycle: TAU / 50.0 / ratio,
            slips: vec![],
            strongest: None,
        }
    }

    /// The steppers with this name, for a start option: "steps" (200 steps for a turn, no
    /// gearbox), or "steps:<motor>:<goal>:<cycles>" for one that loses steps at that goal.
    pub fn by_name(name: &str) -> Option<Self> {
        let mut stepping = Self::geared(1.0);
        if name != "steps" {
            let mut numbers = name.strip_prefix("steps:")?.split(':');
            let slip = Slip {
                motor: numbers.next()?.parse().ok()?,
                goal: numbers.next()?.parse().ok()?,
                cycles: numbers.next()?.parse().ok()?,
            };
            stepping.slips = numbers.next().is_none().then(|| vec![slip])?;
        }
        Some(stepping)
    }
}

/// The count of one motor.
struct Count {
    /// Where the steps that were sent lead.
    goal: f64,
    /// When the goal came, and how many came before it.
    since: Duration,
    goals: usize,
    /// How far the count is ahead of the rotor.
    lost: f64,
    /// Whether the load already took steps in this move.
    was_overloaded: bool,
}

/// The motors of a simulated world as open-loop steppers.
pub struct SteppingBus {
    world: SimWorld,
    motors: SimMotorBus,
    stepping: Stepping,
    counts: Vec<Count>,
}

impl SteppingBus {
    /// Makes the motor interface of `world`. The counts begin at the true positions.
    pub fn new(world: SimWorld, stepping: Stepping) -> Self {
        let count = |motor: usize| Count {
            goal: world.with_servo(motor, |servo| servo.position),
            since: world.clock().now(),
            goals: 0,
            lost: 0.0,
            was_overloaded: false,
        };
        let counts = (0..world.design().mechanism.actuators.len()).map(count);
        Self {
            counts: counts.collect(),
            motors: SimMotorBus::with_readings(world.clone(), Readings::nothing()),
            world,
            stepping,
        }
    }

    /// How far the count of each motor is ahead of the true position, in radians. The learning code
    /// must never use it.
    pub fn lost(&self) -> Vec<f64> {
        self.counts.iter().map(|count| count.lost).collect()
    }

    fn index(&self, id: &MotorId) -> Result<usize, DeviceError> {
        let index = self.world.servo_index(&id.0);
        index.ok_or_else(|| DeviceError::UnknownMotor(id.0.clone()))
    }

    /// Lets the rotor stand this many cycles farther behind its count.
    fn lose(&mut self, motor: usize, cycles: f64) {
        let angle = cycles * self.stepping.cycle;
        let count = &mut self.counts[motor];
        count.lost += angle;
        let goal = count.goal - count.lost;
        self.world.with_servo(motor, |servo| servo.goal = goal);
    }

    /// The count of a motor now. A rotor that is held or overloaded loses steps first.
    fn count(&mut self, motor: usize) -> f64 {
        let servo = self.world.with_servo(motor, |servo| servo.clone());
        let is_turning = servo.velocity.abs() > MOVING;
        let count = &mut self.counts[motor];
        if is_turning {
            let is_too_much = |most| servo.load.abs() > most;
            if self.stepping.strongest.is_some_and(is_too_much) && !count.was_overloaded {
                count.was_overloaded = true;
                self.lose(motor, servo.velocity.signum());
            }
            return servo.position + self.counts[motor].lost;
        }
        if self.world.clock().now().saturating_sub(count.since) < HELD {
            return servo.position + count.lost;
        }
        let behind = ((servo.goal - servo.position) / self.stepping.cycle).round();
        if behind != 0.0 {
            self.lose(motor, behind);
        }
        self.counts[motor].goal
    }
}

impl MotorBus for SteppingBus {
    fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
        let mut motors = self.motors.scan()?;
        for motor in &mut motors {
            motor.model = "simulated stepper".into();
            motor.counts_position = true;
        }
        Ok(motors)
    }

    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
        let count = self.count(self.index(id)?);
        Ok(MotorState {
            position: Some(count),
            ..self.motors.read(id)?
        })
    }

    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError> {
        let motor = self.index(id)?;
        if !position.is_finite() {
            return Err(DeviceError::InvalidGoal(id.0.clone()));
        }
        // Steps that the last move lost are lost before the next one begins.
        self.count(motor);
        let [low, high] = range(&self.world, motor);
        let now = self.world.clock().now();
        let count = &mut self.counts[motor];
        let goal = position.clamp(low, high);
        if goal != count.goal {
            (count.goal, count.since, count.was_overloaded) = (goal, now, false);
        }
        let number = count.goals;
        count.goals += 1;
        let slips = self.stepping.slips.iter();
        let own = slips.filter(|slip| slip.motor == motor && slip.goal == number);
        let cycles: i32 = own.map(|slip| slip.cycles).sum();
        self.lose(motor, f64::from(cycles));
        Ok(())
    }

    fn set_caps(&mut self, id: &MotorId, speed: f64, torque: f64) -> Result<(), DeviceError> {
        self.motors.set_caps(id, speed, torque)
    }

    fn set_torque(&mut self, id: &MotorId, on: bool) -> Result<(), DeviceError> {
        let motor = self.index(id)?;
        self.motors.set_torque(id, on)?;
        let place = self.world.with_servo(motor, |servo| servo.position);
        self.counts[motor].goal = place + self.counts[motor].lost;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Clock, desktop_arm};

    /// Sends one motor of the test arm to each goal, and returns the bus with what the motor then
    /// says and where it really stands.
    fn drive(stepping: Stepping, goals: &[f64]) -> (SteppingBus, f64, f64) {
        let world = SimWorld::new(desktop_arm(), Clock::manual());
        let mut bus = SteppingBus::new(world.clone(), stepping);
        let id = bus.scan().unwrap()[1].id.clone();
        for goal in goals {
            bus.set_goal(&id, *goal).unwrap();
            for _ in 0..200 {
                world.clock().wait(Duration::from_millis(20));
                bus.read(&id).unwrap();
            }
        }
        let told = bus.read(&id).unwrap().position.unwrap();
        let place = world.with_servo(1, |servo| servo.position);
        (bus, told, place)
    }

    #[test]
    fn it_keeps_the_contract_of_a_motor_bus() {
        let world = SimWorld::new(desktop_arm(), Clock::manual());
        let clock = world.clock().clone();
        let mut bus = SteppingBus::new(world, Stepping::geared(1.0));
        device::conformance::check_motor_bus(&mut bus, |time| clock.wait(time));
        let motors = bus.scan().unwrap();
        assert!(motors.iter().all(|m| m.counts_position && !m.reports_load));
    }

    #[test]
    fn without_a_slip_the_count_is_right() {
        let (bus, told, place) = drive(Stepping::geared(1.0), &[0.3, -0.2]);
        assert_eq!(told, -0.2);
        assert!((place - told).abs() < 1e-3, "{place}");
        assert!(bus.lost().iter().all(|lost| *lost == 0.0));
    }

    #[test]
    fn a_chosen_slip_moves_the_rotor_and_not_the_count() {
        let mut stepping = Stepping::geared(2.0);
        let slip = |goal, cycles| Slip {
            motor: 1,
            goal,
            cycles,
        };
        stepping.slips = vec![slip(1, 3), slip(2, -1)];
        let (_, told, place) = drive(stepping, &[0.3, 0.1, 0.2]);
        assert_eq!(told, 0.2);
        assert!((told - place - 2.0 * TAU / 100.0).abs() < 1e-3, "{place}");
    }

    #[test]
    fn a_blocked_motor_goes_on_counting_in_whole_cycles() {
        let world = SimWorld::new(desktop_arm(), Clock::manual());
        let end = world.design().mechanism.joints[1].range.value[1];
        let (bus, told, _) = drive(Stepping::geared(1.0), &[end + 0.6]);
        assert_eq!(told, end + 0.6);
        let place = bus.world.truth().joints[1];
        // The stops of this joint are alike on both sides, and its motor turns the other way.
        assert!((place + end).abs() < 0.01, "{place} at {end}");
        let cycles = bus.lost()[1] / (TAU / 50.0);
        assert!(
            cycles.abs() > 2.0 && (cycles - cycles.round()).abs() < 1e-9,
            "{cycles} cycles"
        );
    }

    #[test]
    fn a_motor_with_too_much_load_loses_one_cycle_in_a_move() {
        let lost = |strongest| {
            let mut stepping = Stepping::geared(1.0);
            stepping.strongest = Some(strongest);
            drive(stepping, &[0.4]).0.lost()[1]
        };
        assert!((lost(0.01).abs() - TAU / 50.0).abs() < 1e-9);
        assert_eq!(lost(1.0), 0.0);
    }

    #[test]
    fn steppers_have_a_name_for_the_start_option() {
        assert_eq!(Stepping::by_name("steps"), Some(Stepping::geared(1.0)));
        let slip = Slip {
            motor: 1,
            goal: 40,
            cycles: -2,
        };
        assert_eq!(Stepping::by_name("steps:1:40:-2").unwrap().slips, [slip]);
        for wrong in ["load", "steps:", "steps:1:2", "steps:1:2:3:4"] {
            assert_eq!(Stepping::by_name(wrong), None, "{wrong}");
        }
    }
}
