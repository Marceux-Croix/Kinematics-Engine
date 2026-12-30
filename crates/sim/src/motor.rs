//! The behavior of one position-controlled servo.

/// How fast the servo changes speed, in radians per second squared.
const ACCELERATION: f64 = 20.0;
/// Speed asked for per radian of position error.
const POSITION_GAIN: f64 = 12.0;
/// Fraction of rated torque per radian of position error.
const STIFFNESS: f64 = 8.0;
/// Speed of a servo that is pushed beyond its torque, for each fraction of rated
/// torque.
const SLIP: f64 = 4.0;
/// Fraction of rated torque lost to friction while turning.
pub const FRICTION: f64 = 0.06;

/// Speed, in radians per second, below which a motor counts as at rest.
pub const MOVING: f64 = 1e-3;

/// The state of one simulated servo (a motor that goes to a commanded position). Angles
/// are in radians.
#[derive(Clone, Debug)]
pub struct Servo {
    pub position: f64,
    pub velocity: f64,
    pub goal: f64,
    /// Present effort as a fraction of rated torque (the turning force that it can hold).
    pub load: f64,
    pub temperature: f64,
    /// Most speed that it may use, in radians per second.
    pub speed_cap: f64,
    /// Most torque that it may use, as a fraction of rated torque.
    pub torque_cap: f64,
    pub torque_on: bool,
    /// Push of a hand, as a fraction of rated torque.
    pub push: f64,
    /// Direction of the last motion: -1, 1, or 0 before the first. Static friction at rest
    /// points this way.
    pub direction: f64,
    /// Torque that does not turn the motor yet, as a fraction of rated torque.
    pub sticking: f64,
}

impl Servo {
    /// Makes a servo at rest at `position`, with torque on.
    pub fn at(position: f64) -> Self {
        Self {
            position,
            velocity: 0.0,
            goal: position,
            load: 0.0,
            temperature: 25.0,
            speed_cap: 1.0,
            torque_cap: 1.0,
            torque_on: true,
            push: 0.0,
            direction: 0.0,
            sticking: 0.0,
        }
    }

    /// Moves for `dt` seconds. `holding` is the torque needed against gravity and
    /// `stops` the mechanical ends of travel, both seen from the motor.
    pub fn step(&mut self, dt: f64, holding: f64, stops: [f64; 2]) {
        if !self.torque_on {
            self.velocity = 0.0;
            self.load = 0.0;
            self.cool(dt);
            return;
        }
        // A push moves the servo off its goal. Beyond its torque it gives way.
        let spare = (self.torque_cap - holding.abs()).max(0.0);
        let excess = (self.push.abs() - spare).max(0.0) * self.push.signum();
        let goal = self.goal + self.push / STIFFNESS;
        let away = goal - self.position;
        let short = away.clamp(-self.sticking / STIFFNESS, self.sticking / STIFFNESS);
        let wanted =
            (POSITION_GAIN * (away - short)).clamp(-self.speed_cap, self.speed_cap) + SLIP * excess;
        let change = ACCELERATION * dt;
        self.velocity += (wanted - self.velocity).clamp(-change, change);

        let next = self.position + self.velocity * dt;
        let turning = self.velocity.abs() > MOVING;
        if turning {
            self.direction = self.velocity.signum();
        }
        let friction = if turning {
            FRICTION * self.velocity.signum()
        } else {
            0.0
        };
        let blocked = next < stops[0] || next > stops[1];
        let effort = if blocked {
            holding + STIFFNESS * (self.goal - self.position)
        } else {
            holding + friction - self.push
        };
        self.load = effort.clamp(-self.torque_cap, self.torque_cap);
        self.position = next.clamp(stops[0], stops[1]);
        if blocked {
            self.velocity = 0.0;
        }
        self.cool(dt);
    }

    /// Changes the temperature for `dt` seconds: load heats it, and it cools toward 25
    /// degrees Celsius.
    fn cool(&mut self, dt: f64) {
        let heating = 1.5 * self.load * self.load;
        self.temperature += dt * (heating - 0.02 * (self.temperature - 25.0));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(servo: &mut Servo, seconds: f64, stops: [f64; 2]) {
        for _ in 0..(seconds / 0.002) as usize {
            servo.step(0.002, 0.0, stops);
        }
    }

    #[test]
    fn reaches_its_goal_without_passing_the_speed_cap() {
        let mut servo = Servo::at(0.0);
        servo.speed_cap = 0.5;
        servo.goal = 0.4;
        run(&mut servo, 0.4, [-1.0, 1.0]);
        assert!(servo.position < 0.2);
        run(&mut servo, 2.0, [-1.0, 1.0]);
        assert!((servo.position - 0.4).abs() < 1e-3);
    }

    #[test]
    fn a_stop_blocks_motion_and_raises_the_load() {
        let mut servo = Servo::at(0.0);
        servo.torque_cap = 0.3;
        servo.goal = 0.5;
        run(&mut servo, 2.0, [-0.2, 0.2]);
        assert_eq!(servo.position, 0.2);
        assert_eq!(servo.load, 0.3);
    }

    #[test]
    fn a_motor_that_sticks_stays_a_little_short_of_its_goal() {
        let mut servo = Servo::at(0.0);
        servo.sticking = 0.04;
        servo.goal = 0.4;
        run(&mut servo, 3.0, [-1.0, 1.0]);
        assert!((servo.position - 0.395).abs() < 1e-3, "{}", servo.position);
    }

    #[test]
    fn sustained_load_heats_the_motor() {
        let mut servo = Servo::at(0.0);
        servo.goal = 0.5;
        run(&mut servo, 30.0, [-0.2, 0.2]);
        assert!(servo.temperature > 45.0);
    }
}
