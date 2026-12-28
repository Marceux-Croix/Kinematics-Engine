//! Reads the motors 50 times a second and passes on the joint goals.

use crate::protocol::{ArmState, FromWindow};
use device::{DeviceError, MotorBus, MotorId, MotorInfo, MotorState};
use mechanism::{JointId, Mechanism};
use std::{
    sync::mpsc,
    thread,
    time::{Duration, Instant},
};
use tokio::sync::watch;

const CYCLE: Duration = Duration::from_millis(20);
const SPEED_CAP: f64 = 1.5;
const TORQUE_CAP: f64 = 0.8;

#[derive(Clone)]
pub struct Control {
    pub model: Option<Mechanism>,
    pub motors: Vec<MotorInfo>,
    pub state: watch::Receiver<ArmState>,
    pub commands: mpsc::Sender<FromWindow>,
}

pub fn start(mut bus: Box<dyn MotorBus>, model: Option<Mechanism>) -> anyhow::Result<Control> {
    let motors = bus.scan()?;
    let mut arm = Arm::new(bus, motors.clone(), model.clone())?;
    let (publish, state) = watch::channel(ArmState::default());
    let (commands, received) = mpsc::channel();
    thread::Builder::new()
        .name("control".into())
        .spawn(move || {
            let mut next = Instant::now();
            loop {
                for command in received.try_iter() {
                    arm.obey(command);
                }
                if publish.send(arm.cycle()).is_err() {
                    return;
                }
                next = (next + CYCLE).max(Instant::now());
                thread::sleep(next - Instant::now());
            }
        })?;
    Ok(Control {
        model,
        motors,
        state,
        commands,
    })
}

struct Arm {
    bus: Box<dyn MotorBus>,
    motors: Vec<MotorInfo>,
    model: Option<Mechanism>,
    goals: Vec<Option<f64>>,
    stopped: bool,
    fault: Option<String>,
}

impl Arm {
    fn new(
        mut bus: Box<dyn MotorBus>,
        motors: Vec<MotorInfo>,
        model: Option<Mechanism>,
    ) -> Result<Self, DeviceError> {
        for motor in &motors {
            bus.set_caps(&motor.id, SPEED_CAP.min(motor.max_speed), TORQUE_CAP)?;
        }
        let goals = vec![None; model.as_ref().map_or(0, |model| model.joints.len())];
        Ok(Self {
            bus,
            motors,
            model,
            goals,
            stopped: false,
            fault: None,
        })
    }

    fn obey(&mut self, command: FromWindow) {
        let result = match command {
            FromWindow::SetJoint { joint, position } => self.set_joint(joint, position),
            FromWindow::Stop => self.stop(),
            FromWindow::Resume => {
                self.stopped = false;
                self.fault = None;
                Ok(())
            }
        };
        self.note(result);
    }

    /// Ignores goals while stopped, and keeps goals inside the joint's range.
    fn set_joint(&mut self, joint: usize, position: f64) -> Result<(), DeviceError> {
        let Some(model) = &self.model else {
            return Ok(());
        };
        if self.stopped || !position.is_finite() || joint >= model.joints.len() {
            return Ok(());
        }
        let [low, high] = model.joints[joint].range.value;
        let position = position.clamp(low, high);
        let Some((motor, goal)) = model.actuation.motor_goal(JointId(joint), position) else {
            return Ok(());
        };
        self.goals[joint] = Some(position);
        self.bus.set_goal(&MotorId(motor.0), goal)
    }

    /// Holds every motor where it is. Every motor is told, even after a failure.
    fn stop(&mut self) -> Result<(), DeviceError> {
        self.stopped = true;
        self.goals.fill(None);
        let mut result = Ok(());
        for motor in &self.motors {
            let held = self.bus.read(&motor.id).and_then(|state| {
                let position = state.position.unwrap_or_default();
                self.bus.set_goal(&motor.id, position)
            });
            result = result.and(held);
        }
        result
    }

    fn cycle(&mut self) -> ArmState {
        let read: Result<Vec<MotorState>, _> =
            self.motors.iter().map(|m| self.bus.read(&m.id)).collect();
        let motors = match read {
            Ok(motors) => motors,
            Err(error) => {
                if !self.stopped {
                    let _ = self.stop();
                }
                self.note(Err(error));
                vec![]
            }
        };
        let position_of = |address: &mechanism::MotorAddress| {
            motors.iter().find(|m| m.id.0 == address.0)?.position
        };
        let joints = self.model.iter().flat_map(|model| {
            (0..model.joints.len())
                .map(|joint| model.actuation.joint_position(JointId(joint), position_of))
        });
        ArmState {
            joints: joints.collect(),
            goals: self.goals.clone(),
            stopped: self.stopped,
            fault: self.fault.clone(),
            motors,
        }
    }

    fn note(&mut self, result: Result<(), DeviceError>) {
        if let Err(error) = result {
            self.fault = Some(error.to_string());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim::{Clock, SimMotorBus, SimWorld, desktop_arm};

    fn arm() -> (Arm, SimWorld) {
        let world = SimWorld::new(desktop_arm(), Clock::manual());
        let mut bus = SimMotorBus::new(world.clone());
        let motors = bus.scan().unwrap();
        let model = Some(world.design().mechanism.clone());
        (Arm::new(Box::new(bus), motors, model).unwrap(), world)
    }

    fn run(arm: &mut Arm, world: &SimWorld, cycles: usize) -> ArmState {
        for _ in 0..cycles {
            world.clock().wait(CYCLE);
            arm.cycle();
        }
        arm.cycle()
    }

    fn set(joint: usize, position: f64) -> FromWindow {
        FromWindow::SetJoint { joint, position }
    }

    #[test]
    fn a_joint_goes_where_it_is_told_through_a_reversed_motor() {
        let (mut arm, world) = arm();
        arm.obey(set(1, -0.4));
        let state = run(&mut arm, &world, 150);
        assert!((state.joints[1].unwrap() + 0.4).abs() < 1e-2);
        assert!((world.truth().joints[1] + 0.4).abs() < 1e-2);
    }

    #[test]
    fn a_goal_past_the_range_is_held_at_the_range() {
        let (mut arm, _world) = arm();
        arm.obey(set(4, 99.0));
        assert_eq!(arm.goals[4], Some(std::f64::consts::FRAC_PI_2));
    }

    #[test]
    fn stop_holds_the_arm_and_ignores_goals_until_resume() {
        let (mut arm, world) = arm();
        arm.obey(set(0, 2.0));
        run(&mut arm, &world, 10);
        arm.obey(FromWindow::Stop);
        run(&mut arm, &world, 25);
        let held = world.truth().joints[0];
        arm.obey(set(0, 2.0));
        run(&mut arm, &world, 50);
        assert!((world.truth().joints[0] - held).abs() < 1e-2);
        arm.obey(FromWindow::Resume);
        arm.obey(set(0, 2.0));
        run(&mut arm, &world, 150);
        assert!((world.truth().joints[0] - 2.0).abs() < 1e-2);
    }

    /// A bus that is not the simulator, to show that control does not care.
    struct Unplugged;

    impl MotorBus for Unplugged {
        fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
            Ok(vec![])
        }
        fn read(&mut self, _: &MotorId) -> Result<MotorState, DeviceError> {
            Err(DeviceError::Lost("the cable is out".into()))
        }
        fn set_goal(&mut self, _: &MotorId, _: f64) -> Result<(), DeviceError> {
            Err(DeviceError::Lost("the cable is out".into()))
        }
        fn set_caps(&mut self, _: &MotorId, _: f64, _: f64) -> Result<(), DeviceError> {
            Ok(())
        }
        fn set_torque(&mut self, _: &MotorId, _: bool) -> Result<(), DeviceError> {
            Ok(())
        }
    }

    #[test]
    fn a_lost_motor_stops_the_arm_and_says_why() {
        let (arm, _world) = arm();
        let mut arm = Arm::new(Box::new(Unplugged), arm.motors, arm.model).unwrap();
        let state = arm.cycle();
        assert!(state.stopped);
        assert!(arm.cycle().fault.unwrap().contains("the cable is out"));
    }
}
