//! A driver plugin behind the device interfaces (`MotorBus`, `OutputBus`, `InputBus`). The driver
//! is not trusted: its facts are checked, and after it fails to answer it is not asked again.

use crate::{
    interface::{Answer, Call, Inventory, Kind, Motor},
    manifest::Manifest,
    runner::{Fault, Runner, load},
};
use device::{
    DeviceError, InputBus, InputInfo, MotorBus, MotorId, MotorInfo, MotorState, OutputBus,
    OutputInfo, Reading,
};
use std::{
    collections::HashSet,
    path::Path,
    sync::{Arc, Mutex},
    time::Duration,
};

/// Longest time for one answer while the machine runs. The safety process waits for it, so it is
/// short.
const QUICK: Duration = Duration::from_millis(100);

/// The devices of one driver plugin. Clones share the driver.
#[derive(Clone)]
pub struct DriverBus {
    link: Arc<Mutex<Link>>,
    inventory: Arc<Inventory>,
}

/// The running driver.
struct Link {
    runner: Box<dyn Runner>,
    /// Why the driver failed. Once set, it is not asked any more.
    broken: Option<String>,
}

impl DriverBus {
    /// Loads a driver, asks it for its devices and checks its facts. `approved` tells whether the
    /// user approved this driver, which every driver needs, also one in a sandbox, because a driver
    /// can move the machine.
    pub fn load(folder: &Path, approved: bool) -> Result<Self, Fault> {
        let manifest = Manifest::read(folder)?;
        if manifest.kind != Kind::Driver {
            return Err(Fault::Nonsense("it is not a driver".into()));
        }
        if !approved {
            return Err(Fault::Unapproved);
        }
        let mut runner = load(folder, &manifest, approved)?;
        let answer = runner.call(&Call::Scan)?;
        let Answer::Inventory(inventory) = answer else {
            return Err(Fault::Nonsense("it does not list its devices".into()));
        };
        check(&inventory).map_err(Fault::Nonsense)?;
        runner.drive(QUICK);
        Ok(Self {
            link: Arc::new(Mutex::new(Link {
                runner,
                broken: None,
            })),
            inventory: Arc::new(inventory),
        })
    }

    /// Sends one call. A crash, timeout or wrong answer breaks the link for good. An
    /// `Answer::Failed` is an error of this call only. Both give `DeviceError::Lost`.
    fn ask(&self, call: Call) -> Result<Answer, DeviceError> {
        let mut link = self.link.lock().expect("no driver call panics");
        if let Some(reason) = &link.broken {
            return Err(DeviceError::Lost(reason.clone()));
        }
        let answer = link.runner.call(&call).and_then(|answer| {
            call.accepts(&answer, 0).map_err(Fault::Nonsense)?;
            Ok(answer)
        });
        match answer {
            Ok(Answer::Failed(reason)) => Err(DeviceError::Lost(reason)),
            Ok(answer) => Ok(answer),
            Err(fault) => {
                let reason = format!("the driver failed: {fault}");
                link.broken = Some(reason.clone());
                Err(DeviceError::Lost(reason))
            }
        }
    }

    /// Returns what the driver said about a motor. Fails with `DeviceError::UnknownMotor` when it
    /// listed no such motor.
    fn motor(&self, id: &MotorId) -> Result<&Motor, DeviceError> {
        let motor = self.inventory.motors.iter().find(|motor| motor.id == id.0);
        motor.ok_or_else(|| DeviceError::UnknownMotor(id.0.clone()))
    }
}

/// What the program relies on: each address once, and numbers that make sense.
fn check(inventory: &Inventory) -> Result<(), String> {
    let range = |low: f64, high: f64| low.is_finite() && high.is_finite() && low < high;
    let timing = |rate: f64, delay: f64| rate.is_finite() && rate > 0.0 && delay >= 0.0;
    let mut motors = HashSet::new();
    for motor in &inventory.motors {
        let speed = motor.max_speed.is_finite() && motor.max_speed > 0.0;
        if !motors.insert(&motor.id) || !range(motor.low, motor.high) || !speed {
            return Err(format!("its facts about motor {} are wrong", motor.id));
        }
    }
    let mut outputs = HashSet::new();
    for output in &inventory.outputs {
        let safe = (output.low..=output.high).contains(&output.safe);
        let good = range(output.low, output.high) && timing(output.rate, output.delay);
        if !outputs.insert(&output.id) || !good || !safe {
            return Err(format!("its facts about output {} are wrong", output.id));
        }
    }
    let mut inputs = HashSet::new();
    for input in &inventory.inputs {
        let good = range(input.low, input.high) && timing(input.rate, input.delay);
        if !inputs.insert(&input.id) || !good {
            return Err(format!("its facts about input {} are wrong", input.id));
        }
    }
    Ok(())
}

/// Converts the seconds of a driver to a `Duration`. Fails for a negative or too large number.
fn since_start(seconds: f64) -> Result<Duration, DeviceError> {
    Duration::try_from_secs_f64(seconds)
        .map_err(|_| DeviceError::Lost("the driver gave a time that makes no sense".into()))
}

/// Drops a value that is infinite or not a number.
fn finite(value: Option<f64>) -> Option<f64> {
    value.filter(|value| value.is_finite())
}

impl MotorBus for DriverBus {
    fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
        let motors = self.inventory.motors.iter();
        Ok(motors
            .map(|motor| MotorInfo {
                id: MotorId(motor.id.clone()),
                model: motor.model.clone(),
                range: [motor.low, motor.high],
                max_speed: motor.max_speed,
                reports_position: motor.reports_position,
                // Version 1 of the plugin interface has no word for a counted position.
                counts_position: false,
                reports_load: motor.reports_load,
            })
            .collect())
    }

    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
        self.motor(id)?;
        let motor = id.0.clone();
        let Answer::Motor(state) = self.ask(Call::ReadMotor { motor })? else {
            unreachable!("`accepts` lets no other answer pass");
        };
        Ok(MotorState {
            id: id.clone(),
            time: since_start(state.time)?,
            position: finite(state.position),
            velocity: finite(state.velocity),
            load: finite(state.load),
            temperature_celsius: finite(state.temperature_celsius),
            power_watts: None,
        })
    }

    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError> {
        let facts = self.motor(id)?;
        if !position.is_finite() {
            return Err(DeviceError::InvalidGoal(id.0.clone()));
        }
        let position = position.clamp(facts.low, facts.high);
        let motor = id.0.clone();
        self.ask(Call::SetGoal { motor, position }).map(drop)
    }

    fn set_caps(&mut self, id: &MotorId, speed: f64, torque: f64) -> Result<(), DeviceError> {
        self.motor(id)?;
        // JSON has no way to write such a number, and the driver would fail for good.
        if !speed.is_finite() || !torque.is_finite() {
            return Err(DeviceError::InvalidGoal(id.0.clone()));
        }
        let motor = id.0.clone();
        self.ask(Call::SetCaps {
            motor,
            speed,
            torque,
        })
        .map(drop)
    }

    fn set_torque(&mut self, id: &MotorId, on: bool) -> Result<(), DeviceError> {
        self.motor(id)?;
        let motor = id.0.clone();
        self.ask(Call::SetTorque { motor, on }).map(drop)
    }
}

impl OutputBus for DriverBus {
    fn outputs(&mut self) -> Result<Vec<OutputInfo>, DeviceError> {
        let outputs = self.inventory.outputs.iter();
        Ok(outputs
            .map(|output| OutputInfo {
                id: output.id.clone(),
                quantity: output.quantity.clone(),
                unit: output.unit.clone(),
                range: [output.low, output.high],
                safe: output.safe,
                rate: output.rate,
                delay: output.delay,
            })
            .collect())
    }

    fn set_output(&mut self, id: &str, value: f64) -> Result<(), DeviceError> {
        let output = self.inventory.outputs.iter().find(|o| o.id == id);
        let output = output.ok_or_else(|| DeviceError::UnknownChannel(id.into()))?;
        if !value.is_finite() {
            return Err(DeviceError::InvalidValue(id.into()));
        }
        let value = value.clamp(output.low, output.high);
        let output = id.into();
        self.ask(Call::SetOutput { output, value }).map(drop)
    }
}

impl InputBus for DriverBus {
    fn inputs(&mut self) -> Result<Vec<InputInfo>, DeviceError> {
        let inputs = self.inventory.inputs.iter();
        Ok(inputs
            .map(|input| InputInfo {
                id: input.id.clone(),
                quantity: input.quantity.clone(),
                unit: input.unit.clone(),
                range: [input.low, input.high],
                rate: input.rate,
                delay: input.delay,
            })
            .collect())
    }

    fn read_input(&mut self, id: &str) -> Result<Reading, DeviceError> {
        if !self.inventory.inputs.iter().any(|input| input.id == id) {
            return Err(DeviceError::UnknownChannel(id.into()));
        }
        let input = id.into();
        let Answer::Input(state) = self.ask(Call::ReadInput { input })? else {
            unreachable!("`accepts` lets no other answer pass");
        };
        Ok(Reading {
            id: id.into(),
            time: since_start(state.time)?,
            value: finite(state.value),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::interface::Output;

    fn inventory() -> Inventory {
        Inventory {
            motors: vec![Motor {
                id: "a".into(),
                model: "m".into(),
                low: -1.0,
                high: 1.0,
                max_speed: 1.0,
                reports_position: true,
                reports_load: true,
            }],
            outputs: vec![Output {
                id: "b".into(),
                quantity: "light".into(),
                unit: "fraction".into(),
                low: 0.0,
                high: 1.0,
                safe: 0.0,
                rate: 1.0,
                delay: 0.0,
            }],
            inputs: vec![],
        }
    }

    /// Keeps the calls that it gets.
    struct Listener(Arc<Mutex<Vec<Call>>>);

    impl Runner for Listener {
        fn call(&mut self, call: &Call) -> Result<Answer, Fault> {
            self.0.lock().unwrap().push(call.clone());
            Ok(Answer::Done)
        }
        fn drive(&mut self, _: Duration) {}
    }

    fn listened() -> (DriverBus, Arc<Mutex<Vec<Call>>>) {
        let calls = Arc::default();
        let runner = Box::new(Listener(Arc::clone(&calls)));
        let link = Link {
            runner,
            broken: None,
        };
        let bus = DriverBus {
            link: Arc::new(Mutex::new(link)),
            inventory: Arc::new(inventory()),
        };
        (bus, calls)
    }

    #[test]
    fn a_goal_outside_the_range_is_cut_to_it() {
        let (mut bus, calls) = listened();
        let id = MotorId("a".into());
        for goal in [5.0, -5.0, 0.4] {
            bus.set_goal(&id, goal).unwrap();
        }
        let calls = calls.lock().unwrap();
        let sent = calls.iter().map(|call| match call {
            Call::SetGoal { position, .. } => *position,
            other => panic!("{other:?}"),
        });
        assert_eq!(sent.collect::<Vec<_>>(), [1.0, -1.0, 0.4]);
    }

    #[test]
    fn caps_that_are_not_numbers_do_not_reach_the_driver() {
        let (mut bus, calls) = listened();
        let id = MotorId("a".into());
        let refused = Err(DeviceError::InvalidGoal("a".into()));
        assert_eq!(bus.set_caps(&id, f64::NAN, 0.5), refused);
        assert_eq!(bus.set_caps(&id, 0.5, f64::INFINITY), refused);
        assert!(calls.lock().unwrap().is_empty());
        assert_eq!(bus.set_caps(&id, 0.5, 0.5), Ok(()));
    }

    #[test]
    fn facts_that_make_no_sense_are_refused() {
        assert_eq!(check(&inventory()), Ok(()));
        let wrong: [fn(&mut Inventory); 5] = [
            |i| i.motors[0].high = f64::NAN,
            |i| i.motors[0].max_speed = 0.0,
            |i| i.motors.push(i.motors[0].clone()),
            |i| i.outputs[0].safe = 2.0,
            |i| i.outputs[0].rate = 0.0,
        ];
        for spoil in wrong {
            let mut facts = inventory();
            spoil(&mut facts);
            assert!(check(&facts).is_err(), "{facts:?}");
        }
    }
}
