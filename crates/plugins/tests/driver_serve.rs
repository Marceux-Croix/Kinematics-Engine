//! The program side of a driver.

use device::{
    DeviceError, InputBus, InputInfo, MotorBus, MotorId, MotorInfo, MotorState, OutputBus,
    OutputInfo, Reading,
};
use plugins::{Answer, Call, serve_driver};
use sim::{Clock, HEATER, SimChannels, SimMotorBus, SimWorld, desktop_arm};

/// Simulated motors and channels as one set of devices, which keeps what was set.
struct Rig {
    motors: SimMotorBus,
    channels: SimChannels,
    heater: Vec<f64>,
}

impl MotorBus for Rig {
    fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
        self.motors.scan()
    }
    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
        self.motors.read(id)
    }
    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError> {
        self.motors.set_goal(id, position)
    }
    fn set_caps(&mut self, id: &MotorId, speed: f64, torque: f64) -> Result<(), DeviceError> {
        self.motors.set_caps(id, speed, torque)
    }
    fn set_torque(&mut self, id: &MotorId, on: bool) -> Result<(), DeviceError> {
        self.motors.set_torque(id, on)
    }
}

impl OutputBus for Rig {
    fn outputs(&mut self) -> Result<Vec<OutputInfo>, DeviceError> {
        self.channels.outputs()
    }
    fn set_output(&mut self, id: &str, value: f64) -> Result<(), DeviceError> {
        self.heater.push(value);
        self.channels.set_output(id, value)
    }
}

impl InputBus for Rig {
    fn inputs(&mut self) -> Result<Vec<InputInfo>, DeviceError> {
        self.channels.inputs()
    }
    fn read_input(&mut self, id: &str) -> Result<Reading, DeviceError> {
        self.channels.read_input(id)
    }
}

#[test]
fn every_output_rests_when_the_caller_goes_away() {
    let clock = Clock::manual();
    let mut rig = Rig {
        motors: SimMotorBus::new(SimWorld::new(desktop_arm(), clock.clone())),
        channels: SimChannels::new(clock),
        heater: vec![],
    };
    let calls = [
        Call::SetOutput {
            output: HEATER.into(),
            value: 0.7,
        },
        Call::ReadInput {
            input: "nothing".into(),
        },
    ];
    let lines: String = calls
        .iter()
        .map(|call| serde_json::to_string(call).unwrap() + "\n")
        .collect();
    let mut said = vec![];
    serve_driver(&mut rig, lines.as_bytes(), &mut said).unwrap();
    assert_eq!(rig.heater, [0.7, 0.0]);
    let answers: Vec<Answer> = String::from_utf8(said)
        .unwrap()
        .lines()
        .map(|line| serde_json::from_str(line).unwrap())
        .collect();
    assert_eq!(answers[0], Answer::Done);
    assert!(matches!(answers[1], Answer::Failed(_)));
}
