//! The plugin side of a driver that runs as a program: it answers the calls of the interface with
//! the devices that it is given, so a driver in Rust only implements the `device` traits.

use crate::interface::{Answer, Call, Input, InputState, Inventory, Motor, MotorState, Output};
use device::{DeviceError, InputBus, MotorBus, MotorId, OutputBus};
use std::io::{self, BufRead, Write};

/// Answers calls until the input ends or a line cannot be read as a call. Then it puts every device
/// at rest, because nobody watches them any more.
pub fn serve_driver<D: MotorBus + OutputBus + InputBus>(
    devices: &mut D,
    input: impl BufRead,
    mut output: impl Write,
) -> io::Result<()> {
    let served = answer_all(devices, input, &mut output);
    rest(devices);
    served
}

/// Answers each call line. A device error becomes `Answer::Failed`.
fn answer_all<D: MotorBus + OutputBus + InputBus>(
    devices: &mut D,
    input: impl BufRead,
    output: &mut impl Write,
) -> io::Result<()> {
    for line in input.lines() {
        let call: Call = serde_json::from_str(&line?)?;
        let answer =
            answer(devices, call).unwrap_or_else(|error| Answer::Failed(error.to_string()));
        serde_json::to_writer(&mut *output, &answer)?;
        output.write_all(b"\n")?;
        output.flush()?;
    }
    Ok(())
}

/// Sets every output to its value at rest and tells every motor to hold where it is. Errors are
/// ignored, so that the other devices are still told.
fn rest<D: MotorBus + OutputBus>(devices: &mut D) {
    for output in devices.outputs().unwrap_or_default() {
        let _ = devices.set_output(&output.id, output.safe);
    }
    for motor in devices.scan().unwrap_or_default() {
        let here = devices
            .read(&motor.id)
            .ok()
            .and_then(|state| state.position);
        if let Some(position) = here {
            let _ = devices.set_goal(&motor.id, position);
        }
    }
}

/// Carries out one driver call on the devices.
fn answer<D: MotorBus + OutputBus + InputBus>(
    devices: &mut D,
    call: Call,
) -> Result<Answer, DeviceError> {
    Ok(match call {
        Call::Scan => Answer::Inventory(inventory(devices)?),
        Call::ReadMotor { motor } => {
            let state = devices.read(&MotorId(motor))?;
            Answer::Motor(MotorState {
                time: state.time.as_secs_f64(),
                position: state.position,
                velocity: state.velocity,
                load: state.load,
                temperature_celsius: state.temperature_celsius,
            })
        }
        Call::SetGoal { motor, position } => {
            devices.set_goal(&MotorId(motor), position)?;
            Answer::Done
        }
        Call::SetCaps {
            motor,
            speed,
            torque,
        } => {
            devices.set_caps(&MotorId(motor), speed, torque)?;
            Answer::Done
        }
        Call::SetTorque { motor, on } => {
            devices.set_torque(&MotorId(motor), on)?;
            Answer::Done
        }
        Call::SetOutput { output, value } => {
            devices.set_output(&output, value)?;
            Answer::Done
        }
        Call::ReadInput { input } => {
            let reading = devices.read_input(&input)?;
            Answer::Input(InputState {
                time: reading.time.as_secs_f64(),
                value: reading.value,
            })
        }
        _ => Answer::Failed("this is a driver, and the call is for another type".into()),
    })
}

/// Lists all devices in the form of the interface.
fn inventory<D: MotorBus + OutputBus + InputBus>(
    devices: &mut D,
) -> Result<Inventory, DeviceError> {
    let motors = devices.scan()?.into_iter().map(|motor| Motor {
        id: motor.id.0,
        model: motor.model,
        low: motor.range[0],
        high: motor.range[1],
        max_speed: motor.max_speed,
        reports_position: motor.reports_position,
        reports_load: motor.reports_load,
    });
    let outputs = devices.outputs()?.into_iter().map(|output| Output {
        id: output.id,
        quantity: output.quantity,
        unit: output.unit,
        low: output.range[0],
        high: output.range[1],
        safe: output.safe,
        rate: output.rate,
        delay: output.delay,
    });
    let inputs = devices.inputs()?.into_iter().map(|input| Input {
        id: input.id,
        quantity: input.quantity,
        unit: input.unit,
        low: input.range[0],
        high: input.range[1],
        rate: input.rate,
        delay: input.delay,
    });
    Ok(Inventory {
        motors: motors.collect(),
        outputs: outputs.collect(),
        inputs: inputs.collect(),
    })
}
