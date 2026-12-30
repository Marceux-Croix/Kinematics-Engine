//! What a weighing needs from the model and the motors, or the reason why it cannot run.

use device::{MotorBus, MotorId, MotorState};
use mechanism::{JointKind, Mechanism};
use nalgebra::Vector3;
use weights::{Up, Way};

/// The usual error of the up direction, in radians. Two cameras show the vertical well. One
/// camera shows it only as well as it is level. Both numbers are chosen, not measured. The
/// readings correct the direction when they tell it better.
const UP_WITH_TWO: f64 = 0.09;
const UP_WITH_ONE: f64 = 0.26;

/// Lift and lower: radians on each side of the position, radians per second and repeats.
const ARC: f64 = 0.2;
const SPEEDS: [f64; 2] = [0.2, 0.6];

/// Checks that the model is one that can be weighed.
pub fn model(model: &Mechanism) -> Result<(), String> {
    if !model.loops.is_empty() {
        return Err("This machine has a closed loop of parts, which cannot be weighed yet.".into());
    }
    if model.millimeters_per_unit.is_none() {
        return Err("The model has no size. Give one length of the machine first.".into());
    }
    let unlearned = model.joints.iter().find(|joint| {
        joint.kind.value != JointKind::Fixed && (!joint.kind.is_known() || !joint.axis.is_known())
    });
    match unlearned {
        Some(joint) => Err(format!(
            "The program did not learn {}. All joints must be learned first.",
            joint.name
        )),
        None => Ok(()),
    }
}

/// The up direction of the model, which is its z axis. Only the cameras tell it.
pub fn up(model: &Mechanism) -> Result<Up, String> {
    let placed = model.cameras.iter().filter(|camera| camera.pose.is_known());
    let deviation = match placed.count() {
        0 => {
            return Err("Which way is up is not known, because the model has no camera.".into());
        }
        1 => UP_WITH_ONE,
        _ => UP_WITH_TWO,
    };
    Ok(Up {
        direction: Vector3::z(),
        deviation,
    })
}

/// Reads every motor of the model. An error names a motor that gives no reading.
pub fn readings(model: &Mechanism, bus: &mut dyn MotorBus) -> Result<Vec<MotorState>, String> {
    let ids = model.actuators.iter().map(|a| MotorId(a.address.0.clone()));
    ids.map(|id| bus.read(&id).map_err(|error| format!("{error}.")))
        .collect()
}

/// How the torque is read: hold still with load, lift and lower with power only. `repeats` is
/// the number of times that each speed runs.
pub fn way(states: &[MotorState], repeats: usize) -> Result<Way, String> {
    if states.iter().all(|state| state.load.is_some()) {
        Ok(Way::Holding)
    } else if states.iter().all(|state| state.power_watts.is_some()) {
        Ok(Way::Moving {
            arc: ARC,
            speeds: SPEEDS.into(),
            repeats,
        })
    } else {
        Err("These motors do not report load or power.".into())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mechanism::Learned;
    use std::time::Duration;

    fn state(load: Option<f64>, power: Option<f64>) -> MotorState {
        MotorState {
            id: MotorId("1".into()),
            time: Duration::ZERO,
            position: Some(0.0),
            velocity: Some(0.0),
            load,
            temperature_celsius: None,
            power_watts: power,
        }
    }

    #[test]
    fn load_holds_power_lifts_and_neither_is_refused() {
        let both = [state(Some(0.1), Some(2.0))];
        assert_eq!(way(&both, 2), Ok(Way::Holding));
        let power = [state(None, Some(2.0))];
        assert!(matches!(way(&power, 2), Ok(Way::Moving { .. })));
        let mixed = [state(Some(0.1), None), state(None, Some(2.0))];
        let words = way(&mixed, 2).unwrap_err();
        assert_eq!(words, "These motors do not report load or power.");
    }

    #[test]
    fn a_model_needs_a_size_learned_joints_no_loops_and_a_camera() {
        let good = sim::design_by_name("desktop").unwrap().mechanism;
        model(&good).unwrap();
        let mut bad = good.clone();
        bad.millimeters_per_unit = None;
        assert!(model(&bad).unwrap_err().contains("no size"));
        let mut bad = good.clone();
        bad.joints[2].axis = Learned::unknown(bad.joints[2].axis.value, "not seen");
        assert!(model(&bad).unwrap_err().contains("joint 3"));
        let looped = sim::design_by_name("fourbar:7").unwrap().mechanism;
        assert!(model(&looped).unwrap_err().contains("closed loop"));
        assert!(up(&good).unwrap_err().contains("up is not known"));
    }
}
