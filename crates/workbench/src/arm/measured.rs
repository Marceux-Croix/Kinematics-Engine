//! Positions of motors and joints from the last readings.

use mechanism::{Mechanism, MotorAddress, passive_joints, solve_passive};

/// The measured position of the motor with this address.
pub(super) fn measured_at(
    model: &Mechanism,
    measured: &[Option<f64>],
    motor: &MotorAddress,
) -> Option<f64> {
    let index = model.actuators.iter().position(|a| a.address == *motor)?;
    *measured.get(index)?
}

/// Fills in the passive joints of closed loops, once every other joint is known.
pub(super) fn with_passive(model: &Mechanism, mut joints: Vec<Option<f64>>) -> Vec<Option<f64>> {
    let passive = passive_joints(model);
    let driven_known = joints
        .iter()
        .enumerate()
        .all(|(index, joint)| joint.is_some() || passive.contains(&index));
    if passive.is_empty() || !driven_known {
        return joints;
    }
    let driven: Vec<f64> = joints
        .iter()
        .map(|joint| joint.unwrap_or_default())
        .collect();
    let solved = solve_passive(model, &driven);
    for index in passive {
        joints[index] = Some(solved[index]);
    }
    joints
}
