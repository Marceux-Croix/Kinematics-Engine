use mechanism::{ActuationTerm, JointId, Mechanism, MotorAddress, MotorDrives};
use sim::design_by_name;

/// The desktop arm with these terms in place of its own: motor, joint, ratio.
fn wired(terms: &[(&str, usize, f64)]) -> Mechanism {
    let mut model = design_by_name("desktop").unwrap().mechanism;
    model.actuation.terms = terms
        .iter()
        .map(|&(motor, joint, ratio)| ActuationTerm {
            motor: MotorAddress(motor.into()),
            joint: JointId(joint),
            ratio,
        })
        .collect();
    model.actuation.joint_offsets.clear();
    model
}

fn named(changes: Vec<(&MotorAddress, f64)>) -> Vec<(String, f64)> {
    changes.into_iter().map(|(m, v)| (m.0.clone(), v)).collect()
}

fn close(found: &[(String, f64)], wanted: &[(&str, f64)]) {
    assert_eq!(found.len(), wanted.len(), "{found:?}");
    for ((name, value), (motor, way)) in found.iter().zip(wanted) {
        assert!(name == motor && (value - way).abs() < 1e-9, "{found:?}");
    }
}

#[test]
fn a_motor_with_a_joint_to_itself_moves_it_exactly() {
    let drives = MotorDrives::of(&wired(&[("1", 0, -0.5), ("2", 1, 0.01)]));
    let pose = drives.reach(&[0.0; 4], &[(0, 1.1)]);
    assert_eq!(pose, [1.1, 0.0, 0.0, 0.0]);
    close(&named(drives.motor_changes(&[(0, 1.1)])), &[("1", -2.2)]);
    assert!((drives.motor_per_unit(1) - 100.0).abs() < 1e-9);
    assert_eq!(drives.motor_per_unit(2), 1.0);
}

#[test]
fn joints_of_one_motor_move_together() {
    let drives = MotorDrives::of(&wired(&[("1", 0, 0.01), ("1", 1, -0.01)]));
    assert_eq!(drives.coupled(1), [0, 1]);
    assert_eq!(drives.reach(&[0.0; 4], &[(1, 0.02)])[..2], [-0.02, 0.02]);
    // A pose that the motor cannot make becomes the nearest one that it can.
    let pose = drives.possible(&[0.0; 4], &[0.02, 0.0, 0.7, 0.0]);
    assert!((pose[0] - 0.01).abs() < 1e-9 && (pose[1] + 0.01).abs() < 1e-9);
    assert_eq!(pose[2], 0.0, "no motor moves it");
    assert!((drives.motor_span(&[0.02, -0.02, 0.0, 0.0]) - 2.0).abs() < 1e-9);
}

#[test]
fn two_motors_on_one_joint_keep_their_proportion() {
    // The second turns twice as far, the other way: any other split would make them
    // push against each other.
    let drives = MotorDrives::of(&wired(&[("1", 0, 0.5), ("2", 0, -0.25)]));
    assert_eq!(drives.all().len(), 1);
    close(
        &named(drives.motor_changes(&[(0, 1.0)])),
        &[("1", 1.0), ("2", -2.0)],
    );
    assert!((drives.motor_per_unit(0) - 2.0).abs() < 1e-9);
}

#[test]
fn motors_that_move_two_joints_differently_are_two_drives() {
    let terms = [("1", 0, 1.0), ("1", 1, 1.0), ("2", 0, 1.0), ("2", 1, -1.0)];
    let drives = MotorDrives::of(&wired(&terms));
    assert_eq!(drives.all().len(), 2);
    let pose = drives.reach(&[0.0; 4], &[(0, 0.4), (1, 0.2)]);
    assert!((pose[0] - 0.4).abs() < 1e-9 && (pose[1] - 0.2).abs() < 1e-9);
    close(
        &named(drives.motor_changes(&[(0, 0.4), (1, 0.2)])),
        &[("1", 0.3), ("2", 0.1)],
    );
}

#[test]
fn no_joint_leaves_its_range_to_let_another_move() {
    let drives = MotorDrives::of(&wired(&[("1", 0, 1.0), ("1", 1, 2.0)]));
    let ranges = [[-1.0, 1.0]; 4];
    let mut pose = [0.0; 4];
    drives.step_within(&mut pose, &[0.8], &ranges);
    assert_eq!(pose[..2], [0.5, 1.0]);
}
