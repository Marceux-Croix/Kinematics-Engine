//! The positions that a machine surely takes.

use mechanism::usual_positions;

#[test]
fn each_joint_alone_goes_over_its_range() {
    let arm = sim::so101().mechanism;
    let positions = usual_positions(&arm);
    // All at zero, and nine places for each joint.
    assert_eq!(positions.len(), 1 + 9 * arm.joints.len());
    let [low, high] = arm.joints[0].range.value;
    assert_eq!([positions[1][0], positions[9][0]], [low, high]);
    assert!(positions[1][1..].iter().all(|&value| value == 0.0));
}
