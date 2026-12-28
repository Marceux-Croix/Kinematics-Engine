//! The SO-101, an open robot arm by TheRobotStudio, printed in black plastic. See
//! `assets/so101/README.md` for the source and the license.

use crate::{
    ArmDesign,
    real_arm::{Data, build},
};
use std::f64::consts::{FRAC_PI_2, PI};

/// Printed plastic, motor cases and the white finger.
const COLORS: [[f32; 3]; 3] = [
    [0.085, 0.085, 0.10],
    [0.06, 0.06, 0.065],
    [0.62, 0.62, 0.60],
];

/// A small arm with five joints and a gripper, which the last joint opens.
pub fn so101() -> ArmDesign {
    build(&Data {
        joints: &[
            (
                [0.0388353, 0.0, 0.0624],
                [PI, 0.0, -PI],
                [-1.91986, 1.91986],
            ),
            (
                [-0.0303992, -0.0182778, -0.0542],
                [-FRAC_PI_2, -FRAC_PI_2, 0.0],
                [-1.74533, 1.74533],
            ),
            (
                [-0.11257, -0.028, 0.0],
                [0.0, 0.0, FRAC_PI_2],
                [-1.69, 1.69],
            ),
            (
                [-0.1349, 0.0052, 0.0],
                [0.0, 0.0, -FRAC_PI_2],
                [-1.65806, 1.65806],
            ),
            (
                [0.0, -0.0611, 0.0181],
                [FRAC_PI_2, 0.0486795, PI],
                [-2.74385, 2.84121],
            ),
            (
                [0.0202, 0.0188, -0.0234],
                [FRAC_PI_2, 0.0, 0.0],
                [-0.174533, 1.74533],
            ),
        ],
        start: &[0.0, -0.5, 0.0, 0.2, 0.0, 0.7],
        bars: &[
            ([0.0, 0.0, 0.03], [0.04, 0.0, 0.03], 0.030),
            ([-0.03, 0.0, -0.05], [0.0, 0.0, 0.02], 0.024),
            ([0.0, 0.0, 0.018], [-0.11257, -0.02, 0.018], 0.020),
            ([0.0, 0.0, 0.018], [-0.1349, 0.0052, 0.018], 0.018),
            ([0.0, 0.0, 0.018], [0.0, -0.05, 0.018], 0.020),
            ([0.0, 0.0, -0.02], [-0.0079, 0.0, -0.092], 0.012),
            ([0.0, 0.0, 0.019], [0.0, -0.075, 0.019], 0.006),
        ],
        masses: &[0.15, 0.10, 0.10, 0.10, 0.08, 0.09, 0.02],
        rated_torque: 2.5,
        shape: include_bytes!("../assets/so101/links.bin"),
        colors: &COLORS,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::real_arm::{check_joints_touch_their_links, check_start_is_free};
    use mechanism::link_poses;
    use nalgebra::Point3;

    #[test]
    fn the_start_pose_is_free() {
        check_start_is_free(&so101(), 0.5);
    }

    #[test]
    fn every_joint_sits_at_its_link() {
        check_joints_touch_their_links(&so101(), 0.03);
    }

    /// The robot file puts the tip 391 mm in front of the base when all joints are at
    /// zero.
    #[test]
    fn the_arm_is_as_long_as_the_real_one() {
        let poses = link_poses(&so101().mechanism, &[0.0; 6]).unwrap();
        let tip = poses[5] * Point3::new(-0.0079, 0.0, -0.0981);
        assert!((tip.x - 0.391).abs() < 0.02, "{tip}");
    }
}
