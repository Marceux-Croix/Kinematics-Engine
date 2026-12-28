//! The CR10, an industrial robot arm by Dobot with smooth white covers. See
//! `assets/cr10/README.md` for the source and the license.

use crate::{
    ArmDesign,
    real_arm::{Data, build},
};
use std::f64::consts::FRAC_PI_2;

const TURN: [f64; 2] = [-6.27, 6.27];

/// A six-joint arm with a reach of about 1.3 m.
pub fn cr10() -> ArmDesign {
    build(&Data {
        joints: &[
            ([0.0, 0.0, 0.1765], [0.0, 0.0, 0.0], TURN),
            ([0.0, 0.0, 0.0], [FRAC_PI_2, FRAC_PI_2, 0.0], TURN),
            ([-0.607, 0.0, 0.0], [0.0, 0.0, 0.0], [-2.861, 2.861]),
            ([-0.568, 0.0, 0.191], [0.0, 0.0, -FRAC_PI_2], TURN),
            ([0.0, -0.125, 0.0], [FRAC_PI_2, 0.0, 0.0], TURN),
            ([0.0, 0.1084, 0.0], [-FRAC_PI_2, 0.0, 0.0], TURN),
        ],
        start: &[0.0, 0.5, 0.5, 0.0, 0.0, 0.0],
        bars: &[
            ([0.0, 0.0, 0.05], [0.0, 0.0, 0.09], 0.09),
            ([0.0, 0.0, -0.02], [0.0, 0.0, 0.02], 0.08),
            ([0.0, 0.0, 0.20], [-0.607, 0.0, 0.20], 0.075),
            ([0.0, 0.0, 0.05], [-0.568, 0.0, 0.05], 0.058),
            ([0.0, 0.0, 0.0], [0.0, 0.05, 0.0], 0.048),
            ([0.0, -0.05, 0.0], [0.0, 0.03, 0.0], 0.048),
            ([0.0, 0.0, -0.03], [0.0, 0.0, -0.01], 0.04),
        ],
        masses: &[8.0, 7.0, 12.0, 6.0, 2.5, 2.5, 1.0],
        rated_torque: 330.0,
        shape: include_bytes!("../assets/cr10/links.bin"),
        colors: &[[0.72, 0.73, 0.74]],
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::real_arm::{check_joints_touch_their_links, check_start_is_free};

    #[test]
    fn the_start_pose_is_free() {
        check_start_is_free(&cr10(), 0.5);
    }

    #[test]
    fn every_joint_sits_at_its_link() {
        check_joints_touch_their_links(&cr10(), 0.13);
    }
}
