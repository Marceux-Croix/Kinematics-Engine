//! The TM12, an industrial robot arm by Techman Robot. See `assets/tm12/README.md` for
//! the source and the license.

use crate::{
    ArmDesign,
    real_arm::{Data, build},
};
use std::f64::consts::{FRAC_PI_2, PI};

/// The maker's ranges: 270, 180 and 166 degrees each way.
const WIDE: [f64; 2] = [-3.0 * FRAC_PI_2, 3.0 * FRAC_PI_2];
const HALF: [f64; 2] = [-PI, PI];
const ELBOW: [f64; 2] = [-166.0 * PI / 180.0, 166.0 * PI / 180.0];

/// A six-joint arm with a reach of about 1.3 m.
pub fn tm12() -> ArmDesign {
    build(&Data {
        joints: &[
            ([0.0, 0.0, 0.1652], [0.0, 0.0, 0.0], WIDE),
            ([0.0, 0.0, 0.0], [-FRAC_PI_2, -FRAC_PI_2, 0.0], HALF),
            ([0.6361, 0.0, 0.0], [0.0, 0.0, 0.0], ELBOW),
            ([0.5579, 0.0, -0.1563], [0.0, 0.0, FRAC_PI_2], HALF),
            ([0.0, -0.106, 0.0], [FRAC_PI_2, 0.0, 0.0], HALF),
            ([0.0, -0.11315, 0.0], [FRAC_PI_2, 0.0, 0.0], WIDE),
        ],
        // The maker's pose "home": all joints at zero, the arm upright. It is the only
        // named pose of the maker that is free: from "ready1", "ready2" and "ready3" a
        // gripper can reach the table within 0.5 radians.
        start: &[0.0; 6],
        // Rough capsules around the shapes, read from the bounds that the converter prints.
        bars: &[
            ([0.0, 0.0, 0.03], [0.0, 0.0, 0.05], 0.1),
            ([0.0, 0.0, -0.02], [0.0, 0.0, 0.02], 0.08),
            ([0.0, 0.0, -0.20], [0.6361, 0.0, -0.20], 0.076),
            ([0.0, 0.0, -0.05], [0.5579, 0.0, -0.05], 0.06),
            ([0.0, -0.02, 0.0], [0.0, 0.02, 0.0], 0.048),
            ([0.0, -0.02, 0.0], [0.0, 0.02, 0.0], 0.048),
            ([0.0, 0.0, -0.04], [0.0, 0.0, -0.01], 0.044),
        ],
        masses: &[1.0, 7.6, 14.0239, 3.3577, 1.576, 1.576, 0.65],
        // The maker gives 353, 353, 157 and three times 54. The simulator has one value
        // for all motors, so it takes the largest, which the shoulder needs.
        rated_torque: 353.0,
        shape: include_bytes!("../assets/tm12/links.bin"),
        // By the color number in the file, as the converter lists them.
        colors: &[
            [0.72, 0.74, 0.77],
            [0.31, 0.3, 0.32],
            [1.0, 1.0, 1.0],
            [0.251, 0.251, 0.251],
            [0.695, 0.743, 0.79],
            [0.22, 0.23, 0.28],
            [0.011, 0.012, 1.0],
        ],
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        gripper::with_gripper,
        real_arm::{check_joints_touch_their_links, check_start_is_free},
    };
    use mechanism::link_poses;
    use nalgebra::{Point3, Vector3};

    #[test]
    fn the_start_pose_is_free() {
        check_start_is_free(&tm12(), 0.5);
        check_start_is_free(&with_gripper(tm12()), 0.5);
    }

    #[test]
    fn every_joint_sits_at_its_link() {
        check_joints_touch_their_links(&tm12(), 0.13);
    }

    /// The expected places are sums of the lengths in the maker's description, worked
    /// out by hand: with all joints at zero the arm stands upright, and with the elbow
    /// and the two wrist joints at a quarter turn the forearm and the last link point
    /// forward.
    #[test]
    fn the_flange_is_where_the_makers_lengths_put_it() {
        let arm = tm12().mechanism;
        for (joints, place) in [
            (vec![0.0; 6], Vector3::new(0.0, -0.26945, 1.4652)),
            (
                vec![0.0, 0.0, FRAC_PI_2, -FRAC_PI_2, FRAC_PI_2, 0.0],
                Vector3::new(0.67105, -0.1563, 0.9073),
            ),
        ] {
            let flange = link_poses(&arm, &joints).unwrap()[6] * Point3::origin();
            assert!((flange.coords - place).norm() < 1e-5, "{flange}");
        }
    }
}
