//! Simulated arms by name, for start options.

use crate::{ArmDesign, Surface, arm_with_gripper, cr10, desktop_arm, random_arm, so101};
use thiserror::Error;

#[derive(Debug, Error, PartialEq)]
#[error(
    "there is no simulated arm named {0:?}; try \"desktop\", \"so101\", \"cr10\" or \"random:7:5\""
)]
pub struct UnknownArm(String);

/// "desktop", "bare", "stickered", "gripper", "so101", "cr10" or "random:<seed>:<joints>" with 1 to 12 joints.
pub fn design_by_name(name: &str) -> Result<ArmDesign, UnknownArm> {
    let with = |surface| ArmDesign {
        surface,
        ..desktop_arm()
    };
    let random = || -> Option<ArmDesign> {
        let (seed, joints) = name.strip_prefix("random:")?.split_once(':')?;
        let joints = joints
            .parse()
            .ok()
            .filter(|count| (1..=12).contains(count))?;
        Some(random_arm(seed.parse().ok()?, joints))
    };
    match name {
        "" | "desktop" => Ok(desktop_arm()),
        "bare" => Ok(with(Surface::Bare)),
        "stickered" => Ok(with(Surface::Stickered)),
        "gripper" => Ok(arm_with_gripper()),
        "so101" => Ok(so101()),
        "cr10" => Ok(cr10()),
        _ => random().ok_or_else(|| UnknownArm(name.into())),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_are_checked() {
        assert_eq!(design_by_name("random:3:5").unwrap().masses.len(), 6);
        let gripper = design_by_name("gripper").unwrap();
        assert!(gripper.mechanism.validate().is_ok());
        for wrong in [
            "random:3:0",
            "random:3:99",
            "random:x:4",
            "random:",
            "crane",
        ] {
            assert!(design_by_name(wrong).is_err(), "{wrong} was accepted");
        }
    }
}
