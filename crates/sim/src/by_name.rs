//! Simulated arms by name, for start options.

use crate::{
    ArmDesign, Surface, arm_with_gripper, cr10, desktop_arm, four_bar, gripper::with_gripper,
    leap_hand, open_four_bar, rail::on_a_rail, random_arm, screw_machine, sliding_machine, so101,
    stickers::place_stickers, tm12,
};
use thiserror::Error;

/// The error for a name that no simulated machine has.
#[derive(Debug, Error, PartialEq)]
#[error(
    "there is no simulated arm named {0:?}; try \"desktop\", \"so101\", \"cr10\", \"tm12\", \"so101+rail\", \"cr10+rail\", \"random:7:5\", \"fourbar:7\", \"unit-7\" or \"leap\""
)]
pub struct UnknownArm(String);

/// "desktop", "bare", "stickered", "gripper", "so101", "cr10", "tm12" or "random:<seed>:<joints>" with 1 to 12 joints.
/// "so101+rail" and "cr10+rail" are those arms on a sliding rail.
/// The CR10 and the TM12 can have a gripper, "cr10+gripper" and "tm12+gripper". These two and
/// the SO-101 can have stickers, for example "so101+stickers". "fourbar:<seed>" is a closed linkage,
/// "fourbar-open:<seed>" the open machine that looks like it, and "unit-<seed>" a
/// machine whose name says nothing about it, "screw-<seed>" the same with parts that
/// need several motor turns, and "leap" a hand.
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
    let seeded = |prefix: &str| name.strip_prefix(prefix)?.parse::<u64>().ok();
    if let Some(seed) = seeded("fourbar:") {
        return Ok(four_bar(seed));
    }
    if let Some(seed) = seeded("fourbar-open:") {
        return Ok(open_four_bar(seed));
    }
    if let Some(seed) = seeded("unit-") {
        return Ok(sliding_machine(seed));
    }
    if let Some(seed) = seeded("screw-") {
        return Ok(screw_machine(seed));
    }
    match name {
        "" | "desktop" => Ok(desktop_arm()),
        "bare" => Ok(with(Surface::Bare)),
        "stickered" => Ok(with(Surface::Stickered)),
        "gripper" => Ok(arm_with_gripper()),
        "so101" => Ok(so101()),
        "so101+stickers" => Ok(stickered(so101())),
        "cr10" => Ok(cr10()),
        "so101+rail" => Ok(on_a_rail(so101())),
        "cr10+rail" => Ok(on_a_rail(cr10())),
        "tm12" => Ok(tm12()),
        "tm12+gripper" => Ok(with_gripper(tm12())),
        "leap" => Ok(leap_hand()),
        "cr10+gripper" => Ok(with_gripper(cr10())),
        "cr10+gripper+stickers" => Ok(stickered(with_gripper(cr10()))),
        "tm12+gripper+stickers" => Ok(stickered(with_gripper(tm12()))),
        _ => random().ok_or_else(|| UnknownArm(name.into())),
    }
}

/// Puts stickers on the true shape of a design. A design without a shape gets none.
fn stickered(mut design: ArmDesign) -> ArmDesign {
    let mesh = design.mesh.as_ref();
    design.stickers = mesh.map_or(vec![], |mesh| place_stickers(mesh, design.reach(), 1));
    design
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_the_plain_test_arm_has_a_heater() {
        let outputs = |name| design_by_name(name).unwrap().channels.outputs.len();
        assert_eq!(outputs("desktop"), 1);
        for name in [
            "so101",
            "cr10+gripper",
            "tm12",
            "leap",
            "so101+rail",
            "fourbar:1",
            "random:1:5",
        ] {
            assert_eq!(outputs(name), 0, "{name}");
        }
    }

    #[test]
    fn every_arm_with_stickers_has_some_on_each_moving_part() {
        for name in ["so101", "cr10+gripper", "tm12+gripper"] {
            let bare = design_by_name(name).unwrap();
            let with = design_by_name(&format!("{name}+stickers")).unwrap();
            assert!(bare.stickers.is_empty());
            for link in 1..with.masses.len() {
                let own = with.stickers.iter().filter(|sticker| sticker.link == link);
                assert!(own.count() > 0, "{name}, part {link}");
            }
        }
    }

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
