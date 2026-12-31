//! Joints that must not count as known, because their motor only counts its steps and the pictures
//! are too coarse to show lost ones. Also the words about lost steps for the user.

use learner::Counted;
use mechanism::{Learned, Mechanism, MotorAddress};

/// The reason for such a joint.
const HIDDEN: &str = "this motor only counts its steps, and its part moves too little in the pictures to show lost ones; move the camera closer";

/// The motors that `counted` is not sure of, by name.
pub fn unsure_motors(counted: &Counted, names: &[MotorAddress]) -> Vec<String> {
    let motors = names.iter().zip(&counted.unsure);
    let unsure = motors.filter(|(_, is_unsure)| **is_unsure);
    unsure.map(|(name, _)| name.0.clone()).collect()
}

/// Marks the joints of these motors as unknown, and all that they carry, because the error of a
/// joint moves every part after it.
pub fn mark(model: &mut Mechanism, unsure: &[String]) {
    let is_unsure = |joint: usize| {
        let mut terms = model.actuation.terms.iter();
        terms.any(|term| term.joint.0 == joint && unsure.contains(&term.motor.0))
    };
    let mut marked: Vec<bool> = (0..model.joints.len()).map(is_unsure).collect();
    // Each round reaches at least one part farther out.
    for _ in 0..model.joints.len() {
        for (joint, own) in model.joints.iter().enumerate() {
            let mut before = model.joints.iter().zip(&marked);
            marked[joint] |= before.any(|(other, marked)| *marked && other.child == own.parent);
        }
    }
    for (joint, _) in model.joints.iter_mut().zip(marked).filter(|(_, m)| *m) {
        // A joint that is unknown for another reason keeps that one.
        if joint.axis.is_known() {
            joint.axis = Learned::unknown(joint.axis.value, HIDDEN);
        }
        if joint.kind.is_known() {
            joint.kind = Learned::unknown(joint.kind.value, HIDDEN);
        }
    }
}

/// Tells the user which motors lost steps while the machine learned. `None` when none did.
pub fn remark(counted: &Counted, names: &[MotorAddress]) -> Option<String> {
    let motors = names.iter().zip(&counted.slips);
    let lost = motors.filter(|(_, slips)| **slips > 0);
    let lost: Vec<&str> = lost.map(|(name, _)| name.0.as_str()).collect();
    (!lost.is_empty()).then(|| {
        format!(
            "Lost steps were seen in the pictures and corrected (motor {}). Lower the speed or the load, or look for something in the way.",
            lost.join(", ")
        )
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn names(count: usize) -> Vec<MotorAddress> {
        (0..count).map(|m| MotorAddress(m.to_string())).collect()
    }

    #[test]
    fn a_joint_that_is_not_checked_is_unknown_with_all_that_it_carries() {
        let mut model = sim::desktop_arm().mechanism;
        let motor = model.actuation.terms[2].motor.0.clone();
        mark(&mut model, &[motor]);
        for (joint, own) in model.joints.iter().enumerate() {
            assert_eq!(own.axis.is_known(), joint < 2, "joint {joint}");
            assert_eq!(own.kind.is_known(), joint < 2, "joint {joint}");
        }
        assert_eq!(model.joints[2].axis.reason.as_deref(), Some(HIDDEN));
    }

    #[test]
    fn without_an_unsure_motor_the_model_stays_as_it_is() {
        let mut model = sim::desktop_arm().mechanism;
        let before = model.clone();
        mark(&mut model, &[]);
        assert_eq!(model, before);
    }

    #[test]
    fn the_words_name_the_motors_that_lost_steps() {
        let mut counted = Counted {
            slips: vec![0, 2, 1],
            unsure: vec![true, false, false],
        };
        assert!(remark(&counted, &names(3)).unwrap().contains("motor 1, 2"));
        assert_eq!(unsure_motors(&counted, &names(3)), ["0"]);
        counted.slips.fill(0);
        assert_eq!(remark(&counted, &names(3)), None);
        // Without a motor that counts, both lists are empty.
        assert!(unsure_motors(&Counted::default(), &names(3)).is_empty());
    }
}
