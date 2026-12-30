//! The MuJoCo model of a closed loop, of a branched machine and of motors that do not
//! move one joint each. `scripts/check_mjcf.py` loads such files in MuJoCo.

use mechanism::{ActuationTerm, JointId, Learned, Mechanism, MjcfError, to_mjcf};
use roxmltree::{Document, Node};
use sim::{four_bar, leap_hand, sliding_machine};

fn count<'a>(document: &'a Document, parent: &str, name: &str) -> Vec<Node<'a, 'a>> {
    document
        .descendants()
        .filter(|node| node.has_tag_name(name))
        .filter(|node| node.parent().is_some_and(|p| p.has_tag_name(parent)))
        .collect()
}

#[test]
fn a_four_bar_has_its_loop_and_one_actuator() {
    let text = to_mjcf(&four_bar(1).mechanism).unwrap();
    let document = Document::parse(&text).unwrap();
    assert_eq!(count(&document, "body", "joint").len(), 3);
    // Two points on the hinge line.
    assert_eq!(count(&document, "equality", "connect").len(), 2);
    assert_eq!(count(&document, "body", "site").len(), 4);
    let actuators = count(&document, "actuator", "general");
    assert_eq!(actuators.len(), 1);
    assert_eq!(actuators[0].attribute("joint"), Some("joint 1"));
    assert!(count(&document, "tendon", "fixed").is_empty());
}

#[test]
fn a_branched_machine_has_its_branches() {
    let hand = leap_hand().mechanism;
    let text = to_mjcf(&hand).unwrap();
    let document = Document::parse(&text).unwrap();
    let base = count(&document, "worldbody", "body");
    assert_eq!(base.len(), 1);
    let fingers = base[0].children().filter(|n| n.has_tag_name("body"));
    assert_eq!(fingers.count(), 4);
    let joints = count(&document, "body", "joint");
    assert_eq!(joints.len(), 16);
    assert!(joints.iter().all(|j| j.attribute("type") == Some("hinge")));
    assert_eq!(count(&document, "actuator", "general").len(), 16);
    assert!(count(&document, "equality", "connect").is_empty());
}

#[test]
fn one_motor_on_two_slides_and_a_motor_that_moves_nothing() {
    let machine = sliding_machine(1).mechanism;
    let text = to_mjcf(&machine).unwrap();
    let document = Document::parse(&text).unwrap();
    let slides = count(&document, "body", "joint");
    let slides = slides
        .iter()
        .filter(|j| j.attribute("type") == Some("slide"));
    assert_eq!(slides.count(), 2);
    assert_eq!(count(&document, "equality", "joint").len(), 1);
    let actuators = count(&document, "actuator", "general").len()
        + count(&document, "actuator", "position").len();
    assert_eq!(actuators, 3);
    assert!(text.contains("nothing that was seen"));
}

#[test]
fn two_motors_on_one_joint_are_added_up() {
    let mut machine = leap_hand().mechanism;
    machine.actuation.terms.push(ActuationTerm {
        motor: machine.actuators[1].address.clone(),
        joint: JointId(0),
        ratio: 0.5,
    });
    let text = to_mjcf(&machine).unwrap();
    let document = Document::parse(&text).unwrap();
    let sums = count(&document, "tendon", "fixed");
    assert_eq!(sums.len(), 2);
    assert_eq!(count(&document, "equality", "tendon").len(), 2);
    assert_eq!(count(&document, "actuator", "position").len(), 2);
}

#[test]
fn what_is_unknown_is_marked_and_sizes_are_needed() {
    let mut machine: Mechanism = four_bar(1).mechanism;
    machine.joints[1].range = Learned::unknown([0.0, 0.0], "no look -- reached an end");
    let text = to_mjcf(&machine).unwrap();
    Document::parse(&text).unwrap();
    assert!(text.contains("<!-- unknown: range: no look - reached an end -->"));
    machine.millimeters_per_unit = None;
    assert_eq!(to_mjcf(&machine), Err(MjcfError::NoScale));
}
