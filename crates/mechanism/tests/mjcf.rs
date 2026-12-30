//! The MuJoCo model of a closed loop, of a branched machine and of motors that do not
//! move one joint each. `scripts/check_mjcf.py` loads such files in MuJoCo.

use mechanism::{ActuationTerm, Body, JointId, Learned, Mechanism, MjcfError, to_mjcf};
use roxmltree::{Document, Node};
use sim::{four_bar, leap_hand, sliding_machine, so101};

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

/// A solid shape around the bar of each moving part.
fn with_bodies() -> Mechanism {
    let mut arm = so101().mechanism;
    for link in &mut arm.links[1..] {
        let (start, end, radius) = link.shape[0];
        let wide = |x: f64, y: f64| start + nalgebra::Vector3::new(x, y, 0.0) * radius;
        link.body = Some(Body {
            corners: vec![wide(-1.0, -1.0), wide(1.0, -1.0), wide(0.0, 1.0), end],
            triangles: vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]],
            seen: vec![true; 4],
            capsules: vec![(start, end, radius), (start, start, 2.0 * radius)],
        });
    }
    arm
}

#[test]
fn a_solid_shape_is_a_mesh_to_look_at_and_capsules_for_contact() {
    let arm = with_bodies();
    let text = to_mjcf(&arm).unwrap();
    let document = Document::parse(&text).unwrap();
    let meshes = count(&document, "asset", "mesh");
    assert_eq!(meshes.len(), 6);
    let numbers = |name| -> Vec<f64> {
        let words = meshes[1].attribute(name).unwrap().split(' ');
        words.map(|word| word.parse().unwrap()).collect()
    };
    assert_eq!(numbers("face").len(), 12);
    // The arm has one unit for each meter.
    let corners = &arm.links[2].body.as_ref().unwrap().corners;
    let last = &numbers("vertex")[9..];
    assert!((0..3).all(|axis| (last[axis] - corners[3][axis]).abs() < 1e-8));

    let geoms = count(&document, "body", "geom");
    let of = |class| {
        geoms
            .iter()
            .filter(move |g| g.attribute("class") == Some(class))
    };
    assert_eq!(of("look").count(), 6);
    assert_eq!(of("contact").count(), 12);
    // The base has no solid shape, so its bars stay without contact.
    assert_eq!(geoms.len(), 18 + arm.links[0].shape.len());
}

#[test]
fn neighbors_never_push_each_other_apart() {
    let arm = with_bodies();
    let text = to_mjcf(&arm).unwrap();
    let document = Document::parse(&text).unwrap();
    let pairs = count(&document, "contact", "exclude");
    let has = |a: usize, b: usize| {
        let names = [a, b].map(|link| Some(arm.links[link].name.as_str()));
        let mut pairs = pairs.iter();
        pairs.any(|pair| [pair.attribute("body1"), pair.attribute("body2")] == names)
    };
    assert!((1..6).all(|link| has(link, link + 1)));
    assert!(!has(1, 6));
    let plain = to_mjcf(&so101().mechanism).unwrap();
    assert!(!plain.contains("<exclude") && !plain.contains("<mesh"));
}
