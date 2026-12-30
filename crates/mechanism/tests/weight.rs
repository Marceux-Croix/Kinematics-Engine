//! The weight of a part in the model file and in the robot files.

use mechanism::*;
use nalgebra::{Matrix3, Point3};
use roxmltree::Document;
use sim::so101;

fn weight() -> Weight {
    Weight {
        mass: Learned::estimated(0.12, 0.04),
        center: Point3::new(0.01, 0.02, 0.03),
        inertia: Matrix3::new(3e-4, 1e-5, 0.0, 1e-5, 2e-4, -2e-5, 0.0, -2e-5, 1e-4),
    }
}

fn machine() -> Mechanism {
    let mut arm = so101().mechanism;
    arm.links[2].weight = Some(weight());
    arm
}

fn numbers(text: Option<&str>) -> Vec<f64> {
    let words = text.unwrap().split(' ');
    words.map(|word| word.parse().unwrap()).collect()
}

#[test]
fn a_file_keeps_the_weight_and_damage_is_refused() {
    let arm = machine();
    assert_eq!(from_json(&to_json(&arm).unwrap()).unwrap(), arm);
    for damage in [
        |w: &mut Weight| w.mass.value = 0.0,
        |w: &mut Weight| w.center.x = f64::NAN,
        |w: &mut Weight| w.inertia.m33 = -1.0,
    ] {
        let mut arm = machine();
        damage(arm.links[2].weight.as_mut().unwrap());
        assert!(matches!(arm.validate(), Err(GraphError::DamagedWeight(_))));
    }
}

#[test]
fn both_robot_files_give_the_weight_and_say_that_it_is_estimated() {
    let arm = machine();
    let meters = arm.millimeters_per_unit.as_ref().unwrap().value / 1000.0;
    for text in [to_urdf(&arm, "arm").unwrap().text, to_mjcf(&arm).unwrap()] {
        assert!(text.contains("weight estimated from motor readings"));
        let document = Document::parse(&text).unwrap();
        let mut all = document
            .descendants()
            .filter(|n| n.has_tag_name("inertial"));
        let found = all.next().unwrap();
        assert!(all.next().is_none());
        let child = |name| found.children().find(|n| n.has_tag_name(name));
        let (place, mass, inertia) = match child("mass") {
            Some(mass) => {
                let inertia = child("inertia").unwrap();
                let names = ["ixx", "iyy", "izz", "ixy", "ixz", "iyz"];
                (
                    numbers(child("origin").unwrap().attribute("xyz")),
                    numbers(mass.attribute("value")),
                    names.map(|n| numbers(inertia.attribute(n))[0]).to_vec(),
                )
            }
            None => (
                numbers(found.attribute("pos")),
                numbers(found.attribute("mass")),
                numbers(found.attribute("fullinertia")),
            ),
        };
        assert_eq!(mass, [0.12]);
        assert_eq!(inertia, [3e-4, 2e-4, 1e-4, 1e-5, 0.0, -2e-5]);
        let expected = [0.01, 0.02, 0.03].map(|value| value * meters);
        assert!(
            place
                .iter()
                .zip(expected)
                .all(|(a, b)| (a - b).abs() < 1e-5)
        );
    }
}

#[test]
fn a_new_size_removes_the_weights() {
    let mut arm = machine();
    let (pair, _) = arm.measurable_distances()[0];
    arm.set_measured(pair, 100.0).unwrap();
    assert!(arm.links.iter().all(|link| link.weight.is_none()));
}
