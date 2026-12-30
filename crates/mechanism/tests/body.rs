//! The solid shape of a link in the model file.

use mechanism::{Body, GraphError, Link, Mechanism, from_json, to_json};
use nalgebra::Point3;

fn tetrahedron() -> Body {
    let corners = [
        [0.0, 0.0, 0.0],
        [0.1, 0.0, 0.0],
        [0.0, 0.1, 0.0],
        [0.0, 0.0, 0.1],
    ];
    Body {
        corners: corners.map(Point3::from).to_vec(),
        triangles: vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
        seen: vec![true, true, false, true],
        capsules: vec![(Point3::origin(), Point3::new(0.03, 0.03, 0.03), 0.1)],
    }
}

fn machine(body: Option<Body>) -> Mechanism {
    Mechanism {
        links: vec![Link {
            name: "part".into(),
            points: vec![],
            shape: vec![],
            body,
            weight: None,
        }],
        ..Mechanism::default()
    }
}

#[test]
fn a_file_keeps_the_solid_shape() {
    let machine = machine(Some(tetrahedron()));
    assert_eq!(from_json(&to_json(&machine).unwrap()).unwrap(), machine);
}

#[test]
fn a_file_without_solid_shapes_is_as_before() {
    let machine = machine(None);
    let text = to_json(&machine).unwrap();
    assert!(!text.contains("body"));
    assert_eq!(from_json(&text).unwrap(), machine);
}

#[test]
fn a_damaged_solid_shape_is_refused() {
    let refuse = |damage: &dyn Fn(&mut Body)| {
        let mut body = tetrahedron();
        damage(&mut body);
        let refused = machine(Some(body)).validate();
        assert_eq!(refused, Err(GraphError::DamagedBody("part".into())));
    };
    machine(Some(tetrahedron())).validate().unwrap();
    refuse(&|body| body.triangles[2][1] = 4);
    refuse(&|body| body.seen.truncate(3));
    refuse(&|body| body.corners[0].x = f64::NAN);
    refuse(&|body| body.capsules[0].1.z = f64::INFINITY);
    refuse(&|body| body.capsules[0].2 = f64::NAN);
}
