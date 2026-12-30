//! The solid shapes in the contact check, compared with the true contact of the meshes.

mod common;

use common::{
    contact::{Positions, with_bodies},
    learned::learn,
    scenery::{Case, Scenery},
    touch::Touch,
};

#[test]
fn solid_shapes_find_more_true_contacts_and_leave_room_to_move() {
    let case = Case {
        arm: "so101".into(),
        scene: "plain".into(),
        cameras: 1,
        width: 640,
        positions: 60,
        tilt: 1.0,
        seed: 1,
    };
    let scenery = Scenery::new(&case);
    let model = learn(&case, &scenery);
    let solid = with_bodies(&model, &scenery, case.seed);
    assert_eq!(solid.links.iter().filter(|l| l.body.is_some()).count(), 6);
    let design = scenery.world.design();
    let mesh = design.mesh.as_ref().expect("an arm with a mesh");
    let touch = Touch::new(&design.mechanism, mesh);
    let random = Positions::random(&design.mechanism, &touch, 300, case.seed);
    let [bars, solid] = [&model.mechanism, &solid].map(|model| random.score(model));
    assert!(bars.contacts > 20, "{bars:?}");
    assert!(solid.missed < bars.missed, "{solid:?} {bars:?}");
    assert!(10 * solid.refused < solid.free, "{solid:?}");
}
