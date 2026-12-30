//! Shapes of simulated arms from pictures, compared with the true meshes.

mod common;

use body::{bodies, outlines};
use common::{
    judge::{Verdict, judge},
    learned::learn,
    scenery::{Case, Scenery},
};

fn run(arm: &str, tilt: f64) -> Vec<Verdict> {
    let case = Case {
        arm: arm.into(),
        scene: "plain".into(),
        cameras: 1,
        width: 640,
        positions: 60,
        tilt,
        seed: 1,
    };
    let scenery = Scenery::new(&case);
    let model = learn(&case, &scenery);
    let albums = scenery.albums(case.seed);
    let sights: Vec<_> = albums
        .iter()
        .flat_map(|a| outlines(&model.mechanism, a))
        .collect();
    let bodies = bodies(&model.mechanism, &sights).expect("a valid design");
    assert!(
        bodies[0].surface.triangles.is_empty(),
        "the base never moves"
    );
    let design = scenery.world.design();
    let mesh = design.mesh.as_ref().expect("an arm with a mesh");
    judge(mesh, &model, &bodies, design.reach())
}

fn mean(verdicts: &[Verdict], value: impl Fn(&Verdict) -> f64) -> f64 {
    verdicts.iter().map(value).sum::<f64>() / verdicts.len() as f64
}

#[test]
fn the_shapes_hold_a_dark_arm() {
    let verdicts = run("so101", 0.0);
    assert!(verdicts.iter().map(|v| v.link).eq(1..7), "{verdicts:#?}");
    assert!(
        mean(&verdicts, |v| v.surface.inside) >= 0.98,
        "{verdicts:#?}"
    );
    assert!(
        mean(&verdicts, |v| v.surface.sticks_out) < 0.002,
        "{verdicts:#?}"
    );
    assert!(mean(&verdicts, |v| v.cover.inside) >= 0.98, "{verdicts:#?}");
    assert!(mean(&verdicts, |v| v.today.inside) < 0.9, "{verdicts:#?}");
    // A part that the camera sees well is not much too large.
    let forearm = &verdicts[2];
    assert!(forearm.seen > 0.8, "{forearm:?}");
    assert!(forearm.surface.away[0] < 0.03, "{forearm:?}");
    assert!(forearm.surface.away[1] < 0.09, "{forearm:?}");
}

#[test]
fn errors_of_the_last_joints_cut_little_away() {
    let verdicts = run("so101", 1.0);
    assert!(
        mean(&verdicts, |v| v.surface.inside) >= 0.98,
        "{verdicts:#?}"
    );
}
