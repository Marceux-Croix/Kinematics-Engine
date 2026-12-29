//! Passive joints of closed loops, against the exact truth of simulated four-bars.

use mechanism::{link_poses, loop_errors, passive_joints, solve_passive};
use sim::{Coupling, design_by_name};

#[test]
fn passive_joints_follow_the_truth_over_the_whole_range() {
    for seed in 0..30 {
        let design = design_by_name(&format!("fourbar:{seed}")).unwrap();
        let Coupling::Linked(linkage) = &design.coupling else {
            panic!("a four-bar is linked");
        };
        let model = &design.mechanism;
        assert_eq!(passive_joints(model), [1, 2]);
        let [low, high] = linkage.stops[0];
        // In no order, so that no answer can lean on the one before.
        for step in [0, 40, 7, 33, 20, 1, 39, 13, 27] {
            let motor = low + (high - low) * f64::from(step) / 40.0;
            let truth = linkage.joints(&[motor]);
            let solved = solve_passive(model, &[truth[0], 9.0, -9.0]);
            for (found, real) in solved.iter().zip(&truth) {
                assert!(
                    (found - real).abs() < 1e-6,
                    "seed {seed} at {motor}: {solved:?}"
                );
            }
            let poses = link_poses(model, &solved).unwrap();
            assert!(loop_errors(model, &poses)[0].norm() < 1e-8);
        }
    }
}

#[test]
fn a_machine_without_loops_is_left_alone() {
    let model = design_by_name("leap").unwrap().mechanism;
    let pose: Vec<f64> = (0..16).map(|i| f64::from(i) / 40.0).collect();
    assert_eq!(solve_passive(&model, &pose), pose);
    assert!(passive_joints(&model).is_empty());
}
