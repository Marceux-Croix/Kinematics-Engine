//! Learns arms from poses in which more than one motor is away from its start.

mod common;

use common::*;
use estimator::{find_structure, fit};
use rand::rngs::StdRng;
use sim::random_arm;

/// Each motor moves alone, but the load pulls the others down a little each time.
fn moves_with_sag(rng: &mut StdRng, joints: usize) -> Vec<Vec<f64>> {
    let mut moves = vec![];
    for joint in 0..joints {
        for step in [-0.45, -0.3, -0.15, 0.15, 0.3, 0.45_f64] {
            let sag = |other: usize| 0.006 * (1.0 + other as f64) + 0.02 * step;
            let mut pose: Vec<f64> = (0..joints).map(sag).collect();
            pose[joint] = step;
            moves.push(pose);
        }
    }
    moves.extend(mixed_moves(rng, joints, 30));
    moves
}

fn everything_moves(rng: &mut StdRng, joints: usize) -> Vec<Vec<f64>> {
    mixed_moves(rng, joints, 100)
}

/// How many joints are known. Each of them must be right.
fn known_and_right(moves: Moves, seeds: std::ops::Range<u64>) -> usize {
    let mut known = 0;
    for seed in seeds {
        let case = watch_moves(random_arm(seed, 4), seed, 1, 0.3, moves);
        assert!((0..4).all(|motor| case.seen.poses_of_motor_alone(motor).is_empty()));
        let structure = find_structure(&case.seen, 0.3);
        let fit = fit(&case.seen, &structure, 0.3).unwrap();
        println!(
            "arm {seed}: first {:?}, then {:?}, axes {:.2?}, {:.2} px",
            structure.parent,
            fit.structure.parent,
            axis_errors(&case, &fit),
            fit.pixel_error
        );
        let solved: Vec<usize> = (0..4)
            .filter(|&motor| solved_joint(&fit, motor).is_some())
            .collect();
        for (motor, error) in solved.into_iter().zip(axis_errors(&case, &fit)) {
            let joint = solved_joint(&fit, motor).unwrap();
            if doubt_of_motion(&fit, joint).is_none() {
                assert!(error < 3.0, "arm {seed} joint {motor}: {error:.2} deg");
                assert_eq!(
                    fit.structure.carriers_of_motors()[motor],
                    motor.checked_sub(1)
                );
                known += 1;
            }
        }
    }
    known
}

#[test]
fn a_little_sag_of_the_other_motors_does_no_harm() {
    let known = known_and_right(moves_with_sag, 0..6);
    assert!(known >= 21, "only {known} of 24 joints are known");
}

#[test]
fn motors_that_all_move_in_every_pose_are_told_apart() {
    let known = known_and_right(everything_moves, 0..6);
    assert!(known >= 18, "only {known} of 24 joints are known");
}
