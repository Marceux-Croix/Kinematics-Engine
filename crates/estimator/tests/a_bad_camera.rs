//! A second camera that sees the machine badly does not spoil what the first one shows.

mod common;

use common::{machine::watch_machine, *};
use estimator::{Observations, find_structure, fit};
use sim::random_arm;

const NOISE: f64 = 0.3;

fn known(seen: &Observations) -> usize {
    let fit = fit(seen, &find_structure(seen, NOISE), NOISE).unwrap();
    let joints = 0..fit.solved.len();
    joints.filter(|&joint| fit.doubt(joint).is_none()).count()
}

/// The second camera shows another machine that makes the same moves, so it learns wrong axes.
fn with_a_bad_second_camera(case: &Case, seed: u64) -> Observations {
    let motors = case.seen.motors.clone();
    let other = watch_machine(random_arm(seed + 50, 5), seed + 50, 2, NOISE, motors);
    let mut seen = case.seen.clone();
    seen.tracks.retain(|track| track.camera == 0);
    let wrong = other.seen.tracks.into_iter();
    seen.tracks.extend(wrong.filter(|track| track.camera == 1));
    seen
}

#[test]
fn two_cameras_are_not_worse_than_the_good_one() {
    for seed in [0, 2] {
        let case = watch(seed, 5, 2, NOISE);
        let mut one = case.seen.clone();
        one.tracks.retain(|track| track.camera == 0);
        one.picture_sizes.truncate(1);
        let alone = known(&one);
        let both = with_a_bad_second_camera(&case, seed);
        let answer = fit(&both, &find_structure(&both, NOISE), NOISE).unwrap();
        let joints = 0..answer.solved.len();
        let sure: Vec<usize> = joints.filter(|&j| answer.doubt(j).is_none()).collect();
        println!(
            "machine {seed}: one camera knows {alone}, two know {}",
            sure.len()
        );
        assert_eq!(alone, 5);
        assert!(sure.len() >= alone);
        let errors = axis_errors(&case, &answer);
        assert!(
            sure.iter().all(|&joint| errors[joint] < 3.0),
            "{errors:.2?}"
        );
    }
}
