//! The pose on which the possible answers disagree settles the question sooner.

mod common;

use common::linkage::*;
use estimator::{Observations, best_next, most_telling};
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::{ArmDesign, four_bar, open_four_bar};
use std::ops::Range;

/// Later looks go as far as this to each side.
const SAFE: f64 = 1.2;
const MOST_MOVES: usize = 8;
const CHOICES: usize = 12;

/// The poses with the given numbers.
fn only(seen: &Observations, poses: &[usize]) -> Observations {
    let mut some = seen.clone();
    some.motors = poses
        .iter()
        .map(|&pose| seen.motors[pose].clone())
        .collect();
    for (track, all) in some.tracks.iter_mut().zip(&seen.tracks) {
        track.pixels = poses.iter().map(|&pose| all.pixels[pose]).collect();
    }
    some
}

/// Moves until the machine is known, and the verdict.
fn moves(design: &ArmDesign, seed: u64, first_reach: f64, by_question: bool) -> (usize, Verdict) {
    let mut rng = StdRng::seed_from_u64(seed);
    let mut turns = turns(first_reach);
    let first = turns.len();
    turns.extend((0..MOST_MOVES * CHOICES).map(|_| rng.random_range(-SAFE..SAFE)));
    let mut case = watch_linkage(design.clone(), seed, &turns);
    let all = case.seen.clone();
    let mut visited: Vec<usize> = (0..first).collect();
    for moved in 0..=MOST_MOVES {
        case.seen = only(&all, &visited);
        let (fit, _, verdict) = learn(&case);
        if verdict != Verdict::Unknown || moved == MOST_MOVES {
            return (moved, verdict);
        }
        // Both ways to choose get the same poses. The first one is as good as any other.
        let offered = first + moved * CHOICES;
        let poses = &all.motors[offered..offered + CHOICES];
        let best = most_telling(&fit, &case.seen, NOISE, poses).map(|best| best.index);
        let best = best.or_else(|| Some(best_next(&fit, &case.seen, NOISE, poses)?.index));
        let chosen = offered + best.filter(|_| by_question).unwrap_or(0);
        visited.push(chosen);
    }
    unreachable!()
}

/// The moves by question and at random for one machine, worked out side by side.
fn both_ways(design: &ArmDesign, seed: u64, first_reach: f64) -> [(usize, Verdict); 2] {
    std::thread::scope(|scope| {
        [true, false]
            .map(|by_question| scope.spawn(move || moves(design, seed, first_reach, by_question)))
            .map(|way| way.join().unwrap())
    })
}

/// Counts the moves by question and at random. The first look goes `first_reach` to each side.
fn compare(seeds: Range<u64>, first_reach: f64) -> [usize; 2] {
    let mut sum = [0; 2];
    let mut known = [0; 2];
    for (design, truth) in [
        (four_bar as fn(u64) -> ArmDesign, Verdict::Closed),
        (open_four_bar, Verdict::Geared),
    ] {
        for seed in seeds.clone() {
            let both = both_ways(&design(seed), seed, first_reach);
            println!(
                "{truth:?} {seed}: by question {:?}, random {:?}",
                both[0], both[1]
            );
            for (way, (moves, verdict)) in both.into_iter().enumerate() {
                assert!(
                    verdict == truth || verdict == Verdict::Unknown,
                    "seed {seed} is wrong"
                );
                sum[way] += moves;
                known[way] += usize::from(verdict == truth);
            }
        }
    }
    println!("first {first_reach}: moves by question, random {sum:?}; machines known {known:?}");
    assert!(known[0] >= known[1]);
    sum
}

// One machine, because each move takes about a minute to work out. The next test has more.
#[test]
fn a_telling_pose_settles_the_question_sooner() {
    let [by_question, random] = both_ways(&four_bar(2), 2, 0.3);
    println!("by question {by_question:?}, random {random:?}");
    assert_eq!(by_question.1, Verdict::Closed);
    assert_ne!(random.1, Verdict::Geared);
    assert!(by_question.0 < random.0);
}

// With 23 machines and a first reach of 0.3 it was 51 moves by question and 84 at random; seed 0
// of the open ones stays unknown both ways. Takes hours.
#[test]
#[ignore = "the same with more machines"]
fn telling_poses_help_on_many_machines() {
    for first_reach in [0.3, 0.45] {
        let [by_question, random] = compare(0..12, first_reach);
        assert!(by_question < random);
    }
}
