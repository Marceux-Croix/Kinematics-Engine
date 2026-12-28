//! Plans 500 random moves around the arm itself, the table and marked boxes.

use mechanism::link_poses;
use motion::{
    Block, ContactChecker, NoPath, Pace, Surroundings, Trajectory, find_path, find_tip, tip_goal,
};
use nalgebra::Point3;
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::desktop_arm;
use std::time::{Duration, Instant};

fn surroundings() -> Surroundings {
    let block = |low: [f64; 3], high: [f64; 3]| Block {
        low: low.into(),
        high: high.into(),
    };
    Surroundings {
        blocks: vec![
            block([0.15, -0.10, 0.0], [0.25, 0.10, 0.25]),
            block([-0.30, 0.10, 0.0], [-0.10, 0.30, 0.15]),
        ],
        table: Some(0.0),
    }
}

/// Written on its own, without the planner's distance code: points along every
/// link, tested against boxes, the table and the other links' center lines.
fn touches(positions: &[f64], around: &Surroundings) -> bool {
    let arm = desktop_arm().mechanism;
    let poses = link_poses(&arm, positions).unwrap();
    let line = |link: usize| -> Vec<(Point3<f64>, f64)> {
        let (start, end, radius) = arm.links[link].shape[0];
        let along = (0..=20).map(move |i| start + (end - start) * (f64::from(i) / 20.0));
        let pose = poses[link];
        along.map(move |point| (pose * point, radius)).collect()
    };
    let in_block = |(point, radius): &(Point3<f64>, f64)| {
        around.blocks.iter().any(|block| {
            (0..3).all(|axis| {
                (block.low[axis] - 0.5 * radius..block.high[axis] + 0.5 * radius)
                    .contains(&point[axis])
            })
        })
    };
    let links = arm.links.len();
    let hit_block = (1..links).flat_map(&line).any(|spot| in_block(&spot));
    let hit_table = (2..links)
        .flat_map(&line)
        .any(|(point, radius)| point.z < 0.9 * radius);
    let hit_self = (0..links).any(|a| {
        (a + 3..links).any(|b| {
            line(a)
                .iter()
                .any(|(p, r)| line(b).iter().any(|(q, s)| (p - q).norm() < 0.9 * (r + s)))
        })
    });
    hit_block || hit_table || hit_self
}

#[test]
fn five_hundred_random_moves_touch_nothing() {
    let arm = desktop_arm().mechanism;
    let around = surroundings();
    let checker = ContactChecker::new(&arm, &around, 0.005);
    let ranges: Vec<[f64; 2]> = arm.joints.iter().map(|joint| joint.range.value).collect();
    let mut rng = StdRng::seed_from_u64(5);
    let mut free_pose = || loop {
        let pose: Vec<f64> = ranges
            .iter()
            .map(|[a, b]| rng.random_range(*a..*b))
            .collect();
        if checker.is_free(&pose) {
            return pose;
        }
    };
    let mut here = free_pose();
    let (mut around_something, mut no_path) = (0, 0);
    let mut times = vec![];
    for _ in 0..500 {
        let goal = free_pose();
        let start = Instant::now();
        let path = find_path(&checker, &ranges, &here, &goal);
        times.push(start.elapsed());
        let Ok(path) = path else {
            no_path += 1;
            continue;
        };
        around_something += usize::from(path.len() > 2);
        let trajectory = Trajectory::new(&path, &Pace::default());
        let count = trajectory.duration().as_millis() as u64 / 20;
        for index in 0..=count {
            let pose = trajectory.at(Duration::from_millis(20 * index));
            assert!(!touches(&pose, &around), "contact at {pose:?}");
        }
        here = goal;
    }
    times.sort();
    println!("{around_something} went around something, {no_path} had no path");
    println!(
        "planning: middle {:?}, longest {:?}",
        times[250], times[499]
    );
    assert!(around_something > 50);
    assert!(no_path < 25);
}

/// K2, from tip targets: each one is a place that some free pose reaches.
#[test]
fn five_hundred_tip_targets_are_reached_without_contact() {
    let arm = desktop_arm().mechanism;
    let around = surroundings();
    let checker = ContactChecker::new(&arm, &around, 0.005);
    let ranges: Vec<[f64; 2]> = arm.joints.iter().map(|joint| joint.range.value).collect();
    let tip = find_tip(&arm).unwrap();
    let mut rng = StdRng::seed_from_u64(11);
    let mut here = vec![0.0, 0.0, 0.5, 0.0, 0.0, 0.0];
    let (mut reached, mut refused) = (0, 0);
    while reached + refused < 500 {
        let ends = ranges.iter();
        let pose: Vec<f64> = ends.map(|[a, b]| rng.random_range(*a..*b)).collect();
        if !checker.is_free(&pose) {
            continue;
        }
        let target = tip.place(&arm, &pose).unwrap();
        let path = tip_goal(&arm, &checker, &target, &here)
            .ok()
            .and_then(|goal| find_path(&checker, &ranges, &here, &goal).ok());
        let Some(path) = path else {
            refused += 1;
            continue;
        };
        let trajectory = Trajectory::new(&path, &Pace::default());
        for pose in trajectory.samples(200) {
            assert!(!touches(&pose, &around), "contact at {pose:?}");
        }
        here = path[path.len() - 1].clone();
        let miss = (tip.place(&arm, &here).unwrap() - target).norm();
        assert!(miss < 0.004, "the tip misses by {miss}");
        reached += 1;
    }
    println!("{reached} reached, {refused} refused");
    assert!(refused <= 15);
}

#[test]
fn a_blocked_target_is_named() {
    let arm = desktop_arm().mechanism;
    let around = surroundings();
    let checker = ContactChecker::new(&arm, &around, 0.005);
    let ranges: Vec<[f64; 2]> = arm.joints.iter().map(|joint| joint.range.value).collect();
    let into_table = [0.0, 1.7, 1.2, 0.0, 0.0, 0.0];
    let result = find_path(&checker, &ranges, &[0.0; 6], &into_table);
    assert_eq!(result, Err(NoPath::GoalBlocked));
}

/// Two high walls stand beside the arm, and joint 2 may not lift it over them.
#[test]
fn a_walled_in_target_has_no_path() {
    let arm = desktop_arm().mechanism;
    let walls = Surroundings {
        blocks: [[0.12, 0.8], [-0.8, -0.12]]
            .map(|[from, to]| Block {
                low: Point3::new(-0.01, from, 0.0),
                high: Point3::new(0.01, to, 0.9),
            })
            .to_vec(),
        table: None,
    };
    let checker = ContactChecker::new(&arm, &walls, 0.0);
    let mut ranges: Vec<[f64; 2]> = arm.joints.iter().map(|joint| joint.range.value).collect();
    ranges[1] = [1.2, 1.5];
    ranges[2] = [-0.3, 0.3];
    let (front, back) = (
        [0.0, 1.3, 0.0, 0.0, 0.0, 0.0],
        [2.6, 1.3, 0.0, 0.0, 0.0, 0.0],
    );
    assert!(checker.is_free(&front) && checker.is_free(&back));
    let result = find_path(&checker, &ranges, &front, &back);
    assert_eq!(result, Err(NoPath::NotFound));
}
