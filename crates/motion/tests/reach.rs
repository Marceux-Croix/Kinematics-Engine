//! Reaches points on simulated arms whose design is known.

use motion::{find_tip, point_under_pixel, reach_point};
use nalgebra::Point3;
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::{desktop_arm, random_arm, webcam};

#[test]
fn reaches_places_that_the_arm_can_reach() {
    let mut rng = StdRng::seed_from_u64(1);
    let mut missed = 0;
    for seed in 0..30 {
        let arm = random_arm(seed, 6).mechanism;
        let tip = find_tip(&arm).unwrap();
        let mut pose = || -> Vec<f64> {
            let ranges = arm.joints.iter().map(|joint| joint.range.value);
            ranges
                .map(|[low, high]| rng.random_range(0.6 * low..0.6 * high))
                .collect()
        };
        let (start, goal) = (pose(), pose());
        let target = tip.place(&arm, &goal).unwrap();
        let reached = reach_point(&arm, &tip, &target, &start).unwrap();
        let place = tip.place(&arm, &reached.positions).unwrap();
        assert!(((place - target).norm() - reached.miss).abs() < 1e-9);
        for (position, joint) in reached.positions.iter().zip(&arm.joints) {
            let [low, high] = joint.range.value;
            assert!((low..=high).contains(position));
        }
        missed += usize::from(reached.miss > 1e-3);
    }
    assert!(missed <= 2, "{missed} of 30 targets were missed");
}

#[test]
fn a_target_out_of_reach_is_reported_as_missed() {
    let arm = desktop_arm().mechanism;
    let tip = find_tip(&arm).unwrap();
    let reached = reach_point(&arm, &tip, &Point3::new(3.0, 0.0, 0.0), &[0.1; 6]).unwrap();
    assert!(reached.miss > 2.0);
}

#[test]
fn a_pixel_and_its_point_agree() {
    let eye = Point3::new(0.7, -0.5, 0.5);
    let camera = webcam("test", eye, Point3::new(0.0, 0.0, 0.2), 60.0, [1280, 720]);
    let point = Point3::new(0.1, 0.15, 0.3);
    let pixel = camera.project(&point).unwrap();
    let found = point_under_pixel(&camera, [pixel.x, pixel.y], &point).unwrap();
    assert!((found - point).norm() < 1e-6);
}
