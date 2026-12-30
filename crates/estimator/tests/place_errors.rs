//! The stored errors of places are true: when the same machine is learned again and again with new
//! random errors in the pictures, the places scatter about as much as the model says.

mod common;

use common::*;
use estimator::{find_structure, fit, to_mechanism};
use mechanism::{Mechanism, MotorAddress};
use nalgebra::Vector3;
use rand::{SeedableRng, rngs::StdRng};

const NOISE: f64 = 0.3;
const RUNS: u64 = 8;
const JOINTS: usize = 4;

/// Learns the machine of `case`, which was watched without errors, with new random errors.
fn learn(case: &Case, seed: u64) -> Mechanism {
    let mut rng = StdRng::seed_from_u64(seed);
    let mut seen = case.seen.clone();
    let pixels = seen
        .tracks
        .iter_mut()
        .flat_map(|track| track.pixels.iter_mut().flatten());
    for side in pixels.flatten() {
        *side += NOISE * gaussian(&mut rng);
    }
    let fit = fit(&seen, &find_structure(&seen, NOISE), NOISE).unwrap();
    let names: Vec<_> = (0..JOINTS).map(|m| MotorAddress(m.to_string())).collect();
    to_mechanism(&fit, &seen, &names)
}

/// The usual distance of the places from their mean.
fn scatter(places: &[Vector3<f64>]) -> f64 {
    let mean = places.iter().sum::<Vector3<f64>>() / places.len() as f64;
    let sum: f64 = places
        .iter()
        .map(|place| (place - mean).norm_squared())
        .sum();
    (sum / (places.len() - 1) as f64).sqrt()
}

#[test]
fn places_scatter_as_much_as_the_model_says() {
    let (mut points, mut cameras) = (vec![], vec![]);
    for (seed, count) in [(0, 1), (2, 1), (1, 2), (3, 2)] {
        let case = watch(seed, JOINTS, count, 0.0);
        let models: Vec<Mechanism> = std::thread::scope(|scope| {
            let runs: Vec<_> = (0..RUNS)
                .map(|run| {
                    scope.spawn({
                        let case = &case;
                        move || learn(case, run)
                    })
                })
                .collect();
            runs.into_iter().map(|run| run.join().unwrap()).collect()
        });
        for link in 1..=JOINTS {
            let counts = models.iter().map(|model| model.links[link].points.len());
            let fewest = counts.clone().min().unwrap();
            // A run that dropped a point has the others at other places in its list.
            if counts.max().unwrap() != fewest {
                continue;
            }
            for index in 0..fewest {
                let own = models.iter().map(|model| &model.links[link].points[index]);
                let places: Vec<_> = own.clone().map(|point| point.value.coords).collect();
                let told = median(own.map(|point| point.deviation.unwrap()).collect());
                points.push(scatter(&places) / told);
            }
        }
        for camera in 0..count {
            let own = models.iter().map(|model| &model.cameras[camera].pose);
            let places: Vec<_> = own
                .clone()
                .map(|pose| pose.value.translation.vector)
                .collect();
            let told = median(own.map(|pose| pose.deviation.unwrap()).collect());
            cameras.push(scatter(&places) / told);
        }
    }
    println!(
        "{} points, scatter / told: middle {:.2}",
        points.len(),
        median(points.clone())
    );
    println!("cameras, scatter / told: {cameras:.2?}");
    assert!(
        points.len() > 60,
        "only {} points were compared",
        points.len()
    );
    let middle = median(points);
    // The told error may be too large, because it also covers errors that are not random.
    assert!((0.3..1.5).contains(&middle), "points: {middle}");
    assert!(
        cameras.iter().all(|ratio| (0.2..2.0).contains(ratio)),
        "{cameras:?}"
    );
}

#[test]
fn no_place_and_no_kind_claims_to_be_exact() {
    let model = learn(&watch(0, JOINTS, 2, 0.0), 1);
    for point in model.links.iter().flat_map(|link| &link.points) {
        assert!(point.deviation.is_none_or(|error| error > 0.0));
    }
    assert!(
        model
            .links
            .iter()
            .flat_map(|link| &link.points)
            .any(|p| p.deviation.is_some())
    );
    assert!(
        model
            .cameras
            .iter()
            .all(|c| c.pose.deviation.is_some_and(|error| error > 0.0))
    );
    assert!(
        model
            .joints
            .iter()
            .all(|joint| joint.kind.deviation.is_none())
    );
}
