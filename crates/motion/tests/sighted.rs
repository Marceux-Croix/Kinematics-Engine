use mechanism::{CameraModel, Mechanism, link_poses};
use motion::{Sighting, find_tip, sight_tip};
use nalgebra::{Point3, Translation3, Vector3};
use sim::{design_by_name, webcam};

/// The desktop arm with two cameras, and points around the end of its last part.
fn arm() -> (Mechanism, Vec<Point3<f64>>) {
    let mut model = design_by_name("desktop").unwrap().mechanism;
    let target = Point3::new(0.0, 0.0, 0.24);
    model.cameras = [(0.62, -0.42), (-0.2, -0.75)]
        .map(|(x, y)| webcam("w", Point3::new(x, y, 0.45), target, 55.0, [1280, 720]))
        .to_vec();
    let tip = find_tip(&model).unwrap();
    let points = (0..12)
        .map(|number| {
            let turn = f64::from(number) * 2.4;
            let along = f64::from(number % 4) * 0.012;
            tip.point + Vector3::new(0.02 * turn.cos(), 0.02 * turn.sin(), -along)
        })
        .collect();
    (model, points)
}

fn pose(model: &Mechanism) -> Vec<f64> {
    vec![0.3; model.joints.len()]
}

/// What the cameras see when the part is `shift` away from where the model has it.
fn seen(model: &Mechanism, points: &[Point3<f64>], shift: Vector3<f64>) -> Vec<Sighting> {
    let link = find_tip(model).unwrap().link;
    let moved = Translation3::from(shift) * link_poses(model, &pose(model)).unwrap()[link.0];
    let cameras: &[CameraModel] = &model.cameras;
    let all = cameras.iter().enumerate().flat_map(|(camera, eye)| {
        points.iter().map(move |&point| {
            let pixel = eye.project(&(moved * point)).unwrap();
            Sighting {
                camera,
                point,
                pixel: [pixel.x, pixel.y],
                blur: 1.0,
            }
        })
    });
    all.collect()
}

#[test]
fn a_part_that_is_off_is_found_where_it_really_is_despite_wrong_points() {
    let (model, points) = arm();
    let tip = find_tip(&model).unwrap();
    let shift = Vector3::new(0.004, -0.003, 0.005);
    let mut sightings = seen(&model, &points, shift);
    for wrong in [1, 8, 15] {
        sightings[wrong].pixel[0] += 60.0;
    }
    let found = sight_tip(&model, &tip, &pose(&model), &sightings, 0.4).unwrap();
    let truth = tip.place(&model, &pose(&model)).unwrap() + shift;
    assert!(
        (found.place - truth).norm() < 0.001,
        "{:?}",
        found.place - truth
    );
    assert_eq!(found.used, sightings.len() - 3);
    assert!(found.spread < 0.002, "{}", found.spread);
}

#[test]
fn too_few_points_say_nothing() {
    let (model, points) = arm();
    let tip = find_tip(&model).unwrap();
    let sightings = seen(&model, &points[..3], Vector3::zeros());
    assert!(sight_tip(&model, &tip, &pose(&model), &sightings, 0.4).is_none());
}
