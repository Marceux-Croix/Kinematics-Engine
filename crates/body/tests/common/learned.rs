//! Makes a model as the program learns it: from the truth, with followed points, rough
//! capsules and errors of the joints.

use super::scenery::{Case, Scenery};
use mechanism::{CameraModel, Learned, Mechanism, far_point, joint_motion, link_poses};
use nalgebra::{Isometry3, Matrix3, Point2, Point3, Unit, UnitQuaternion, Vector2, Vector3};
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::{Facet, Mesh};

/// Followed points on each part.
const POINTS: usize = 40;
/// Pictures that decide which points can be seen.
const LOOKS: usize = 8;
/// Pictures from which the place of a point is calculated.
const TRACKED: usize = 40;
/// The usual error of a followed point, in pixels.
const NOISE: f64 = 0.4;
/// Joints at the end of the arm that have errors.
const WRONG_JOINTS: usize = 3;

/// A learned model and the true places of its points.
pub struct Model {
    pub mechanism: Mechanism,
    /// For each link, the true places of the points, in the order of the learned ones.
    pub truth: Vec<Vec<Point3<f64>>>,
}

/// Makes the model for a run.
pub fn learn(case: &Case, scenery: &Scenery) -> Model {
    let design = scenery.world.design();
    let mesh = design.mesh.as_ref().expect("an arm with a mesh");
    let mut rng = StdRng::seed_from_u64(case.seed + 1000);
    let truth = visible_points(scenery, mesh, &mut rng);
    let mut model = design.mechanism.clone();
    model.cameras = scenery.cameras.clone();
    let first = model.joints.len().saturating_sub(WRONG_JOINTS);
    for (index, start) in design.start.iter().enumerate().skip(first) {
        tilt(&mut model, index, *start, case.tilt.to_radians(), &mut rng);
    }
    let step = scenery.positions.len().div_ceil(TRACKED);
    let looks: Vec<_> = scenery.positions.iter().step_by(step).collect();
    let poses = |mechanism: &Mechanism| -> Vec<Vec<Isometry3<f64>>> {
        let poses = looks
            .iter()
            .map(|at| link_poses(mechanism, at).expect("a valid design"));
        poses.collect()
    };
    let (true_poses, model_poses) = (poses(&design.mechanism), poses(&model));
    for (link, places) in truth.iter().enumerate() {
        let learned = places.iter().map(|place| {
            let mut sights = vec![];
            for (true_poses, model_poses) in true_poses.iter().zip(&model_poses) {
                for camera in &scenery.cameras {
                    if let Some(pixel) = camera.project(&(true_poses[link] * place)) {
                        let mut noise = || rng.random_range(-1.7 * NOISE..1.7 * NOISE);
                        let pixel = pixel + Vector2::new(noise(), noise());
                        sights.push((camera, model_poses[link], pixel));
                    }
                }
            }
            Learned::estimated(place_from(&sights, *place), 0.0)
        });
        model.links[link].points = learned.collect();
        model.links[link].shape = rough_shape(&model, link);
    }
    Model {
        mechanism: model,
        truth,
    }
}

/// Turns the axis of a joint by an angle in a random direction. The arm looks as before at the
/// position `start`.
fn tilt(model: &mut Mechanism, index: usize, start: f64, angle: f64, rng: &mut StdRng) {
    let joint = &mut model.joints[index];
    let before = joint_motion(joint, start);
    let random = Vector3::from([0; 3].map(|_| rng.random_range(-1.0..1.0)));
    let across = joint.axis.value.cross(&random);
    let turn = UnitQuaternion::from_axis_angle(&Unit::new_normalize(across), angle);
    joint.axis.value = turn * joint.axis.value;
    joint.origin.value = joint.origin.value * before * joint_motion(joint, start).inverse();
}

/// Random places on each moving part that a camera sees in some pictures.
fn visible_points(scenery: &Scenery, mesh: &Mesh, rng: &mut StdRng) -> Vec<Vec<Point3<f64>>> {
    let mechanism = &scenery.world.design().mechanism;
    let every = (scenery.positions.len() / LOOKS).max(1);
    let mut looks = vec![];
    for position in (0..scenery.positions.len()).step_by(every).take(LOOKS) {
        let poses = link_poses(mechanism, &scenery.positions[position]).expect("a valid design");
        for camera in 0..scenery.cameras.len() {
            looks.push((camera, poses.clone(), scenery.hits(camera, position)));
        }
    }
    let width = scenery.size[0] as usize;
    let sees = |link: usize, place: &Point3<f64>| {
        looks.iter().any(|(camera, poses, hits)| {
            let camera = &scenery.cameras[*camera];
            let depth = camera
                .pose
                .value
                .inverse_transform_point(&(poses[link] * place))
                .z;
            let pixel = camera.project(&(poses[link] * place));
            let pixel = pixel.filter(|p| {
                (0.0..f64::from(scenery.size[0])).contains(&p.x)
                    && (0.0..f64::from(scenery.size[1])).contains(&p.y)
            });
            let hit = pixel.and_then(|p| hits[p.y as usize * width + p.x as usize]);
            hit.is_some_and(|hit| {
                hit.link == link && (f64::from(hit.depth) - depth).abs() < 0.005 * depth
            })
        })
    };
    let links = mesh.0.iter().enumerate();
    links
        .map(|(link, facets)| {
            if link == 0 {
                return vec![];
            }
            let places = samples(facets, 40 * POINTS, rng);
            places
                .into_iter()
                .filter(|place| sees(link, place))
                .take(POINTS)
                .collect()
        })
        .collect()
}

/// Random places on triangles, spread evenly over their area.
pub fn samples(facets: &[Facet], count: usize, rng: &mut StdRng) -> Vec<Point3<f64>> {
    let corners: Vec<[Point3<f64>; 3]> = facets
        .iter()
        .map(|facet| facet.corners.map(|corner| corner.cast()))
        .collect();
    let mut sum = 0.0;
    let areas: Vec<f64> = corners
        .iter()
        .map(|[a, b, c]| {
            sum += (b - a).cross(&(c - a)).norm();
            sum
        })
        .collect();
    let place = |_| {
        let at = rng.random_range(0.0..sum);
        let [a, b, c] = corners[areas
            .partition_point(|&area| area < at)
            .min(areas.len() - 1)];
        let [mut u, mut v]: [f64; 2] = [0; 2].map(|_| rng.random_range(0.0..1.0));
        if u + v > 1.0 {
            [u, v] = [1.0 - u, 1.0 - v];
        }
        a + (b - a) * u + (c - a) * v
    };
    (0..count).map(place).collect()
}

/// The place in the frame of a part that explains best where the cameras saw a point.
fn place_from(
    sights: &[(&CameraModel, Isometry3<f64>, Point2<f64>)],
    guess: Point3<f64>,
) -> Point3<f64> {
    let mut place = guess;
    for _ in 0..8 {
        let (mut square, mut right) = (Matrix3::zeros(), Vector3::zeros());
        for (camera, pose, pixel) in sights {
            let look = |place: Point3<f64>| camera.project(&(pose * place));
            let Some(here) = look(place) else { continue };
            for axis in 0..2 {
                let slope = Vector3::from([0, 1, 2].map(|along| {
                    let mut near = place;
                    near[along] += 1e-6;
                    look(near).map_or(0.0, |near| (near[axis] - here[axis]) / 1e-6)
                }));
                square += slope * slope.transpose();
                right += slope * (pixel[axis] - here[axis]);
            }
        }
        place += square
            .try_inverse()
            .map_or(Vector3::zeros(), |inverse| inverse * right);
    }
    place
}

/// The capsules that the program gives to a part today: from its joint to each next joint, or
/// to the far end of its points, with the median distance of the points as radius.
fn rough_shape(model: &Mechanism, link: usize) -> Vec<(Point3<f64>, Point3<f64>, f64)> {
    let points: Vec<Vector3<f64>> = model.links[link]
        .points
        .iter()
        .map(|point| point.value.coords)
        .collect();
    if points.is_empty() {
        return vec![];
    }
    let next = model.joints.iter().filter(|joint| joint.parent.0 == link);
    let mut ends: Vec<Vector3<f64>> = next
        .map(|joint| joint.origin.value.translation.vector)
        .collect();
    if ends.is_empty() {
        let poses = link_poses(model, &vec![0.0; model.joints.len()]).expect("a tree");
        let joint = model.joints.iter().find(|joint| joint.child.0 == link);
        let carrier = poses[joint.expect("a joint carries it").parent.0].translation;
        let before = poses[link].inverse_transform_point(&carrier.vector.into());
        let seen = points.iter().map(|p| Point3::from(*p));
        ends.extend(far_point(seen, before).map(|end| end.coords));
    }
    let bar = |end: Vector3<f64>| {
        let along = end.try_normalize(1e-9).unwrap_or(Vector3::z());
        let mut away: Vec<f64> = points
            .iter()
            .map(|p| (p - along * p.dot(&along)).norm())
            .collect();
        away.sort_by(f64::total_cmp);
        (Point3::origin(), end.into(), away[away.len() / 2])
    };
    ends.into_iter().map(bar).collect()
}
