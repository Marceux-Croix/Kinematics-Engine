//! Tells which joints may slide, from the paths of the points in the picture alone.
//!
//! What goes in: the data with single moves. What comes out: for each joint, whether it may be
//! a slide. When a part slides, all its points move in one direction in space. In the picture
//! their paths are straight lines that meet in one place, or never. A point `x` that has slid
//! by `q` is seen at `(x + q k a) / (1 + q k b)`. Here `a` and `b` are the same for all points,
//! and only `k` differs, because it depends on the distance from the camera. The test needs no
//! knowledge of the lens. A joint whose paths bend can only turn, so for most joints the longer
//! comparison in `kinds` is not needed.

use crate::{Observations, Structure, structure::responses_to};
use nalgebra::{Matrix2x3, Matrix3, SymmetricEigen, Vector2, Vector3};

/// A camera with fewer paths than this does not judge.
const FEWEST_POINTS: usize = 4;
/// The largest usual error of a straight path: a multiple of the noise, or a share of the
/// length of the path, whichever is larger. A lens that bends lines makes good paths miss by a
/// little.
const STRAIGHT: [f64; 2] = [3.0, 0.03];
/// Rounds of the fit. After each one, wrong places count less.
const ROUNDS: usize = 12;

/// The path of one point in the picture. Lengths are in widths of the picture, from its middle.
struct Path {
    /// The place in the reference pose.
    start: Vector2<f64>,
    /// The later places, each with the movement of the motor.
    places: Vec<(f64, Vector2<f64>)>,
}

/// Returns, for each joint, whether all its points move along straight paths that belong
/// together. `single` has poses in which each joint moves alone.
pub(crate) fn may_slide(single: &Observations, structure: &Structure, noise: f64) -> Vec<bool> {
    (0..single.motor_count())
        .map(|motor| {
            let mut moved = responses_to(single, motor, noise);
            // Two joints with the same motor share the moves but not the points.
            for (moved, link) in moved.iter_mut().zip(&structure.link_of_track) {
                if !link.is_some_and(|link| structure.chain(link).contains(&motor)) {
                    *moved = None;
                }
            }
            // Each camera has its own directions in the picture, so it judges alone. One camera
            // that sees a bend is enough to exclude a slide.
            let judged: Vec<bool> = (0..single.picture_sizes.len())
                .filter_map(|camera| {
                    let paths = paths(single, motor, camera, &moved);
                    let width = single.picture_sizes[camera][0];
                    (paths.len() >= FEWEST_POINTS).then(|| are_straight(&paths, noise / width))
                })
                .collect();
            !judged.is_empty() && judged.iter().all(|straight| *straight)
        })
        .collect()
}

/// Returns the paths of the points of one camera that the motor moves, in widths of the picture
/// from its middle.
fn paths(single: &Observations, motor: usize, camera: usize, moved: &[Option<bool>]) -> Vec<Path> {
    let [width, height] = single.picture_sizes[camera];
    let middle = Vector2::new(width, height) / 2.0;
    let poses = single.poses_of_motor_alone(motor);
    let place = |pixel: [f64; 2]| (Vector2::from(pixel) - middle) / width;
    let path = |track: &crate::Track| {
        let places = poses
            .iter()
            .filter_map(|&pose| Some((single.moved(pose, motor), place(track.pixels[pose]?))));
        Some(Path {
            start: place(track.pixels[0]?),
            places: places.collect(),
        })
    };
    let own = single.tracks.iter().zip(moved);
    own.filter(|(track, moved)| track.camera == camera && **moved == Some(true))
        .filter_map(|(track, _)| path(track))
        .collect()
}

/// Returns whether one sliding motion explains all paths. `noise` is the usual tracking error,
/// in widths of the picture.
fn are_straight(paths: &[Path], noise: f64) -> bool {
    let toward = common_direction(paths);
    let mut misses = vec![];
    let mut lengths = vec![];
    for path in paths {
        let depth = depth(path, &toward);
        for (amount, place) in &path.places {
            misses.push((seen_at(path, &toward, depth * amount) - place).norm());
            lengths.push((place - path.start).norm());
        }
    }
    let [Some(miss), Some(length)] = [misses, lengths].map(middle) else {
        return false;
    };
    miss < (STRAIGHT[0] * noise).max(STRAIGHT[1] * length)
}

/// Returns where a point of a sliding part is seen, by the formula at the top of this file.
/// `toward` holds `a` and `b`, and `step` is `q k`.
fn seen_at(path: &Path, toward: &Vector3<f64>, step: f64) -> Vector2<f64> {
    (path.start + toward.xy() * step) / (1.0 + toward.z * step)
}

/// Returns the common direction of all paths in the picture: `a` and `b` in the formula at the
/// top of this file. The start of a point, each of its later places and this direction lie on
/// one line. So it is the direction that is most nearly at right angles to the normals of all
/// these lines. Places far off lose their pull.
///
/// An error of a place moves its line by more when the direction is farther from the point.
/// Without a correction for that, short paths with some noise all seem to meet in the middle of
/// the part.
fn common_direction(paths: &[Path]) -> Vector3<f64> {
    let lines: Vec<(Vector3<f64>, Vector2<f64>)> = paths
        .iter()
        .flat_map(|path| {
            let start = path.start.push(1.0);
            let places = path.places.iter();
            places.map(move |(_, p)| (start.cross(&p.push(1.0)), path.start))
        })
        .collect();
    let mut weights = vec![1.0; lines.len()];
    let mut toward = Vector3::x();
    for _ in 0..ROUNDS {
        let (mut square, mut lever) = (Matrix3::zeros(), Matrix3::zeros());
        for ((line, start), weight) in lines.iter().zip(&weights) {
            square += line * line.transpose() * *weight;
            let effect = Matrix2x3::new(1.0, 0.0, -start.x, 0.0, 1.0, -start.y);
            lever += effect.transpose() * effect * *weight;
        }
        // When all points are nearly in one place, the correction has no value in some
        // directions. A very small amount in all directions keeps the calculation possible.
        lever += Matrix3::identity() * (1e-9 * lever.trace());
        let Some(unscale) = lever.cholesky().and_then(|half| half.l().try_inverse()) else {
            return toward;
        };
        let eigen = SymmetricEigen::new(unscale * square * unscale.transpose());
        let lowest = eigen.eigenvectors.column(eigen.eigenvalues.imin());
        toward = (unscale.transpose() * lowest).normalize();
        let off: Vec<f64> = lines
            .iter()
            .map(|(line, start)| {
                let lever = toward.xy() - start * toward.z;
                line.dot(&toward).abs() / lever.norm().max(1e-9)
            })
            .collect();
        let usual = middle(off.clone()).unwrap_or(0.0).max(1e-9);
        for (weight, off) in weights.iter_mut().zip(off) {
            *weight = (2.0 * usual / off).min(1.0);
        }
    }
    toward
}

/// Returns how far the point goes for each unit of motor movement (`k` in the formula at the
/// top of this file): the middle of what each of its places shows.
fn depth(path: &Path, toward: &Vector3<f64>) -> f64 {
    let steps = path.places.iter().filter_map(|(amount, place)| {
        let along = toward.xy() - place * toward.z;
        let length = along.norm_squared() * amount;
        (length != 0.0).then(|| (place - path.start).dot(&along) / length)
    });
    middle(steps.collect()).unwrap_or(0.0)
}

/// Returns the middle value, or `None` for an empty list.
fn middle(mut values: Vec<f64>) -> Option<f64> {
    values.sort_by(f64::total_cmp);
    values.get(values.len() / 2).copied()
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Point3, UnitQuaternion};

    /// Paths of a few points in front of a camera, seen with small errors.
    fn seen(motion: impl Fn(f64, Point3<f64>) -> Point3<f64>) -> Vec<Path> {
        let look = |p: Point3<f64>| Vector2::new(p.x, p.y) * (0.9 / p.z);
        (0..12)
            .map(|index| {
                let (a, b) = ((index % 4) as f64, (index / 4) as f64);
                let point = Point3::new(0.1 * a - 0.2, 0.1 * b, 1.0 + 0.03 * a * b);
                let error = |n: f64| Vector2::new((7.0 * n).sin(), (9.0 * n).cos()) * 2e-4;
                let amounts = [-0.45, -0.3, -0.15, 0.15, 0.3, 0.45];
                let places = amounts.map(|q| (q, look(motion(q, point)) + error(q + a + b)));
                Path {
                    start: look(point),
                    places: places.to_vec(),
                }
            })
            .collect()
    }

    const NOISE: f64 = 2.5e-4;

    #[test]
    fn a_part_that_slides_toward_the_camera_or_past_it_is_straight() {
        for way in [[0.3, 0.1, 0.0], [0.1, 0.0, 0.4], [0.0, 0.0, -0.5]] {
            let paths = seen(|q, point| point + Vector3::from(way) * q);
            assert!(are_straight(&paths, NOISE), "{way:?}");
        }
    }

    #[test]
    fn a_small_part_that_slides_a_few_pixels_is_straight() {
        let look = |p: Point3<f64>| Vector2::new(p.x, p.y) * (0.9 / p.z);
        let path = |index: usize| {
            let (a, b) = ((index % 4) as f64, (index / 4) as f64);
            let point = Point3::new(0.01 * a, 0.012 * b, 1.0 + 0.003 * a * b);
            let error = |n: f64| Vector2::new((7.0 * n).sin(), (9.0 * n).cos()) * 3e-4;
            let amounts = [-0.45, -0.3, -0.15, 0.15, 0.3, 0.45];
            let slid = |q: f64| look(point + Vector3::new(0.01 * q, 0.001 * q, 0.002 * q));
            Path {
                start: look(point),
                places: amounts
                    .map(|q| (q, slid(q) + error(5.0 * q + a + b)))
                    .to_vec(),
            }
        };
        let paths: Vec<Path> = (0..12).map(path).collect();
        let toward = common_direction(&paths);
        let way = toward.xy() - paths[5].start * toward.z;
        assert!(way.x.abs() > 5.0 * way.y.abs(), "{toward:?}");
        assert!(are_straight(&paths, 2.0 * NOISE));
    }

    #[test]
    fn a_part_that_turns_is_not_straight() {
        for axis in [Vector3::z(), Vector3::x(), Vector3::new(1.0, 1.0, 1.0)] {
            let center = Point3::new(0.05, 0.3, 1.1);
            let paths = seen(|q, point| {
                center + UnitQuaternion::from_scaled_axis(axis * q) * (point - center)
            });
            assert!(!are_straight(&paths, NOISE), "{axis:?}");
        }
    }

    #[test]
    fn two_parts_that_slide_different_ways_do_not_belong_together() {
        let paths = seen(|q, point| {
            let way = if point.x < 0.0 { 0.3 } else { -0.3 };
            point + Vector3::new(way, 0.1, 0.0) * q
        });
        assert!(!are_straight(&paths, NOISE));
    }
}
