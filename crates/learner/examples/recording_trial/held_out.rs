//! Checks a fit on poses that it never saw.

use estimator::{Fit, Observations, Track};
use nalgebra::{Isometry3, Point3};

/// Splits the poses into ones to fit and ones to predict. Whole blocks are held out,
/// because neighbors in a recording look alike. The reference pose is always fitted.
pub fn split(poses: usize, block: usize, parts: usize) -> (Vec<usize>, Vec<usize>) {
    (0..poses).partition(|&pose| pose == 0 || (pose - 1) / block % parts != parts - 1)
}

/// The data of the given poses only.
pub fn only(seen: &Observations, poses: &[usize]) -> Observations {
    let pick = |track: &Track| Track {
        camera: track.camera,
        pixels: poses.iter().map(|&pose| track.pixels[pose]).collect(),
        blur: poses.iter().map(|&pose| track.blur_at(pose)).collect(),
    };
    Observations {
        picture_sizes: seen.picture_sizes.clone(),
        motors: poses
            .iter()
            .map(|&pose| seen.motors[pose].clone())
            .collect(),
        tracks: seen.tracks.iter().map(pick).collect(),
    }
}

/// Where the fit puts a point of a track when the motors stand at `pose`. `None` when the
/// fit does not know the point or a joint that carries it.
fn predict(fit: &Fit, reference: &[f64], pose: &[f64], track: usize) -> Option<[f64; 2]> {
    let link = fit.structure.link_of_track[track]?;
    let chain = fit.structure.chain(link);
    if chain.iter().any(|&joint| !fit.solved[joint]) {
        return None;
    }
    let place: Point3<f64> = fit.points[track]?;
    let motion = chain.iter().fold(Isometry3::identity(), |total, &joint| {
        let drives = &fit.structure.drives[joint];
        let moved: f64 = drives
            .iter()
            .map(|&(motor, share)| share * (pose[motor] - reference[motor]))
            .sum();
        total * fit.screws[joint].motion(fit.ratios[joint] * moved)
    });
    let in_camera = fit.to_camera[0] * (motion * place);
    let pixel = fit.lenses[0].project(&in_camera)?;
    Some([pixel.x, pixel.y])
}

/// The middle and the largest distance, and the share of distances within 2 pixels.
fn summary(mut misses: Vec<f64>) -> String {
    misses.sort_by(f64::total_cmp);
    let at = |share: f64| misses[((misses.len() - 1) as f64 * share) as usize];
    let near = misses.iter().filter(|miss| **miss <= 2.0).count();
    format!(
        "median {:.2}, 90% {:.2}, 99% {:.2}, worst {:.2} px; {:.1}% within 2 px",
        at(0.5),
        at(0.9),
        at(0.99),
        at(1.0),
        100.0 * near as f64 / misses.len() as f64
    )
}

/// The distance between predicted and seen pixels in the held-out poses, beside the same
/// distance for a prediction that nothing moves.
pub fn score(fit: &Fit, seen: &Observations, test: &[usize], scale: f64) -> String {
    let (mut model, mut still) = (vec![], vec![]);
    for (index, track) in seen.tracks.iter().enumerate() {
        for &pose in test {
            let predicted = predict(fit, &seen.motors[0], &seen.motors[pose], index);
            let (Some(at), Some(pixel), Some(start)) =
                (predicted, track.pixels[pose], track.pixels[0])
            else {
                continue;
            };
            model.push((at[0] - pixel[0]).hypot(at[1] - pixel[1]) / scale);
            still.push((start[0] - pixel[0]).hypot(start[1] - pixel[1]) / scale);
        }
    }
    if model.is_empty() {
        return "no held-out point can be predicted".into();
    }
    format!(
        "held-out pixels compared: {}\n  the fit:        {}\n  nothing moves:  {}",
        model.len(),
        summary(model),
        summary(still)
    )
}

/// The angle between the axes of two fits for each motor that both solve.
pub fn axes_apart(one: &Fit, other: &Fit) -> String {
    let motors = 0..one.structure.notes.len();
    let apart: Vec<String> = motors
        .map(|motor| {
            let joints = [one, other].map(|fit| fit.structure.joint_of(motor));
            let [Some(a), Some(b)] = joints else {
                return "-".into();
            };
            // The two fits share the frame of the camera, because it did not move.
            let turned = [(one, a), (other, b)].map(|(fit, joint)| {
                fit.to_camera[0].rotation * fit.screws[joint].direction.into_inner()
            });
            format!("{:.1}", turned[0].angle(&turned[1]).to_degrees())
        })
        .collect();
    format!(
        "axis angle between the two fits, by motor (deg): {}",
        apart.join(" ")
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn whole_blocks_are_held_out_and_the_reference_is_not() {
        let (train, test) = split(11, 2, 5);
        assert_eq!(test, [9, 10]);
        assert_eq!(train, [0, 1, 2, 3, 4, 5, 6, 7, 8]);
    }

    #[test]
    fn only_the_given_poses_are_kept() {
        let seen = Observations {
            picture_sizes: vec![[640.0, 480.0]],
            motors: vec![vec![0.0], vec![1.0], vec![2.0]],
            tracks: vec![Track::new(
                0,
                vec![Some([1.0, 1.0]), None, Some([3.0, 3.0])],
            )],
        };
        let part = only(&seen, &[0, 2]);
        assert_eq!(part.motors, [[0.0], [2.0]]);
        assert_eq!(part.tracks[0].pixels, [Some([1.0, 1.0]), Some([3.0, 3.0])]);
    }
}
