//! The answers that a search gives to a display while it runs.

use estimator::{Observations, Track};
use learner::{Explorer, InformedExplorer};
use nalgebra::Point3;
use sim::{random_arm, see_points, surface_points, webcam};

/// A two-joint arm that one camera saw exactly, each joint alone.
fn watched() -> Observations {
    let design = random_arm(3, 2);
    let size = [1280.0, 720.0];
    let camera = webcam(
        "test",
        Point3::new(0.9, -0.5, 0.6),
        Point3::new(0.0, 0.0, 0.25),
        60.0,
        [1280, 720],
    );
    let points = surface_points(&design, 30, 3);
    let mut poses = vec![vec![0.0; 2]];
    for joint in 0..2 {
        for turn in [-0.45, -0.3, -0.15, 0.15, 0.3, 0.45] {
            let mut pose = vec![0.0; 2];
            pose[joint] = turn;
            poses.push(pose);
        }
    }
    let views: Vec<_> = poses
        .iter()
        .map(|pose| see_points(&design, &camera, size, pose, &points))
        .collect();
    let tracks = (0..points.len())
        .map(|point| Track::new(0, views.iter().map(|view| view[point]).collect()));
    Observations {
        tracks: tracks.collect(),
        motors: poses,
        picture_sizes: vec![size],
    }
}

/// Looking at the answers must not change which poses are chosen.
#[test]
fn each_new_answer_is_given_once_and_asking_changes_no_pose() {
    let seen = watched();
    let mut asked = InformedExplorer::new(0.4, 1);
    let mut silent = InformedExplorer::new(0.4, 1);
    assert!(asked.answer().is_none(), "nothing is solved yet");
    let mut answers = 0;
    for _ in 0..8 {
        let pose = asked.next(&seen, 0.45);
        assert_eq!(pose, silent.next(&seen, 0.45));
        if asked.answer().is_some() {
            answers += 1;
            assert!(asked.answer().is_none());
        }
        if pose.is_none() {
            break;
        }
    }
    assert!(answers > 0);
}

/// A bumped camera goes on as a new view with new points, which the last answer does not know.
#[test]
fn the_search_goes_on_after_a_camera_was_bumped() {
    let mut seen = watched();
    let mut explorer = InformedExplorer::new(0.4, 1);
    while explorer.answer().is_none() {
        assert!(explorer.next(&seen, 0.45).is_some());
    }
    let again = seen.tracks.clone();
    seen.picture_sizes.push(seen.picture_sizes[0]);
    seen.tracks.extend(again.into_iter().map(|mut track| {
        track.camera = 1;
        track
    }));
    for _ in 0..8 {
        let farther = explorer.farther(&seen, 0.9);
        if farther.or_else(|| explorer.next(&seen, 0.45)).is_none() {
            break;
        }
    }
    let answer = explorer.answer().expect("an answer with both views");
    assert!(answer.covers(&seen));
}
