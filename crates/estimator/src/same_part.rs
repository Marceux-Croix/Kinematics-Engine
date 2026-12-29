//! Joins groups of points that are one rigid part.
//!
//! A sample of points close to each other shows the motion of its part poorly, and then
//! collects only some of the points. The rest come back as a second group.

use crate::{
    Fit,
    bodies::{Group, Scene, on_plane},
    part_motion::PartMotion,
};
use nalgebra::Point3;

/// Groups are one part when one motion explains this share of all their points.
const MOST_POINTS: f64 = 0.9;

pub(crate) fn join_same_parts(crank: &Fit, scene: &Scene, mut parts: Vec<Group>) -> Vec<Group> {
    while let Some((one, other, joined)) = first_same(crank, scene, &parts) {
        parts.remove(other);
        parts[one] = joined;
    }
    parts.sort_by_key(|part| std::cmp::Reverse(part.tracks.len()));
    parts
}

fn first_same(crank: &Fit, scene: &Scene, parts: &[Group]) -> Option<(usize, usize, Group)> {
    let pairs = (0..parts.len()).flat_map(|a| (a + 1..parts.len()).map(move |b| (a, b)));
    pairs.into_iter().find_map(|(one, other)| {
        let joined = joined(crank, scene, &parts[one], &parts[other])?;
        Some((one, other, joined))
    })
}

/// Starts from what either group knows, and afresh.
fn joined(crank: &Fit, scene: &Scene, one: &Group, other: &Group) -> Option<Group> {
    let every: Vec<usize> = (0..scene.poses.len()).collect();
    let amounts = scene.amounts(1.0);
    let tracks: Vec<usize> = one.tracks.iter().chain(&other.tracks).copied().collect();
    let looks = scene.looks(&tracks, &every);
    let part = scene.part(crank, &amounts, &looks);
    let flat: Vec<Point3<f64>> = tracks
        .iter()
        .filter_map(|&track| scene.seen.tracks[track].pixels[0])
        .map(|pixel| on_plane(crank, scene.joint, pixel))
        .collect();
    let with_all_points = |motion: &PartMotion| {
        let place = |(&track, &start): (&usize, &Point3<f64>)| {
            let looks = scene.looks(&[track], &every);
            let found = scene
                .part(crank, &amounts, &looks)
                .place_point(motion, start);
            // A bad place is a start only. All points are solved again.
            found.map_or(start, |(place, _)| place)
        };
        PartMotion {
            points: tracks.iter().zip(&flat).map(place).collect(),
            ..motion.clone()
        }
    };
    let starts = [one, other].map(|group| part.refine_all(with_all_points(&group.motion)));
    let explained = starts
        .into_iter()
        .chain([part.solve(flat.clone())])
        .flatten()
        .map(|motion| scene.followers(crank, motion, &tracks))
        .max_by_key(|group| group.tracks.len())?;
    let most = MOST_POINTS * tracks.len() as f64;
    (explained.tracks.len() as f64 >= most).then_some(explained)
}
