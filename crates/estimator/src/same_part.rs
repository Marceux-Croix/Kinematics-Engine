//! Joins groups of points that are one rigid part.
//!
//! A sample of points close to each other shows the motion of its part poorly, and then
//! collects only some of its points. The rest come back as a second group. Without this step,
//! one part would count as two.

use crate::{
    Fit,
    bodies::{Group, Scene, on_plane},
    part_motion::PartMotion,
};
use nalgebra::Point3;

/// Two groups are one part when one motion explains at least this share of all their points.
const MOST_POINTS: f64 = 0.9;

/// Joins pairs of groups until no two are one part. Returns the groups, the one with the most
/// points first.
pub(crate) fn join_same_parts(crank: &Fit, scene: &Scene, mut parts: Vec<Group>) -> Vec<Group> {
    while let Some((one, other, joined)) = first_same(crank, scene, &parts) {
        parts.remove(other);
        parts[one] = joined;
    }
    parts.sort_by_key(|part| std::cmp::Reverse(part.tracks.len()));
    parts
}

/// Returns the first pair of groups that are one part: their places in the list, and the joined
/// group.
fn first_same(crank: &Fit, scene: &Scene, parts: &[Group]) -> Option<(usize, usize, Group)> {
    let pairs = (0..parts.len()).flat_map(|a| (a + 1..parts.len()).map(move |b| (a, b)));
    pairs.into_iter().find_map(|(one, other)| {
        let joined = joined(crank, scene, &parts[one], &parts[other])?;
        Some((one, other, joined))
    })
}

/// Returns one group for both, or `None` when no single motion explains nearly all points. It
/// starts from the motion of either group, and once without any motion.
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
            // A bad place does no harm here, because all points are solved again.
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
