//! Leaves out points that a solution put far away from the machine.
//!
//! A track that hardly moves, or that was seen in few pictures, says little about its distance.
//! Its point can then end up a hundred times as far away as the machine. It says nothing about
//! the joints, but it would make every mean place and every size wrong that is taken from the
//! points.

use crate::Fit;
use nalgebra::Point3;

/// A point is far away when its distance from the middle is more than this many times the usual
/// one.
const FAR: f64 = 8.0;

/// Returns the usual place of the points: the middle value of each coordinate. `None` without
/// points.
pub(crate) fn usual_place(points: &[Point3<f64>]) -> Option<Point3<f64>> {
    let along = |axis: usize| usual(points.iter().map(|point| point[axis]).collect());
    Some(Point3::new(along(0)?, along(1)?, along(2)?))
}

/// Returns the size of a machine: about how far its farthest point lies from its middle. It
/// comes from the usual distance, so that one point far away does not make the machine look
/// large.
pub(crate) fn usual_size(points: &[Point3<f64>]) -> Option<f64> {
    /// The farthest point is usually about this many times as far away as the usual one.
    const FARTHEST: f64 = 2.0;
    let middle = usual_place(points)?;
    let away = points.iter().map(|point| (point - middle).norm());
    Some(FARTHEST * usual(away.collect())?)
}

/// Returns the places of all points that the answer uses.
pub(crate) fn used_points(fit: &Fit) -> Vec<Point3<f64>> {
    let used = (0..fit.points.len()).filter(|&track| fit.uses(track));
    used.filter_map(|track| fit.points[track]).collect()
}

/// Returns the same answer without the points that are far away.
pub(crate) fn without_wild_points(mut fit: Fit) -> Fit {
    let Some(place) = usual_place(&used_points(&fit)) else {
        return fit;
    };
    let away = |point: &Point3<f64>| (point - place).norm();
    let Some(usual) = usual(fit.points.iter().flatten().map(away).collect()) else {
        return fit;
    };
    for point in &mut fit.points {
        *point = point.filter(|point| away(point) <= FAR * usual);
    }
    fit
}

/// Returns the points of one link without those far away from the others, in the same order. Each
/// point comes with the number of its track.
pub(crate) fn near_points(mut points: Vec<(usize, Point3<f64>)>) -> Vec<(usize, Point3<f64>)> {
    let places: Vec<_> = points.iter().map(|(_, point)| *point).collect();
    let Some(place) = usual_place(&places) else {
        return points;
    };
    let away = |point: &Point3<f64>| (point - place).norm();
    if let Some(usual) = usual(places.iter().map(away).collect()) {
        points.retain(|(_, point)| away(point) <= FAR * usual);
    }
    points
}

/// Returns the middle value, or `None` for an empty list.
pub(crate) fn usual(mut values: Vec<f64>) -> Option<f64> {
    if values.is_empty() {
        return None;
    }
    let at = values.len() / 2;
    Some(*values.select_nth_unstable_by(at, f64::total_cmp).1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Observations, Structure, init::blank_fit};

    #[test]
    fn only_the_point_far_away_goes() {
        let structure = Structure {
            parent: vec![None],
            link_of_track: vec![Some(0); 5],
            kinds: vec![mechanism::JointKind::Rotating],
            drives: vec![vec![(0, 1.0)]],
            notes: vec![None],
        };
        let seen = Observations {
            picture_sizes: vec![[1280.0, 720.0]],
            motors: vec![vec![0.0]],
            tracks: vec![],
        };
        let mut fit = blank_fit(&seen, &structure, 0.95, false, 0.3);
        let place = |x: f64, z: f64| Some(Point3::new(x, 0.0, z));
        fit.points = vec![
            place(0.0, 1.0),
            place(0.1, 1.1),
            place(-0.1, 0.9),
            place(0.2, 1.0),
            place(30.0, 700.0),
        ];
        let kept = without_wild_points(fit).points;
        assert_eq!(kept.iter().flatten().count(), 4);
        assert!(kept[4].is_none());
    }

    #[test]
    fn a_link_loses_only_its_point_far_away() {
        let part: Vec<_> = (0..12_u8)
            .map(|n| {
                let place = Point3::new(0.01 * f64::from(n), 0.02 * f64::from(n % 3), 0.0);
                (usize::from(n), place)
            })
            .collect();
        let mut points = part.clone();
        points.insert(5, (12, Point3::new(20.0, -1400.0, 3.0)));
        assert_eq!(near_points(points), part);
        assert_eq!(near_points(vec![]), vec![]);
        assert_eq!(near_points(vec![(0, Point3::origin())]).len(), 1);
    }

    #[test]
    fn one_wild_point_does_not_make_a_machine_large() {
        let mut points: Vec<_> = (0..20)
            .map(|n| Point3::new(0.1 * f64::from(n), 0.0, 1.0))
            .collect();
        let size = usual_size(&points).unwrap();
        assert!((0.8..1.2).contains(&size), "{size}");
        points.push(Point3::new(0.0, 0.0, 500.0));
        assert!(usual_size(&points).unwrap() < 1.3);
        assert_eq!(usual_size(&[]), None);
    }
}
