//! Tells which real part each learned part is, from the places where its points were first
//! seen.
//!
//! The motion alone does not tell it. A crank with all its points near a pin moves them just as
//! the next part does.

use estimator::{Fit, Observations};
use mechanism::{CameraModel, Mechanism};
use sim::{ArmDesign, Clock, SimCamera, SimWorld};

/// A point on an edge may lie this many pixels beside its part.
const BESIDE: i64 = 8;

/// The real link under each track in the first picture. `None` beside the machine, and for
/// every track when the machine is drawn without real shapes.
pub fn real_links(
    design: &ArmDesign,
    views: &[CameraModel],
    size: [u32; 2],
    seen: &Observations,
) -> Vec<Option<usize>> {
    let world = SimWorld::new(design.clone(), Clock::manual());
    let hits: Vec<_> = views
        .iter()
        .map(|view| SimCamera::new(world.clone(), view.clone(), size).true_hits())
        .collect();
    let under = |track: &estimator::Track| {
        let [x, y] = track.pixels[0]?;
        let hits = hits[track.camera].as_ref()?;
        let [wide, high] = size.map(i64::from);
        let around = (-BESIDE..=BESIDE).flat_map(|v| (-BESIDE..=BESIDE).map(move |u| (u, v)));
        let near = around.filter_map(|(u, v)| {
            let (x, y) = (x as i64 + u, y as i64 + v);
            let is_inside = (0..wide).contains(&x) && (0..high).contains(&y);
            let hit = is_inside.then(|| hits[(y * wide + x) as usize]).flatten()?;
            // The base never moves, so no moving point is on it.
            (hit.link > 0).then_some((u * u + v * v, hit.link))
        });
        near.min().map(|(_, link)| link)
    };
    seen.tracks.iter().map(under).collect()
}

/// A real link with this share of the points that the best one has can be the part too. A part
/// that hides behind the next one has most of its places beside the outline of that one.
const FAIR_SHARE: f64 = 0.25;

/// For each learned joint, the real links that hold many points of its part, the one with most
/// points first.
pub fn matches(fit: &Fit, real: &[Option<usize>]) -> Vec<Vec<usize>> {
    let last = real.iter().flatten().max().copied().unwrap_or(0);
    let mut counts = vec![vec![0; last + 1]; fit.screws.len()];
    for (track, link) in real.iter().enumerate() {
        let joint = fit.structure.link_of_track[track].filter(|_| fit.points[track].is_some());
        if let (Some(joint), Some(link)) = (joint, link) {
            counts[joint][*link] += 1;
        }
    }
    (0..counts.len())
        .map(|joint| pair(&counts, joint))
        .collect()
}

/// Adds the real links that the motor of a learned part turns itself. All points of a part can lie
/// on the next part, close to the joint between them. Its joint is right all the same.
pub fn with_own_links(
    mut matches: Vec<Vec<usize>>,
    learned: &Mechanism,
    design: &Mechanism,
) -> Vec<Vec<usize>> {
    // Both lists of motors have the same order. A part without points stays without a name.
    for term in &learned.actuation.terms {
        let links = &mut matches[term.joint.0];
        let motor = learned
            .actuators
            .iter()
            .position(|a| a.address == term.motor);
        let (false, Some(motor)) = (links.is_empty(), motor) else {
            continue;
        };
        for real in &design.actuation.terms {
            let link = design.joints[real.joint.0].child.0;
            if real.motor == design.actuators[motor].address && !links.contains(&link) {
                links.push(link);
            }
        }
    }
    matches
}

/// The links that can be the part of a joint, the one with most points first. `counts` holds for
/// each joint the number of its points on each link. A link on which another joint has more points
/// is left out, unless the joint has no other link: a part with few points can have most of them
/// at the edge of the next part.
fn pair(counts: &[Vec<usize>], joint: usize) -> Vec<usize> {
    let held: Vec<usize> = (0..counts[joint].len())
        .filter(|&link| counts[joint][link] > 0)
        .collect();
    let is_own = |link: &usize| counts.iter().all(|own| own[*link] <= counts[joint][*link]);
    let own: Vec<usize> = held.iter().copied().filter(is_own).collect();
    let mut links = if own.is_empty() { held } else { own };
    links.sort_unstable_by_key(|&link| std::cmp::Reverse((counts[joint][link], link)));
    let most = links
        .first()
        .map_or(0.0, |&link| counts[joint][link] as f64);
    links.retain(|&link| counts[joint][link] as f64 >= FAIR_SHARE * most);
    links
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_link_goes_to_the_joint_with_most_of_its_points() {
        let counts = [vec![0, 4, 14], vec![0, 3, 70]];
        assert_eq!(pair(&counts, 0), [1]);
        assert_eq!(pair(&counts, 1), [2]);
    }

    #[test]
    fn a_joint_with_all_points_on_the_part_of_another_keeps_that_part() {
        let counts = [vec![0, 0, 14], vec![0, 0, 70]];
        assert_eq!(pair(&counts, 0), [2]);
        assert_eq!(pair(&[vec![0, 0, 0]], 0), [0; 0]);
    }

    #[test]
    fn a_part_can_be_the_link_that_its_own_motor_turns() {
        let design = sim::design_by_name("so101").unwrap().mechanism;
        // The points of the first two parts lie on the second link, and the third part has none.
        let mut matches = vec![vec![]; design.joints.len()];
        (matches[0], matches[1]) = (vec![2], vec![2]);
        let found = with_own_links(matches, &design, &design);
        assert_eq!(found[..3], [vec![2, 1], vec![2], vec![]]);
    }
}
