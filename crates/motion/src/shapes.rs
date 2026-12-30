//! The capsules of all parts of a machine, and how close each two of them may come.

use crate::cover;
use mechanism::{Mechanism, link_poses, segment_distance, solve_passive, usual_positions};
use nalgebra::Point3;

/// Free space to keep between two links of the machine, as a multiple of the
/// clearance. It is larger than for other things, because the far side of a learned part
/// was perhaps never seen.
const OWN_PARTS: f64 = 3.0;

/// Capsules that stand for the links of one machine.
pub(crate) struct Shapes {
    /// Capsules of each link, in its own frame.
    parts: Vec<Vec<cover::Capsule>>,
    /// Two capsules, as numbers in the list of all placed ones, and the least gap between them,
    /// which is the same for all capsules of two links.
    pairs: Vec<(usize, usize, f64)>,
}

/// One capsule of a link, placed in the root frame.
pub(crate) struct Capsule {
    pub link: usize,
    pub start: Point3<f64>,
    pub end: Point3<f64>,
    pub radius: f64,
}

impl Shapes {
    /// The capsules around the lines between the joints and the followed points.
    pub fn bars(mechanism: &Mechanism, clearance: f64) -> Self {
        let parts = mechanism.links.iter().map(cover::bars).collect();
        Self::new(mechanism, parts, clearance)
    }

    /// The capsules of the solid shapes. `None` when no link has one.
    ///
    /// They are too large, by an amount that differs from part to part, so two of them can overlap
    /// where the machine has surely been. This overlap is an error of the shapes, and it is allowed
    /// at every place of the two parts. A limit for each two capsules, or one overlap for all
    /// machines, finds more contacts, but after a complete learning run it refused most free
    /// positions, and the planner found almost no way.
    pub fn solid(mechanism: &Mechanism, clearance: f64) -> Option<Self> {
        let mut links = mechanism.links.iter();
        if !links.any(|link| link.body.is_some()) {
            return None;
        }
        let parts = mechanism.links.iter().map(cover::cover).collect();
        Some(Self::new(mechanism, parts, clearance))
    }

    /// The learning routine turns each joint alone over its range. Parts that are built close
    /// together come near each other then, so they may come near again.
    fn new(mechanism: &Mechanism, parts: Vec<Vec<cover::Capsule>>, clearance: f64) -> Self {
        let mut shapes = Self {
            parts,
            pairs: vec![],
        };
        let been: Vec<_> = usual_positions(mechanism)
            .iter()
            .map(|pose| shapes.place(mechanism, pose))
            .collect();
        let kept = |least: f64| {
            if least > 0.0 {
                (OWN_PARTS * clearance).min(0.5 * least)
            } else {
                // Parts that overlap by their build may stay as they are, so the
                // limit lies a little deeper than they have been.
                least - clearance
            }
        };
        let least = |&(one, other): &(usize, usize)| {
            let gaps = been.iter().map(|all| gap(&all[one], &all[other]));
            gaps.fold(f64::INFINITY, f64::min)
        };
        let numbers = |link: usize| {
            let all = been[0].iter().enumerate();
            all.filter(move |(_, capsule)| capsule.link == link)
                .map(|(number, _)| number)
        };
        let links = mechanism.links.len();
        for [a, b] in (0..links).flat_map(|a| (a + 1..links).map(move |b| [a, b])) {
            if joined(mechanism, a, b) {
                continue;
            }
            let both = numbers(a).flat_map(|one| numbers(b).map(move |other| (one, other)));
            let both: Vec<_> = both.collect();
            let least = kept(both.iter().map(least).fold(f64::INFINITY, f64::min));
            let limited = both.iter().map(|&(one, other)| (one, other, least));
            shapes.pairs.extend(limited);
        }
        shapes
    }

    /// Returns every capsule of the machine in the root frame at this pose, always in the same
    /// order. Empty when the graph is not valid.
    pub fn place(&self, mechanism: &Mechanism, positions: &[f64]) -> Vec<Capsule> {
        // Passive joints follow the driven ones, whatever the pose says of them.
        let Ok(poses) = link_poses(mechanism, &solve_passive(mechanism, positions)) else {
            return vec![];
        };
        let links = self.parts.iter().zip(poses).enumerate();
        links
            .flat_map(|(link, (body, pose))| {
                body.iter().map(move |(start, end, radius)| Capsule {
                    link,
                    start: pose * start,
                    end: pose * end,
                    radius: *radius,
                })
            })
            .collect()
    }

    /// The smallest free space between two links, beyond the least gap of each two capsules.
    /// `placed` is the result of `place`.
    pub fn own_distance(&self, placed: &[Capsule]) -> f64 {
        let pairs = self.pairs.iter();
        pairs
            .map(|&(one, other, kept)| gap(&placed[one], &placed[other]) - kept)
            .fold(f64::INFINITY, f64::min)
    }
}

/// Whether two links share a joint or a pin. Such links always touch there.
fn joined(mechanism: &Mechanism, a: usize, b: usize) -> bool {
    let joints = mechanism.joints.iter().map(|j| [j.parent.0, j.child.0]);
    let pins = mechanism.loops.iter().map(|c| [c.link_a.0, c.link_b.0]);
    let mut both = joints.chain(pins);
    both.any(|ends| ends == [a, b] || ends == [b, a])
}

/// Free space between two capsules. Negative when they overlap.
fn gap(a: &Capsule, b: &Capsule) -> f64 {
    segment_distance([&a.start, &a.end], [&b.start, &b.end]) - a.radius - b.radius
}

#[cfg(test)]
mod tests {
    use super::*;
    use mechanism::Body;

    #[test]
    fn gaps_have_the_expected_size() {
        let capsule = |start: [f64; 3], end: [f64; 3], radius| Capsule {
            link: 1,
            start: start.into(),
            end: end.into(),
            radius,
        };
        let a = capsule([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 0.1);
        let b = capsule([0.5, 1.0, -1.0], [0.5, 1.0, 1.0], 0.2);
        assert!((gap(&a, &b) - 0.7).abs() < 1e-12);
        let parallel = capsule([0.0, 0.5, 0.0], [1.0, 0.5, 0.0], 0.1);
        assert!((gap(&a, &parallel) - 0.3).abs() < 1e-12);
    }

    #[test]
    fn a_machine_without_solid_shapes_has_only_its_bars() {
        let arm = sim::so101().mechanism;
        assert!(Shapes::solid(&arm, 0.01).is_none());
        let bars = Shapes::bars(&arm, 0.01);
        assert!(!bars.pairs.is_empty());
    }

    #[test]
    fn two_thick_shapes_may_overlap_as_deep_as_they_have_been_and_no_deeper() {
        let mut arm = sim::so101().mechanism;
        for link in &mut arm.links[1..] {
            let (start, end, radius) = link.shape[0];
            link.body = Some(Body {
                capsules: vec![(start, start, radius), (start, end, 2.0 * radius)],
                ..Default::default()
            });
        }
        let solid = Shapes::solid(&arm, 0.004).unwrap();
        assert!(solid.pairs.iter().any(|(_, _, least)| *least < 0.0));
        for at in usual_positions(&arm) {
            assert!(solid.own_distance(&solid.place(&arm, &at)) > 0.0);
        }
        // The arm folds onto itself, which no joint alone does.
        let folded = [0.0, -1.7, 1.6, 1.6, 0.0, 0.0];
        assert!(solid.own_distance(&solid.place(&arm, &folded)) < 0.0);
    }
}
