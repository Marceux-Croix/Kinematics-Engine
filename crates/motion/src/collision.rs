//! Finds contact between the machine's own links, the table and marked boxes. Links
//! are capsules: a line segment with a radius.

use crate::{
    cover::{self, cover},
    ring_gap::ring_gap,
};
use mechanism::{JointKind, Mechanism, link_poses, solve_passive};
use nalgebra::{Point3, Vector3};

/// A box that the user marked, in the root frame, with sides along its axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Block {
    pub low: Point3<f64>,
    pub high: Point3<f64>,
}

/// What is around the machine and must not be touched.
#[derive(Clone, Debug, Default)]
pub struct Surroundings {
    /// Boxes that must stay empty.
    pub blocks: Vec<Block>,
    /// Height of the table along the root z axis.
    pub table: Option<f64>,
}

/// Free space to keep between two links of the machine, as a multiple of the
/// clearance. It is larger than for other things, because the far side of a learned part
/// was perhaps never seen.
const OWN_PARTS: f64 = 3.0;
/// Places on each joint's range at which parts that lie close together are measured.
const LOOKS: usize = 9;

/// A closed ring counts as closed when its gap is at most this share of the reach larger than at
/// the start position. A learned model is not exact, so its rings have small gaps everywhere.
const MORE_GAP: f64 = 0.01;

/// Checks poses of one mechanism.
pub struct ContactChecker<'a> {
    mechanism: &'a Mechanism,
    /// Capsules of each link, in its own frame.
    parts: Vec<Vec<cover::Capsule>>,
    surroundings: &'a Surroundings,
    /// Free space to keep around every link.
    clearance: f64,
    /// Pairs of links that can touch, with the free space to keep between them.
    /// Neighbors always touch at their joint.
    pairs: Vec<([usize; 2], f64)>,
    /// Links that may not touch the table. The base stands on it.
    above_table: Vec<usize>,
    /// Largest gap in a closed ring that the machine may have.
    most_gap: f64,
    /// The turn, in radians, that moves the machine about as far as one unit of each joint.
    as_turns: Vec<f64>,
}

/// One capsule of a link, placed in the root frame.
struct Capsule {
    link: usize,
    start: Point3<f64>,
    end: Point3<f64>,
    radius: f64,
}

impl<'a> ContactChecker<'a> {
    /// Prepares the checks for one machine. `clearance` is the free space to keep, in
    /// length units of the model. Decides here which pairs of links are checked and how
    /// close each pair may come.
    pub fn new(mechanism: &'a Mechanism, surroundings: &'a Surroundings, clearance: f64) -> Self {
        let links = mechanism.links.len();
        let neighbors = |a: usize, b: usize| {
            let joined = mechanism.joints.iter().map(|j| [j.parent.0, j.child.0]);
            // The two links of a loop closure meet at its pin.
            let mut pinned = mechanism.loops.iter().map(|c| [c.link_a.0, c.link_b.0]);
            joined
                .into_iter()
                .chain(&mut pinned)
                .any(|ends| ends == [a, b] || ends == [b, a])
        };
        let parts: Vec<_> = mechanism.links.iter().map(cover).collect();
        // The learning routine turns each joint alone over its range. Parts that are built
        // close together come near each other then, so they may come near again.
        let been: Vec<_> = visited(mechanism)
            .iter()
            .map(|pose| place(mechanism, &parts, pose))
            .collect();
        let kept = |a: usize, b: usize| {
            let gaps = been
                .iter()
                .flat_map(|pose| pairs_of(pose, a, b).map(|(a, b)| gap(a, b)));
            let least = gaps.fold(f64::INFINITY, f64::min);
            if least > 0.0 {
                (OWN_PARTS * clearance).min(0.5 * least)
            } else {
                // Parts that overlap by their build may stay as they are, so the
                // limit lies a little deeper than they have been.
                least - clearance
            }
        };
        let pairs = (0..links)
            .flat_map(|a| (a + 1..links).map(move |b| [a, b]))
            .filter(|&[a, b]| !neighbors(a, b))
            .map(|[a, b]| ([a, b], kept(a, b)))
            .collect();
        let child = |link: usize| mechanism.joints.iter().any(|joint| joint.child.0 == link);
        let carried_by_moving = |link: usize| {
            mechanism
                .joints
                .iter()
                .any(|joint| joint.child.0 == link && child(joint.parent.0))
        };
        // The first pose has all joints at zero.
        let reach = been[0]
            .iter()
            .flat_map(|capsule| [capsule.start, capsule.end])
            .map(|place| place.coords.norm())
            .fold(f64::MIN_POSITIVE, f64::max);
        let as_turn = |joint: &mechanism::Joint| match joint.kind.value {
            JointKind::Sliding => 1.0 / reach,
            JointKind::Rotating | JointKind::Fixed => 1.0,
        };
        Self {
            most_gap: ring_gap(mechanism, &vec![0.0; mechanism.joints.len()]) + MORE_GAP * reach,
            as_turns: mechanism.joints.iter().map(as_turn).collect(),
            mechanism,
            parts,
            surroundings,
            clearance,
            pairs,
            above_table: (0..links).filter(|&link| carried_by_moving(link)).collect(),
        }
    }

    /// The smallest free distance at a pose. Zero or less means contact, or that a closed ring
    /// would have to come apart.
    pub fn free_distance(&self, positions: &[f64]) -> f64 {
        let open = ring_gap(self.mechanism, positions);
        if open > self.most_gap {
            return -open;
        }
        let capsules = place(self.mechanism, &self.parts, positions);
        let own = self.pairs.iter().flat_map(|&([a, b], kept)| {
            pairs_of(&capsules, a, b).map(move |(a, b)| gap(a, b) - kept)
        });
        let moving = || capsules.iter().filter(|capsule| capsule.link > 0);
        let blocks = moving().flat_map(|capsule| {
            let blocks = self.surroundings.blocks.iter();
            blocks.map(|block| block_gap(capsule, block))
        });
        let table = self.surroundings.table.into_iter().flat_map(|height| {
            let above = moving().filter(|capsule| self.above_table.contains(&capsule.link));
            above.map(move |c| c.start.z.min(c.end.z) - c.radius - height)
        });
        let around = blocks.chain(table).map(|gap| gap - self.clearance);
        own.chain(around).fold(f64::INFINITY, f64::min)
    }

    /// Height of the lowest place on the links that may not touch the table.
    pub fn lowest(&self, positions: &[f64]) -> Option<f64> {
        place(self.mechanism, &self.parts, positions)
            .iter()
            .filter(|capsule| self.above_table.contains(&capsule.link))
            .map(|c| c.start.z.min(c.end.z) - c.radius)
            .min_by(f64::total_cmp)
    }

    /// Returns whether no contact and no lack of clearance is found at this pose.
    pub fn is_free(&self, positions: &[f64]) -> bool {
        self.free_distance(positions) > 0.0
    }

    /// Returns the machine that this checker was made for.
    pub(crate) fn mechanism(&self) -> &'a Mechanism {
        self.mechanism
    }

    /// Returns whether the straight move between two poses is free, checked at steps of
    /// at most `step` radians. A sliding joint moves no farther in one step than a turn
    /// moves the far end of the machine.
    pub fn is_move_free(&self, from: &[f64], to: &[f64], step: f64) -> bool {
        let farthest = from
            .iter()
            .zip(to)
            .zip(&self.as_turns)
            .map(|((a, b), as_turn)| (a - b).abs() * as_turn)
            .fold(0.0, f64::max);
        let steps = (farthest / step).ceil().max(1.0) as usize;
        (0..=steps).all(|index| {
            let part = index as f64 / steps as f64;
            let pose: Vec<f64> = from
                .iter()
                .zip(to)
                .map(|(a, b)| a + (b - a) * part)
                .collect();
            self.is_free(&pose)
        })
    }
}

/// Every joint alone at places over its range, and all joints at zero.
fn visited(mechanism: &Mechanism) -> Vec<Vec<f64>> {
    let zero = vec![0.0; mechanism.joints.len()];
    let mut poses = vec![zero.clone()];
    for (joint, about) in mechanism.joints.iter().enumerate() {
        let [low, high] = about.range.value;
        poses.extend((0..LOOKS).map(|look| {
            let mut pose = zero.clone();
            pose[joint] = low + (high - low) * look as f64 / (LOOKS - 1) as f64;
            pose
        }));
    }
    poses
}

/// Returns every capsule of the machine in the root frame at this pose. Empty when the
/// graph is not valid.
fn place(mechanism: &Mechanism, parts: &[Vec<cover::Capsule>], positions: &[f64]) -> Vec<Capsule> {
    // Passive joints follow the driven ones, whatever the pose says of them.
    let Ok(poses) = link_poses(mechanism, &solve_passive(mechanism, positions)) else {
        return vec![];
    };
    let links = parts.iter().zip(poses).enumerate();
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

/// Every capsule of link `a` paired with every capsule of link `b`.
fn pairs_of(all: &[Capsule], a: usize, b: usize) -> impl Iterator<Item = (&Capsule, &Capsule)> {
    let first = all.iter().filter(move |capsule| capsule.link == a);
    first.flat_map(move |one| {
        let second = all.iter().filter(move |capsule| capsule.link == b);
        second.map(move |other| (one, other))
    })
}

/// Free space between two capsules. Negative when they overlap.
fn gap(a: &Capsule, b: &Capsule) -> f64 {
    segment_distance(&a.start, &a.end, &b.start, &b.end) - a.radius - b.radius
}

/// Shortest distance between two line segments.
fn segment_distance(a: &Point3<f64>, b: &Point3<f64>, c: &Point3<f64>, d: &Point3<f64>) -> f64 {
    let (ab, cd, ca) = (b - a, d - c, a - c);
    let (e, f) = (ab.norm_squared().max(1e-18), cd.norm_squared().max(1e-18));
    let (g, h, i) = (ab.dot(&cd), ab.dot(&ca), cd.dot(&ca));
    let denominator = e * f - g * g;
    let mut s = if denominator > 1e-12 * e * f {
        ((g * i - h * f) / denominator).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let t = ((g * s + i) / f).clamp(0.0, 1.0);
    s = ((g * t - h) / e).clamp(0.0, 1.0);
    ((a + ab * s) - (c + cd * t)).norm()
}

/// Distance from a point to a box is convex along a line, so a narrowing search
/// finds the nearest place on the capsule's segment.
fn block_gap(capsule: &Capsule, block: &Block) -> f64 {
    let along = capsule.end - capsule.start;
    let distance = |at: f64| {
        let point = capsule.start + along * at;
        Vector3::from_fn(|axis, _| {
            (block.low[axis] - point[axis])
                .max(point[axis] - block.high[axis])
                .max(0.0)
        })
        .norm()
    };
    let (mut low, mut high) = (0.0, 1.0);
    for _ in 0..40 {
        let third = (high - low) / 3.0;
        if distance(low + third) < distance(high - third) {
            high -= third;
        } else {
            low += third;
        }
    }
    distance(0.5 * (low + high))
        .min(distance(0.0))
        .min(distance(1.0))
        - capsule.radius
}

#[cfg(test)]
mod tests {
    use super::*;

    fn capsule(start: [f64; 3], end: [f64; 3], radius: f64) -> Capsule {
        Capsule {
            link: 1,
            start: start.into(),
            end: end.into(),
            radius,
        }
    }

    /// A short wrist part and the part after the next can overlap by their build.
    #[test]
    fn parts_that_are_built_overlapping_are_not_in_contact() {
        let link = |name: &str| mechanism::Link {
            name: name.into(),
            points: vec![],
            shape: vec![([0.0; 3].into(), [0.0, 0.0, 0.01].into(), 0.02)],
        };
        let machine = Mechanism {
            links: vec![link("one"), link("two")],
            ..Mechanism::default()
        };
        let surroundings = Surroundings::default();
        let checker = ContactChecker::new(&machine, &surroundings, 0.001);
        assert!(checker.is_free(&[]));
    }

    #[test]
    fn gaps_have_the_expected_size() {
        let a = capsule([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 0.1);
        let b = capsule([0.5, 1.0, -1.0], [0.5, 1.0, 1.0], 0.2);
        assert!((gap(&a, &b) - 0.7).abs() < 1e-12);
        let parallel = capsule([0.0, 0.5, 0.0], [1.0, 0.5, 0.0], 0.1);
        assert!((gap(&a, &parallel) - 0.3).abs() < 1e-12);
    }

    #[test]
    fn a_capsule_that_passes_over_a_box_is_measured_at_its_nearest_place() {
        let block = Block {
            low: [-0.1, -0.1, 0.0].into(),
            high: [0.1, 0.1, 0.2].into(),
        };
        let over = capsule([-1.0, 0.0, 0.5], [1.0, 0.0, 0.5], 0.05);
        assert!((block_gap(&over, &block) - 0.25).abs() < 1e-6);
        let through = capsule([-1.0, 0.0, 0.1], [1.0, 0.0, 0.1], 0.05);
        assert!(block_gap(&through, &block) < 0.0);
    }
}
