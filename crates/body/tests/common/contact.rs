//! Compares the contact check of the planner with the true contact of the meshes.

use super::{learned::Model, scenery::Scenery, touch::Touch};
use mechanism::{JointKind, Mechanism};
use motion::{ContactChecker, Surroundings};
use rand::{RngExt, SeedableRng, rngs::StdRng};

/// Free space that the program keeps, as a share of the size of the machine.
const CLEARANCE: f64 = 0.01;
/// Halvings of the way between a free position and one with contact.
const HALVINGS: usize = 12;
/// How far the positions close to contact are from it, as shares of the way.
const BESIDE: f64 = 0.01;

/// Positions of the joints, with the true contact at each.
pub struct Positions {
    /// The positions, and the pairs of links that truly touch there.
    pub all: Vec<(Vec<f64>, Vec<[usize; 2]>)>,
}

/// What a contact check says about the positions.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Score {
    /// Positions where parts truly touch, and how many of them the check calls free.
    pub contacts: usize,
    pub missed: usize,
    /// Positions where no parts touch, and how many of them the check refuses.
    pub free: usize,
    pub refused: usize,
}

impl Positions {
    /// Random positions in the joint ranges.
    pub fn random(design: &Mechanism, touch: &Touch, count: usize, seed: u64) -> Self {
        let mut rng = StdRng::seed_from_u64(seed);
        let all = (0..count).map(|_| {
            let place = |joint: &mechanism::Joint| {
                let [low, high] = joint.range.value;
                assert_ne!(joint.kind.value, JointKind::Fixed);
                rng.random_range(low..high)
            };
            let positions: Vec<f64> = design.joints.iter().map(place).collect();
            let pairs = touch.pairs_at(&positions);
            (positions, pairs)
        });
        Self { all: all.collect() }
    }

    /// For each position with contact, the two places just before and just after the contact
    /// on the straight way from a free position.
    pub fn close(&self, touch: &Touch) -> Self {
        let free: Vec<_> = self.all.iter().filter(|(_, p)| p.is_empty()).collect();
        let contacts = self.all.iter().filter(|(_, pairs)| !pairs.is_empty());
        let beside = contacts.zip(free.iter().cycle()).flat_map(|(to, from)| {
            let at = |share: f64| -> Vec<f64> {
                let ends = from.0.iter().zip(&to.0);
                ends.map(|(a, b)| a + (b - a) * share).collect()
            };
            let (mut low, mut high) = (0.0, 1.0);
            for _ in 0..HALVINGS {
                let middle = 0.5 * (low + high);
                if touch.pairs_at(&at(middle)).is_empty() {
                    low = middle;
                } else {
                    high = middle;
                }
            }
            [(low - BESIDE).max(0.0), (high + BESIDE).min(1.0)].map(|share| {
                let positions = at(share);
                let pairs = touch.pairs_at(&positions);
                (positions, pairs)
            })
        });
        Self {
            all: beside.collect(),
        }
    }

    /// Compares the contact check of a model with the truth. The model has the joints of the
    /// design.
    pub fn score(&self, model: &Mechanism) -> Score {
        self.score_as(model, <[f64]>::to_vec)
    }

    /// The same for a model with other joints. `to_model` gives its joint positions at true ones.
    pub fn score_as(&self, model: &Mechanism, to_model: impl Fn(&[f64]) -> Vec<f64>) -> Score {
        let nothing = Surroundings::default();
        let checker = ContactChecker::new(model, &nothing, clearance(model));
        let mut score = Score::default();
        for (positions, pairs) in &self.all {
            let is_free = checker.is_free(&to_model(positions));
            if pairs.is_empty() {
                score.free += 1;
                score.refused += usize::from(!is_free);
            } else {
                score.contacts += 1;
                score.missed += usize::from(is_free);
            }
        }
        score
    }
}

/// The free space that the program keeps for this machine.
pub fn clearance(model: &Mechanism) -> f64 {
    let lengths = model.joints.iter().map(|joint| joint.origin.value);
    CLEARANCE * lengths.map(|o| o.translation.vector.norm()).sum::<f64>()
}

/// The learned model with the found shapes in it.
pub fn with_bodies(model: &Model, scenery: &Scenery, seed: u64) -> Mechanism {
    let albums = scenery.albums(seed);
    let sights: Vec<_> = albums
        .iter()
        .flat_map(|album| body::outlines(&model.mechanism, album))
        .collect();
    let mut machine = model.mechanism.clone();
    let found = body::bodies(&machine, &sights).expect("a valid design");
    body::attach(&mut machine, found);
    machine
}
