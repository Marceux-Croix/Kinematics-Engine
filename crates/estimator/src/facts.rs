//! The facts that take part in one calculation, as errors that the solver can make small.
//!
//! The solver adds the squares of all misses to its cost, next to the pixel errors. So a fact
//! pulls on the answer, but it never sets a number of the answer.
//!
//! The scale (millimeters for each unit of the fit) is no unknown of the solver. For given
//! joints, the best scale follows from the lengths by weighted least squares. One length alone
//! then always agrees, and changes nothing but the scale. Touches do not take part in the
//! scale: their misses would always look smaller with a smaller scale.

use crate::{
    Fit,
    fact::Fact,
    model::CAMERA_SIZE,
    outside_evidence::{Misfit, USUAL_ANGLE},
    solver::TIE_PULL,
    touches::Touches,
    yardstick::Yardstick,
};
use nalgebra::{DMatrix, DVector};

/// The cost of a relation between axes that is off by one of its errors, in squared pixels. An
/// angle of 0.2 degrees with an error of 0.2 degrees costs as much as `Fit::parallel` charges for
/// it.
///
/// This is far more than plain statistics would give, because those overstate what the pixels
/// know (see `pixel_trust`). A relation comes from how a machine was made and has no random error,
/// so a strong pull does no harm when it is true. It is still one term among many: when the
/// pictures are clear, a wrong relation raises their own cost, and `assisted` then leaves it out.
/// Lengths and touches have random errors and pull at most as hard as this.
const STATED_PULL: f64 = TIE_PULL * USUAL_ANGLE.to_radians() * USUAL_ANGLE.to_radians();

/// The step for the derivatives, in radians, logarithms and units of length (the distance of
/// the camera from the machine is about 1).
const SMALL: f64 = 1e-6;

/// The facts that take part in one calculation.
#[derive(Clone)]
pub(crate) struct Facts {
    facts: Vec<Fact>,
    /// `None` only when no fact needs a length of the machine.
    yardstick: Option<Yardstick>,
    pulls: Pulls,
}

/// The cost of a fact that is off by one of its errors, in squared pixels.
#[derive(Clone, Copy)]
pub(crate) struct Pulls {
    /// For lengths and touches, which have random errors.
    pub measured: f64,
    /// For relations between axes.
    pub stated: f64,
}

impl Pulls {
    /// Returns the same pull for all facts.
    pub fn all(pull: f64) -> Self {
        Self {
            measured: pull,
            stated: pull,
        }
    }

    /// Returns the pulls for a calculation. `variance` is the variance of a pixel, and the pixels
    /// are `overstated` times too sure of themselves (see `pixel_trust`).
    pub fn against(variance: f64, overstated: f64) -> Self {
        Self {
            measured: (variance * overstated).min(STATED_PULL),
            stated: STATED_PULL,
        }
    }
}

impl Facts {
    /// Facts other than angles need a yardstick.
    pub fn new(facts: Vec<Fact>, yardstick: Option<Yardstick>, pulls: Pulls) -> Self {
        Self {
            facts,
            yardstick,
            pulls,
        }
    }

    /// Returns the same facts with other pulls.
    pub fn with_pulls(&self, pulls: Pulls) -> Self {
        Self {
            pulls,
            ..self.clone()
        }
    }

    /// Returns only the facts with the given numbers.
    pub fn only(&self, kept: &[usize]) -> Self {
        Self {
            facts: kept.iter().map(|&at| self.facts[at].clone()).collect(),
            ..self.clone()
        }
    }

    pub fn len(&self) -> usize {
        self.facts.len()
    }

    /// Returns the scale from all lengths but one.
    pub fn scale_without(&self, at: usize, fit: &Fit) -> Option<(f64, f64)> {
        let others: Vec<usize> = (0..self.facts.len()).filter(|&other| other != at).collect();
        self.only(&others).scale(fit)
    }

    /// Returns the touches of a mark or a surface.
    pub fn touches(&self, at: usize) -> Option<&Touches> {
        self.facts[at].touches()
    }

    /// Returns the same facts, but without one touch of a mark or a surface; see
    /// `Fact::without_touch`.
    pub fn without_touch(&self, at: usize, touch: usize, fit: &Fit) -> Option<Self> {
        let yardstick = self.yardstick.as_ref()?;
        let mut facts = self.clone();
        facts.facts[at] = self.facts[at].without_touch(touch, fit, yardstick)?;
        Some(facts)
    }

    pub fn is_length(&self, at: usize) -> bool {
        matches!(self.facts[at], Fact::Length { .. })
    }

    /// Returns how many independent numbers the facts say about the shape of the machine. Zero
    /// means that they cannot change it.
    pub fn equations(&self) -> usize {
        let lengths = (0..self.facts.len()).filter(|&at| self.is_length(at));
        let others = self.facts.iter().map(Fact::equations);
        // One length is used up by the scale.
        lengths.count().saturating_sub(1) + others.sum::<usize>()
    }

    /// Returns the joints whose axis direction must stay as the pictures have it: the touches
    /// hardly move it (`weak_axes`), and no other fact speaks about this joint.
    pub fn still(&self) -> Vec<usize> {
        let mut named = vec![];
        let mut still = vec![];
        for fact in &self.facts {
            match fact {
                Fact::Angle { joints, .. } => named.extend(joints),
                Fact::Length { axes, .. } | Fact::Meeting { axes, .. } => {
                    named.extend(axes.joints())
                }
                Fact::Mark { touches, .. } | Fact::Surface { touches, .. } => {
                    still.extend(touches.still())
                }
            }
        }
        still.sort_unstable();
        still.dedup();
        still.retain(|joint| !named.contains(joint));
        still
    }

    /// Returns the best scale in millimeters for each unit of the fit, with its ruler error (one
    /// standard deviation). `None` without a length.
    pub fn scale(&self, fit: &Fit) -> Option<(f64, f64)> {
        let (mut square, mut pull) = (0.0, 0.0);
        for fact in &self.facts {
            if let Fact::Length {
                axes,
                millimeters,
                error,
            } = fact
            {
                let gap = axes.gap(fit, self.yardstick.as_ref()?).norm();
                square += (gap / error).powi(2);
                pull += gap * millimeters / error.powi(2);
            }
        }
        (square > 0.0).then(|| (pull / square, 1.0 / square.sqrt()))
    }

    /// Returns how far off each touch of a mark or a surface is, in multiples of its error.
    pub fn touches_off(&self, at: usize, fit: &Fit) -> Vec<f64> {
        let scale = self.scale(fit).map(|(scale, _)| scale);
        self.facts[at].off(fit, scale, self.yardstick.as_ref())
    }

    /// Returns how far off a fact is, in multiples of its error. A mark or a surface is as far off
    /// as its worst touch.
    fn off(&self, at: usize, fit: &Fit, scale: Option<f64>) -> f64 {
        let parts = self.facts[at].off(fit, scale, self.yardstick.as_ref());
        parts.into_iter().fold(0.0, f64::max)
    }

    /// Returns for each fact how far off it is, in multiples of its error.
    pub fn all_off(&self, fit: &Fit) -> Vec<f64> {
        let scale = self.scale(fit).map(|(scale, _)| scale);
        (0..self.facts.len())
            .map(|at| self.off(at, fit, scale))
            .collect()
    }

    /// Returns the misfit of a fact in its own unit. `scale` is in millimeters for each unit.
    pub fn misfit(&self, at: usize, fit: &Fit, scale: Option<f64>) -> Misfit {
        self.facts[at].in_own_unit(self.off(at, fit, scale), scale.is_some())
    }

    /// Returns all misses, each divided by its error and multiplied by the square root of its
    /// weight. `weight` gives the one of a fact. One length alone is not among them.
    fn all_misses(&self, fit: &Fit, weight: impl Fn(&Fact) -> f64) -> Vec<f64> {
        let scale = self.scale(fit).map(|(scale, _)| scale);
        let lengths = (0..self.facts.len()).filter(|&at| self.is_length(at));
        let has_ratio = lengths.count() > 1;
        self.facts
            .iter()
            .filter(|fact| has_ratio || !matches!(fact, Fact::Length { .. }))
            .flat_map(|fact| {
                let root = weight(fact).sqrt();
                let misses = fact.misses(fit, scale, self.yardstick.as_ref());
                misses.into_iter().map(move |miss| root * miss)
            })
            .collect()
    }

    fn pull(&self, fact: &Fact) -> f64 {
        match fact {
            Fact::Angle { .. } | Fact::Meeting { .. } => self.pulls.stated,
            Fact::Length { .. } | Fact::Mark { .. } | Fact::Surface { .. } => self.pulls.measured,
        }
    }

    /// Returns the sum of the squares of all misses, each divided by its error.
    pub fn sum_of_squares(&self, fit: &Fit) -> f64 {
        let misses = self.all_misses(fit, |_| 1.0);
        misses.iter().map(|miss| miss * miss).sum()
    }

    /// Returns the cost of all misses for the solver, in squared pixels.
    pub fn cost(&self, fit: &Fit) -> f64 {
        let misses = self.all_misses(fit, |fact| self.pull(fact));
        misses.iter().map(|miss| miss * miss).sum()
    }

    /// Adds the facts to the linear system of the solver: products of the derivatives in `square`,
    /// and the pull on each shared unknown in `gradient`.
    pub fn add_to(&self, fit: &Fit, square: &mut DMatrix<f64>, gradient: &mut DVector<f64>) {
        if self.equations() == 0 {
            return;
        }
        let all = |fit: &Fit| self.all_misses(fit, |fact| self.pull(fact));
        let misses = DVector::from_vec(all(fit));
        let slopes = slopes(fit, misses.len(), all);
        square.gemm_tr(1.0, &slopes, &slopes, 1.0);
        gradient.gemv_tr(1.0, &slopes, &misses, 1.0);
    }

    /// Returns how the scale changes with each shared unknown.
    pub fn scale_slopes(&self, fit: &Fit) -> DMatrix<f64> {
        slopes(fit, 1, |fit| {
            vec![self.scale(fit).map_or(0.0, |(scale, _)| scale)]
        })
    }
}

/// Returns how `count` values change with each shared unknown (one column for each). It tries
/// a small step to both sides, because there are few shared unknowns, and the values then need no
/// derivatives of their own. The cameras do not matter for a fact.
fn slopes(fit: &Fit, count: usize, values: impl Fn(&Fit) -> Vec<f64>) -> DMatrix<f64> {
    let size = fit.shared_size();
    // The facts depend on the joints and pins only, and copying the rest takes time.
    let plain = Fit {
        points: vec![],
        others: vec![],
        covariance: None,
        ..fit.clone()
    };
    let mut slopes = DMatrix::zeros(count, size);
    for index in fit.lenses.len() * CAMERA_SIZE..size {
        let [more, less] = [SMALL, -SMALL].map(|step| {
            let mut change = vec![0.0; size];
            change[index] = step;
            DVector::from_vec(values(&plain.apply(&change, &[])))
        });
        slopes.set_column(index, &((more - less) / (2.0 * SMALL)));
    }
    slopes
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        axis_gap::AxisPair,
        fact::AngleKind,
        outside_evidence::USUAL_SHARE,
        test_arm::{JOINTS, arm, on_mark, on_surface},
    };

    fn length(fit: &Fit, joints: [usize; 2], millimeters: f64) -> Fact {
        Fact::Length {
            axes: AxisPair::new(fit, joints, false),
            millimeters,
            error: 1.0,
        }
    }

    fn facts(fit: &Fit, facts: Vec<Fact>) -> Facts {
        Facts::new(facts, Yardstick::new(fit), Pulls::against(0.1, 1.0))
    }

    fn all_kinds(fit: &Fit) -> Vec<Fact> {
        let touches = |poses: &[Vec<f64>]| Touches::new(fit, 4, &[0.0; JOINTS], poses);
        let angle = |joints, kind| Fact::Angle {
            joints,
            kind,
            error: USUAL_ANGLE.to_radians(),
        };
        vec![
            length(fit, [1, 2], 150.0),
            length(fit, [0, 4], 1000.0 * gap(fit, [0, 4])),
            Fact::Mark {
                touches: touches(&on_mark(fit, 5)),
                error: 1.0,
            },
            angle([1, 2], AngleKind::Parallel),
            angle([2, 3], AngleKind::Right),
            Fact::Meeting {
                axes: AxisPair::new(fit, [2, 3], false),
                error: USUAL_SHARE,
            },
            Fact::surface(
                touches(&on_surface(fit, 14)),
                1.0,
                fit,
                &Yardstick::new(fit).unwrap(),
            ),
        ]
    }

    fn gap(fit: &Fit, joints: [usize; 2]) -> f64 {
        let yardstick = Yardstick::new(fit).unwrap();
        AxisPair::new(fit, joints, false)
            .gap(fit, &yardstick)
            .norm()
    }

    /// The arm with every joint a little wrong.
    fn bent(fit: &Fit) -> Fit {
        let mut change = vec![0.0; fit.shared_size()];
        for (index, change) in change.iter_mut().enumerate().skip(CAMERA_SIZE) {
            *change = 0.02 * (index as f64 * 2.3).sin();
        }
        fit.apply(&change, &[])
    }

    #[test]
    fn true_facts_agree_and_give_the_scale() {
        let fit = arm();
        let facts = facts(&fit, all_kinds(&fit));
        assert!(facts.sum_of_squares(&fit) < 1e-3);
        assert!((facts.scale(&fit).unwrap().0 - 1000.0).abs() < 1e-6);
        assert_eq!(facts.equations(), 1 + 9 + 2 + 1 + 1 + 8);
        assert!(facts.all_off(&bent(&fit)).iter().all(|off| *off > 1.0));
    }

    #[test]
    fn one_length_only_gives_the_scale() {
        let fit = arm();
        let facts = facts(&fit, vec![length(&fit, [1, 2], 300.0)]);
        assert_eq!(facts.equations(), 0);
        assert_eq!(facts.sum_of_squares(&bent(&fit)), 0.0);
        assert!((facts.scale(&fit).unwrap().0 - 2000.0).abs() < 1e-6);
    }

    #[test]
    fn a_larger_or_smaller_fit_agrees_as_well() {
        let fit = arm();
        let mut bent = bent(&fit);
        bent.points = fit.points.clone();
        let facts = facts(&fit, all_kinds(&fit));
        let before = facts.sum_of_squares(&bent);
        bent.rescale(0.4);
        assert!((facts.sum_of_squares(&bent) / before - 1.0).abs() < 1e-6);
        let marks = facts.only(&[2, 6]);
        let before = marks.sum_of_squares(&bent);
        bent.rescale(5.0);
        assert!((marks.sum_of_squares(&bent) / before - 1.0).abs() < 1e-6);
    }

    #[test]
    fn a_miss_of_a_usual_angle_costs_as_much_as_a_tie() {
        let mut fit = arm();
        let angle = 0.2_f64.to_radians();
        fit.screws[2] = fit.screws[1].adjusted([angle, 0.0, 0.0, 0.0]);
        let parallel = Fact::Angle {
            joints: [1, 2],
            kind: AngleKind::Parallel,
            error: USUAL_ANGLE.to_radians(),
        };
        let facts = facts(&fit, vec![parallel]);
        let cost = facts.cost(&fit);
        assert!((cost / (TIE_PULL * angle.sin().powi(2)) - 1.0).abs() < 1e-9);
    }

    #[test]
    fn the_pull_is_the_slope_of_the_cost() {
        let fit = arm();
        let facts = facts(&fit, all_kinds(&fit));
        let bent = bent(&fit);
        let size = bent.shared_size();
        let (mut square, mut gradient) = (DMatrix::zeros(size, size), DVector::zeros(size));
        facts.add_to(&bent, &mut square, &mut gradient);
        let direction: Vec<f64> = (0..size).map(|n| (n as f64 * 1.7).cos()).collect();
        let cost = |step: f64| {
            let change: Vec<f64> = direction.iter().map(|way| step * way).collect();
            facts.cost(&bent.apply(&change, &[]))
        };
        let slope = (cost(1e-6) - cost(-1e-6)) / 2e-6;
        let told = 2.0 * gradient.dot(&DVector::from_vec(direction));
        assert!((told / slope - 1.0).abs() < 1e-3, "{told} {slope}");
        assert!(square.diagonal().iter().all(|entry| *entry >= 0.0));
    }
}
