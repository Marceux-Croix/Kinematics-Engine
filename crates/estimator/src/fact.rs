//! One fact from outside the pictures, ready for the calculation.
//!
//! What goes in: a fit. What comes out: how far the fit is from the fact, divided by the error of
//! the fact. The numbers are zero when the fit agrees.

use crate::{
    Fit,
    axis_gap::AxisPair,
    outside_evidence::{Misfit, RelationKind, USUAL_SHARE, Unit},
    touched_mark::{self, mark_misses},
    touched_surface::{self, likely_spot, surface_misses},
    touches::Touches,
    yardstick::Yardstick,
};
use nalgebra::Vector3;

/// The error of a touch of a mark is a distance in space. Its variance is shared by this many
/// directions.
const DIRECTIONS: f64 = 3.0;

/// One fact, ready for the calculation.
#[derive(Clone)]
pub(crate) enum Fact {
    Length {
        axes: AxisPair,
        millimeters: f64,
        error: f64,
    },
    Mark {
        touches: Touches,
        /// The touch error in millimeters.
        error: f64,
    },
    Surface {
        touches: Touches,
        /// The touch error in millimeters.
        error: f64,
        /// Where the search for the spot begins: its shift from the usual place on the link, as a
        /// share of the size of the machine.
        spot: Vector3<f64>,
    },
    Angle {
        joints: [usize; 2],
        kind: AngleKind,
        /// The tolerance in radians.
        error: f64,
    },
    Meeting {
        axes: AxisPair,
        /// The tolerance as a share of the size.
        error: f64,
    },
}

impl Fact {
    /// Returns a surface with a good start for its spot.
    pub fn surface(touches: Touches, error: f64, fit: &Fit, yardstick: &Yardstick) -> Self {
        let (usual, size) = (yardstick.anchor(fit, touches.link), yardstick.size(fit));
        let spot = likely_spot(&touches.links(fit), usual, size, USUAL_SHARE);
        Self::Surface {
            touches,
            error,
            spot: (spot - usual) / size,
        }
    }

    /// Returns the touches of a mark or a surface.
    pub fn touches(&self) -> Option<&Touches> {
        match self {
            Self::Mark { touches, .. } | Self::Surface { touches, .. } => Some(touches),
            _ => None,
        }
    }

    /// For a mark or a surface: decides whether it can show the axis that turns the touching part
    /// (`weak_axes`), from how far its touches are from `fit`, the answer of the pictures.
    pub fn find_still(&mut self, fit: &Fit, yardstick: &Yardstick) {
        let off = self.off(fit, None, Some(yardstick));
        let count = self.equations().max(1) as f64;
        // Without a scale, the error of a touch is the usual share of the size.
        let squares: f64 = off.iter().map(|off| off * off).sum();
        let miss = (squares / count).sqrt() * USUAL_SHARE * yardstick.size(fit);
        if let Self::Mark { touches, .. } | Self::Surface { touches, .. } = self {
            touches.find_hidden(miss);
        }
    }

    /// Returns how many independent numbers the fact says about the shape of the machine. A
    /// length counts as none, because the first one is used up by the scale.
    pub fn equations(&self) -> usize {
        match self {
            Self::Length { .. } => 0,
            Self::Mark { touches, .. } => touched_mark::equations(touches.count()),
            Self::Surface { touches, .. } => touched_surface::equations(touches.count()),
            Self::Angle { kind, .. } => match kind {
                AngleKind::Parallel => 2,
                AngleKind::Right => 1,
            },
            Self::Meeting { .. } => 1,
        }
    }

    /// Returns the same mark or surface without one touch. `touch` is its place in the present
    /// list. `None` when the rest would say nothing about the machine.
    pub fn without_touch(&self, touch: usize, fit: &Fit, yardstick: &Yardstick) -> Option<Self> {
        let rest = self.touches()?.without(touch);
        match self {
            Self::Mark { error, .. } if rest.count() > 2 => Some(Self::Mark {
                touches: rest,
                error: *error,
            }),
            Self::Surface { error, .. } if touched_surface::equations(rest.count()) > 0 => {
                Some(Self::surface(rest, *error, fit, yardstick))
            }
            _ => None,
        }
    }

    /// Returns the misses of the fact divided by its error, so that each one has a variance of 1
    /// when the fact is true. `scale` is in millimeters for each unit. Without it, touches get the
    /// usual share of the size as their error. A length without a scale has no misses.
    pub fn misses(&self, fit: &Fit, scale: Option<f64>, yardstick: Option<&Yardstick>) -> Vec<f64> {
        if let Self::Angle {
            joints,
            kind,
            error,
        } = self
        {
            let [one, other] = joints.map(|joint| fit.screws[joint].direction.into_inner());
            return match kind {
                AngleKind::Parallel => <[f64; 3]>::from(one.cross(&other) / *error).to_vec(),
                AngleKind::Right => vec![one.dot(&other) / error],
            };
        }
        let Some(yardstick) = yardstick else {
            return vec![];
        };
        let size = yardstick.size(fit);
        let in_units = |millimeters: f64| match scale {
            Some(scale) => millimeters / scale,
            None => USUAL_SHARE * size,
        };
        match self {
            Self::Angle { .. } => vec![],
            Self::Length {
                axes,
                millimeters,
                error,
            } => scale.map_or(vec![], |scale| {
                vec![(scale * axes.gap(fit, yardstick).norm() - millimeters) / error]
            }),
            Self::Meeting { axes, error } => {
                <[f64; 3]>::from(axes.gap(fit, yardstick) / (error * size)).to_vec()
            }
            Self::Mark { touches, error } => {
                let error = in_units(*error);
                let usual = yardstick.anchor(fit, touches.link);
                mark_misses(&touches.links(fit), usual, error / size)
                    .into_iter()
                    .flat_map(|miss| <[f64; 3]>::from(miss * DIRECTIONS.sqrt() / error))
                    .collect()
            }
            Self::Surface {
                touches,
                error,
                spot,
            } => {
                let error = in_units(*error);
                let usual = yardstick.anchor(fit, touches.link);
                let links = touches.links(fit);
                let misses = surface_misses(&links, usual + spot * size, usual, error / size);
                misses.into_iter().map(|miss| miss / error).collect()
            }
        }
    }

    /// Returns how far off each part of the fact is, in multiples of its error. The parts are the
    /// touches. Other facts have one part.
    pub fn off(&self, fit: &Fit, scale: Option<f64>, yardstick: Option<&Yardstick>) -> Vec<f64> {
        let misses = self.misses(fit, scale, yardstick);
        let norm = |miss: &[f64]| miss.iter().map(|part| part * part).sum::<f64>().sqrt();
        match self {
            Self::Mark { .. } => misses
                .chunks(3)
                .map(|miss| norm(miss) / DIRECTIONS.sqrt())
                .collect(),
            Self::Surface { .. } => misses.iter().map(|miss| miss.abs()).collect(),
            _ => vec![norm(&misses)],
        }
    }

    /// Returns a misfit of `off` errors in the unit of the fact.
    pub fn in_own_unit(&self, off: f64, has_scale: bool) -> Misfit {
        let (amount, unit) = match self {
            Self::Length { error, .. } => (off * error, Unit::Millimeters),
            Self::Mark { error, .. } | Self::Surface { error, .. } => match has_scale {
                true => (off * error, Unit::Millimeters),
                false => (off * USUAL_SHARE, Unit::ShareOfSize),
            },
            // The miss is the sine of the angle.
            Self::Angle { error, .. } => {
                ((off * error).min(1.0).asin().to_degrees(), Unit::Degrees)
            }
            Self::Meeting { error, .. } => (off * error, Unit::ShareOfSize),
        };
        Misfit { amount, unit }
    }
}

#[derive(Clone, Copy, PartialEq)]
pub(crate) enum AngleKind {
    Parallel,
    Right,
}

impl AngleKind {
    /// Returns `None` for a relation that is not about an angle.
    pub fn of(kind: RelationKind) -> Option<Self> {
        match kind {
            RelationKind::Parallel => Some(Self::Parallel),
            RelationKind::RightAngle => Some(Self::Right),
            RelationKind::Meeting => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_arm::{JOINTS, arm, on_mark};

    #[test]
    fn a_misfit_is_told_in_the_unit_of_the_fact() {
        let mut fit = arm();
        let angle = 0.2_f64.to_radians();
        fit.screws[2] = fit.screws[1].adjusted([angle, 0.0, 0.0, 0.0]);
        let parallel = Fact::Angle {
            joints: [1, 2],
            kind: AngleKind::Parallel,
            error: 0.1_f64.to_radians(),
        };
        let off = parallel.off(&fit, None, None);
        assert!((off[0] - 2.0).abs() < 1e-3);
        let misfit = parallel.in_own_unit(off[0], false);
        assert_eq!(misfit.unit, Unit::Degrees);
        assert!((misfit.amount - 0.2).abs() < 1e-6);
    }

    #[test]
    fn a_touch_is_as_far_off_as_its_distance_in_space() {
        let fit = arm();
        let mark = Fact::Mark {
            touches: Touches::new(&fit, 4, &[0.0; JOINTS], &on_mark(&fit, 5)),
            error: 2.0,
        };
        let mut wrong = fit.clone();
        wrong.screws[4] = wrong.screws[4].adjusted([0.05, 0.0, 0.0, 0.0]);
        let yardstick = Yardstick::new(&fit).unwrap();
        let off = mark.off(&wrong, Some(1000.0), Some(&yardstick));
        let misses = mark.misses(&wrong, Some(1000.0), Some(&yardstick));
        let squares: f64 = misses.iter().map(|miss| miss * miss).sum();
        assert_eq!((off.len(), misses.len()), (5, 15));
        let together: f64 = off.iter().map(|off| 3.0 * off * off).sum();
        assert!(squares > 1e-3 && (together / squares - 1.0).abs() < 1e-9);
    }

    #[test]
    fn a_mark_needs_three_touches_to_lose_one() {
        let fit = arm();
        let yardstick = Yardstick::new(&fit).unwrap();
        let mark = Fact::Mark {
            touches: Touches::new(&fit, 4, &[0.0; JOINTS], &on_mark(&fit, 4)),
            error: 1.0,
        };
        let rest = mark.without_touch(1, &fit, &yardstick).unwrap();
        assert_eq!(rest.touches().unwrap().numbers(), [0, 2, 3]);
        assert!(rest.without_touch(0, &fit, &yardstick).is_none());
    }
}
