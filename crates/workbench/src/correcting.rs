//! Decides what follows one look at the tips after a move: a small correction, or
//! keeping the pose.

use crate::knowledge::clearance;
use mechanism::{Mechanism, MotorDrives};
use motion::{ContactChecker, Sighted, Surroundings, find_tips, tip_goals};
use nalgebra::{Point3, Vector3};

/// Most corrections after one move.
const MOST: u32 = 3;
/// A tip this near its target needs no correction, as a share of the machine's size.
const NEAR: f64 = 0.002;
/// A measurement with a larger usual error than this share of the size is not used.
pub const DOUBT: f64 = 0.012;
/// A correction must take away this share of the error, or it did not help.
const HELPS: f64 = 0.1;
/// Largest turn of a motor for one correction, in radians.
const LARGEST: f64 = 0.15;

/// What the user is told when a correction cannot help.
pub const NO_HELP: &str =
    "The camera could not make the tip more exact, so the machine stays here.";

/// Where the tips of a move should be.
pub struct Correcting {
    /// Number of each tip in `find_tips`, and its target in the root frame.
    pub aim: Vec<(usize, Point3<f64>)>,
    corrections: u32,
    last: Option<f64>,
}

/// What to do after a look at the tips.
#[derive(Debug, PartialEq)]
pub enum Next {
    /// Go to these joint positions, then look again.
    Move(Vec<f64>),
    /// Stay. The words tell the user why, when there is something to tell.
    Keep(Option<&'static str>),
}

/// The size of the machine that the shares above refer to, in the units of the model.
pub fn size(model: &Mechanism) -> f64 {
    let lengths = model.joints.iter().map(|joint| joint.origin.value);
    lengths.map(|o| o.translation.vector.norm()).sum()
}

impl Correcting {
    /// Starts with no correction made.
    pub fn new(aim: Vec<(usize, Point3<f64>)>) -> Self {
        Self {
            aim,
            corrections: 0,
            last: None,
        }
    }

    /// Whether another look is of any use.
    pub fn may_correct(&self) -> bool {
        self.corrections <= MOST
    }

    /// `sighted` has one entry for each tip of the aim: where the cameras see it.
    pub fn next(
        &mut self,
        model: &Mechanism,
        surroundings: &Surroundings,
        present: &[f64],
        sighted: &[Option<Sighted>],
    ) -> Next {
        let size = size(model);
        let tips = find_tips(model);
        let mut worst = None;
        let mut wanted = vec![];
        for (&(number, target), seen) in self.aim.iter().zip(sighted) {
            let tip = tips.get(number);
            let Some(place) = tip.and_then(|tip| tip.place(model, present)) else {
                return Next::Keep(None);
            };
            // Without a good look, the tip stays where the model has it.
            let good = seen.filter(|seen| seen.spread <= DOUBT * size);
            // An error that is no larger than the doubt of the look is not chased.
            let off = good.map_or_else(Default::default, |seen| {
                let off: Vector3<f64> = target - seen.place;
                let sure = 1.0 - (seen.spread / off.norm().max(1e-12)).powi(2);
                off * sure.max(0.0)
            });
            if good.is_some() {
                worst = Some(off.norm().max(worst.unwrap_or(0.0)));
            }
            wanted.push((number, place + off));
        }
        let Some(worst) = worst else {
            return Next::Keep(None);
        };
        if self.last.is_some_and(|last| worst > (1.0 - HELPS) * last) && worst > NEAR * size {
            return Next::Keep(Some(NO_HELP));
        }
        self.last = Some(worst);
        self.corrections += 1;
        if worst <= NEAR * size || self.corrections > MOST {
            return Next::Keep(None);
        }
        let checker = ContactChecker::new(model, surroundings, clearance(model));
        let Ok(goal) = tip_goals(model, &checker, &wanted, present) else {
            return Next::Keep(Some(NO_HELP));
        };
        let change: Vec<f64> = goal
            .iter()
            .zip(present)
            .map(|(to, from)| to - from)
            .collect();
        if MotorDrives::of(model).motor_span(&change) > LARGEST {
            return Next::Keep(Some(NO_HELP));
        }
        Next::Move(goal)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use motion::find_tip;
    use sim::design_by_name;

    fn sighted(place: Point3<f64>) -> Option<Sighted> {
        Some(Sighted {
            place,
            spread: 0.0005,
            used: 20,
        })
    }

    #[test]
    fn it_aims_past_the_target_by_the_error_and_stops_when_that_does_not_help() {
        let design = design_by_name("desktop").unwrap();
        let (model, present) = (design.mechanism, design.start);
        let tip = find_tip(&model).unwrap();
        let target = tip.place(&model, &present).unwrap();
        let low = Point3::new(target.x, target.y, target.z - 0.006);
        let around = Surroundings::default();
        let mut correcting = Correcting::new(vec![(0, target)]);
        let Next::Move(goal) = correcting.next(&model, &around, &present, &[sighted(low)]) else {
            panic!("the tip is too low");
        };
        let aimed = tip.place(&model, &goal).unwrap();
        assert!((aimed.z - target.z - 0.006).abs() < 0.001, "{aimed}");
        // The same error again: the correction did nothing.
        let next = correcting.next(&model, &around, &goal, &[sighted(low)]);
        assert_eq!(next, Next::Keep(Some(NO_HELP)));
    }

    #[test]
    fn without_a_good_look_nothing_moves_and_nothing_is_said() {
        let design = design_by_name("desktop").unwrap();
        let (model, present) = (design.mechanism, design.start);
        let around = Surroundings::default();
        let mut correcting = Correcting::new(vec![(0, Point3::new(0.1, 0.1, 0.1))]);
        let next = correcting.next(&model, &around, &present, &[None]);
        assert_eq!(next, Next::Keep(None));
    }
}
