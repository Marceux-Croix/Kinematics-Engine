//! The result for each segment (the part that one joint adds), and the check of the results
//! made one by one against the solution of all readings together.

use crate::{Estimate, Gravity, Term, Weights};
use mechanism::{JointId, LinkId};

/// What can be told about one segment, or about two that cannot be told apart.
#[derive(Clone, Debug, PartialEq)]
pub struct Segment {
    /// The joints whose measurements give this entry, the farthest first.
    pub joints: Vec<JointId>,
    /// The parts of the segment.
    pub links: Vec<LinkId>,
    /// The weight of all `links` together.
    pub mass: Option<Estimate>,
    /// Weight times the place of the center, along x, y and z of the first link. Only for an
    /// entry of one link.
    pub moment: [Option<Estimate>; 3],
    /// Place of the center along x, y and z of the link, where the weight and the moment are
    /// both told. In meters.
    pub center: [Option<Estimate>; 3],
    /// What is not told, and why. `None` when the weight and the whole center are told.
    pub reason: Option<String>,
}

/// A value that the solution of all readings changed by more than its uncertainty.
#[derive(Clone, Debug, PartialEq)]
pub struct Difference {
    pub link: LinkId,
    pub term: Term,
    pub step: Estimate,
    pub all: Estimate,
}

/// A weight is given only when its deviation is under this share of it.
const SURE: f64 = 0.2;
/// Values differ when they are this many joint deviations apart.
const APART: f64 = 2.0;

/// The entry for the links that the measurements of `joints` added.
pub(crate) fn segment(weights: &Weights, joints: Vec<JointId>, links: Vec<LinkId>) -> Segment {
    let sum: Vec<_> = links.iter().map(|&l| (l, Term::Mass, 1.0)).collect();
    let mass = weights
        .combination(&sum)
        .filter(|m| m.value > 0.0 && m.deviation < SURE * m.value);
    let mut moment = [None; 3];
    let mut center = [None; 3];
    if let [link] = links[..] {
        for (k, term) in Term::ALL[1..].iter().enumerate() {
            moment[k] = weights.combination(&[(link, *term, 1.0)]);
            center[k] = mass.zip(moment[k]).map(|(m, h)| {
                let value = h.value / m.value;
                Estimate {
                    value,
                    deviation: h.deviation.hypot(value * m.deviation) / m.value,
                }
            });
        }
    }
    let nothing = mass.is_none() && moment.iter().all(Option::is_none);
    let reason = if nothing {
        Some("the readings cannot tell the weight or the center apart from the neighbors".into())
    } else if mass.is_none() {
        Some("the weight cannot be told apart from the neighbors".into())
    } else if center.iter().any(Option::is_none) {
        Some("the center cannot be told in every direction".into())
    } else {
        None
    };
    Segment {
        joints,
        links,
        mass,
        moment,
        center,
        reason,
    }
}

/// An entry for a segment that no reading could measure.
pub(crate) fn unmeasured(joint: JointId, links: Vec<LinkId>, why: &str) -> Segment {
    Segment {
        joints: vec![joint],
        links,
        mass: None,
        moment: [None; 3],
        center: [None; 3],
        reason: Some(why.into()),
    }
}

impl Segment {
    /// Whether the entry tells no value at all.
    pub(crate) fn is_empty(&self) -> bool {
        self.mass.is_none() && self.moment.iter().all(Option::is_none)
    }
}

/// The values of single parts that were told at their own step and that the solution of all
/// readings changed by more than the uncertainty of both.
pub fn differences(steps: &[Segment], all: &Weights) -> Vec<Difference> {
    let mut found = vec![];
    for segment in steps {
        let [link] = segment.links[..] else { continue };
        let values = [segment.mass].into_iter().chain(segment.moment);
        for (term, step) in Term::ALL.into_iter().zip(values) {
            let (Some(step), Some(now)) = (step, all.combination(&[(link, term, 1.0)])) else {
                continue;
            };
            let allowed = APART * step.deviation.hypot(now.deviation);
            if (step.value - now.value).abs() > allowed {
                found.push(Difference {
                    link,
                    term,
                    step,
                    all: now,
                });
            }
        }
    }
    found
}

/// The links that each motor adds to those of the motors farther out, the farthest first.
pub(crate) fn order(gravity: &Gravity) -> Vec<(usize, Vec<LinkId>)> {
    let mut motors: Vec<usize> = (0..gravity.motors())
        .filter(|&m| !gravity.joints_of(m).is_empty())
        .collect();
    motors.sort_by_key(|&m| (gravity.lifted(m).len(), std::cmp::Reverse(m)));
    let mut covered: Vec<LinkId> = vec![];
    motors
        .into_iter()
        .map(|motor| {
            let mut added = gravity.lifted(motor);
            added.retain(|link| !covered.contains(link));
            covered.extend(&added);
            (motor, added)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim::desktop_arm;

    #[test]
    fn a_step_that_all_readings_contradict_is_reported() {
        let mechanism = desktop_arm().mechanism;
        let setup = crate::Setup {
            mechanism: &mechanism,
            up: crate::Up {
                direction: nalgebra::Vector3::z(),
                deviation: 0.0,
            },
            rated_torque: vec![],
            weight: None,
        };
        let samples: Vec<_> = (0..20)
            .map(|n| crate::Sample {
                joints: (0..6).map(|j| ((n * 7 + j * 3) as f64).sin()).collect(),
                motor: 5,
                reading: crate::Reading::Torque(0.0),
                deviation: 1e-3,
                weighted: false,
            })
            .collect();
        let all = crate::solve(&setup, &samples).unwrap();
        let mut step = segment(&all, vec![JointId(5)], vec![LinkId(6)]);
        assert!(differences(std::slice::from_ref(&step), &all).is_empty());
        let told = step.moment.iter_mut().flatten().next().expect("a moment");
        told.value += 1.0;
        assert_eq!(differences(&[step], &all).len(), 1);
    }

    #[test]
    fn goes_from_the_last_joint_to_the_base() {
        let mechanism = desktop_arm().mechanism;
        let order = order(&Gravity::new(&mechanism).unwrap());
        let motors: Vec<usize> = order.iter().map(|o| o.0).collect();
        assert_eq!(motors, vec![5, 4, 3, 2, 1, 0]);
        assert!(order.iter().all(|o| o.1.len() == 1));
        assert_eq!(order[0].1, vec![LinkId(6)]);
    }
}
