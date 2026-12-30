//! The words and numbers of a weighing, from what the calculation found.

use mechanism::Mechanism;
use protocol::{PartWeighed, SIMULATION_ONLY, SegmentWeight, Weighing};
use weights::{Outcome, PartWeight, Scale, Segment};

const GRAMS: f64 = 1000.0;

const IN_PROPORTION: &str = "in proportion only; the share shows when all joints are done";
const ESTIMATE: &str = "estimated from the motor readings and the shape of the part";
const NO_SHAPE: &str = "estimated from the motor readings alone; the part has no solid shape, so the model does not hold it";
const NOTHING: &str = "the readings and the shape give no weight above zero";

/// One segment as it is known at its own step. `kilograms` says whether there is a unit.
pub fn segment(entry: &Segment, kilograms: bool) -> SegmentWeight {
    let mass = entry.mass.filter(|_| kilograms);
    let in_proportion = !kilograms && entry.mass.is_some();
    SegmentWeight {
        joints: entry.joints.iter().map(|joint| joint.0).collect(),
        links: entry.links.iter().map(|link| link.0).collect(),
        grams: mass.map(|m| GRAMS * m.value),
        error_grams: mass.map(|m| GRAMS * m.deviation),
        share: None,
        reason: entry
            .reason
            .clone()
            .or_else(|| in_proportion.then(|| IN_PROPORTION.into())),
    }
}

/// The whole report at the end. `model` is the model that was measured.
pub fn finished(outcome: &Outcome, model: &Mechanism) -> Weighing {
    let kilograms = outcome.weights.scale == Scale::Kilograms;
    let parts = outcome.weights.estimated();
    let total: f64 = parts.iter().filter_map(|p| Some(p.mass?.value)).sum();
    let segments = outcome.segments.iter().map(|entry| {
        let mut found = segment(entry, kilograms);
        found.share = entry
            .mass
            .filter(|_| !kilograms && total > 0.0)
            .map(|mass| mass.value / total);
        // The share says itself that it is in proportion only.
        if found.share.is_some() {
            found.reason.clone_from(&entry.reason);
        }
        found
    });
    Weighing {
        proportions: !kilograms,
        segments: segments.collect(),
        parts: parts
            .iter()
            .map(|p| part(p, model, (!kilograms).then_some(total)))
            .collect(),
        note: SIMULATION_ONLY.into(),
    }
}

/// `total` is the weight of all parts, when the weights are only in proportion.
fn part(found: &PartWeight, model: &Mechanism, total: Option<f64>) -> PartWeighed {
    let mass = found.mass.filter(|_| total.is_none());
    let share = found.mass.zip(total.filter(|total| *total > 0.0));
    let shaped = model.links[found.link.0].body.is_some();
    let reason = match (found.mass, found.doubt) {
        (None, _) => NOTHING,
        (_, Some(doubt)) => doubt,
        _ if shaped => ESTIMATE,
        _ => NO_SHAPE,
    };
    PartWeighed {
        link: found.link.0,
        grams: mass.map(|m| GRAMS * m.value),
        error_grams: mass.map(|m| GRAMS * m.deviation),
        share: share.map(|(m, total)| m.value / total),
        error_share: share.map(|(m, total)| m.deviation / total),
        guess: found.mass.is_none() || found.doubt.is_some(),
        reason: reason.into(),
    }
}

/// The report of weights that the model holds, for example after a restart. `None` without
/// any.
pub fn held(model: &Mechanism) -> Option<Weighing> {
    let parts: Vec<PartWeighed> = model
        .links
        .iter()
        .enumerate()
        .filter_map(|(link, part)| {
            let mass = &part.weight.as_ref()?.mass;
            Some(PartWeighed {
                link,
                grams: Some(GRAMS * mass.value),
                error_grams: mass.deviation.map(|d| GRAMS * d),
                share: None,
                error_share: None,
                guess: !mass.is_known(),
                reason: mass.reason.clone().unwrap_or_else(|| ESTIMATE.into()),
            })
        })
        .collect();
    (!parts.is_empty()).then_some(Weighing {
        parts,
        note: SIMULATION_ONLY.into(),
        ..Weighing::default()
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use mechanism::{JointId, Learned, LinkId, Weight};
    use nalgebra::{Matrix3, Point3};
    use weights::Estimate;

    fn entry(mass: Option<f64>, reason: Option<&str>) -> Segment {
        Segment {
            joints: vec![JointId(4)],
            links: vec![LinkId(5)],
            mass: mass.map(|value| Estimate {
                value,
                deviation: value / 10.0,
            }),
            moment: [None; 3],
            center: [None; 3],
            reason: reason.map(String::from),
        }
    }

    #[test]
    fn a_segment_shows_grams_only_with_a_unit() {
        let found = segment(&entry(Some(0.25), None), true);
        assert_eq!((found.grams, found.error_grams), (Some(250.0), Some(25.0)));
        assert_eq!(found.reason, None);
        let found = segment(&entry(Some(0.25), None), false);
        assert_eq!(found.grams, None);
        assert_eq!(found.reason.as_deref(), Some(IN_PROPORTION));
        let found = segment(&entry(None, Some("no weight")), true);
        assert_eq!(found.reason.as_deref(), Some("no weight"));
    }

    #[test]
    fn the_weights_of_a_model_become_a_report_with_estimates_and_guesses() {
        let mut model = sim::design_by_name("desktop").unwrap().mechanism;
        assert_eq!(held(&model), None);
        let weight = |mass| Weight {
            mass,
            center: Point3::origin(),
            inertia: Matrix3::identity(),
        };
        model.links[1].weight = Some(weight(Learned::estimated(0.5, 0.1)));
        model.links[2].weight = Some(weight(Learned::unknown(0.2, "not felt")));
        let parts = held(&model).unwrap().parts;
        assert_eq!((parts[0].grams, parts[0].guess), (Some(500.0), false));
        assert_eq!(
            (parts[1].guess, parts[1].reason.as_str()),
            (true, "not felt")
        );
    }
}
