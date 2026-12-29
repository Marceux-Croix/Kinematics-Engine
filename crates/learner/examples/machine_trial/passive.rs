//! Measures how well a learned four-bar predicts its passive joints (requirement L8).

use mechanism::{Drive, Mechanism, solve_passive};
use sim::{ArmDesign, Coupling};

const STEPS: i32 = 80;

/// The largest error of a passive joint, in degrees, over the visited `range` of the motor.
/// `matches` names the real links that each learned part can be, the likeliest first. `None` for a machine without a loop.
/// Endless when the learned loop is not the real one.
pub fn passive_error(
    design: &ArmDesign,
    learned: &Mechanism,
    matches: &[Vec<usize>],
    range: [f64; 2],
) -> Option<f64> {
    let Coupling::Linked(linkage) = &design.coupling else {
        return None;
    };
    if learned.loops.is_empty() || design.mechanism.loops.is_empty() {
        return None;
    }
    let ratio = learned.actuation.terms.first()?.ratio;
    let driver = learned.actuation.terms[0].joint.0;
    let passive: Vec<(usize, usize)> = (0..learned.joints.len())
        .filter(|&joint| learned.joints[joint].drive == Drive::Passive)
        .map(|joint| (joint, matches[joint].first().map_or(0, |link| link - 1)))
        .collect();
    let mut real: Vec<usize> = passive.iter().map(|(_, joint)| *joint).collect();
    real.sort_unstable();
    if real != [1, 2] {
        return Some(f64::INFINITY);
    }
    let steps = 0..=STEPS;
    let turns =
        steps.map(|step| range[0] + (range[1] - range[0]) * f64::from(step) / f64::from(STEPS));
    let errors = turns.flat_map(|turn| {
        let truth = linkage.joints(&[turn]);
        let start = linkage.joints(&[0.0]);
        let mut positions = vec![0.0; learned.joints.len()];
        positions[driver] = ratio * turn;
        let found = solve_passive(learned, &positions);
        let one = |&(own, joint): &(usize, usize)| {
            // Every axis of the learned machine points along that of its motor.
            let turns = (found[own] - truth[joint] + start[joint]) / std::f64::consts::TAU;
            360.0 * (turns - turns.round()).abs()
        };
        passive.iter().map(one).collect::<Vec<_>>()
    });
    errors.max_by(f64::total_cmp)
}
