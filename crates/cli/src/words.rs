//! The state of the arm in words.

use crate::joint_words::shown;
use mechanism::Mechanism;
use protocol::ArmState;
use std::fmt::Write;

/// The model gives the kind of each joint, and so its unit.
pub fn describe(model: Option<&Mechanism>, state: &ArmState) -> String {
    let mut text = String::new();
    let mode = format!("{:?}", state.mode);
    let doing = match (state.learning, state.running) {
        (Some(done), _) => format!("learning, {:.0}%", 100.0 * done),
        (_, Some(running)) if running.paused => "paused".into(),
        (_, Some(_)) => "moving".into(),
        _ if state.busy => "moving".into(),
        _ => "at rest".into(),
    };
    let _ = writeln!(text, "{mode}, {doing}");
    for (index, joint) in state.joints.iter().enumerate() {
        let place = joint.map_or("not reported".into(), |p| shown(model, index, p));
        let _ = writeln!(text, "  joint {}: {place}", index + 1);
    }
    if state.tips.len() > 1 {
        for (number, mark) in state.tips.iter().enumerate() {
            let [x, y, z] = mark.place;
            let _ = writeln!(text, "  tip {}: {x:.4} {y:.4} {z:.4}", number + 1);
        }
    } else if let Some([x, y, z]) = state.tip {
        let _ = writeln!(text, "  tip: {x:.4} {y:.4} {z:.4}");
    }
    if let Some(notice) = &state.notice {
        let _ = writeln!(text, "{notice}");
    }
    // While a check runs, the notice already says the same.
    let check = state.start_check.as_ref();
    if let Some(check) = check.filter(|check| Some(&check.why) != state.notice.as_ref()) {
        let _ = writeln!(text, "{}", check.why);
    }
    text
}
