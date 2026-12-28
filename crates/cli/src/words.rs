//! The state of the arm in words.

use protocol::ArmState;
use std::fmt::Write;

pub fn describe(state: &ArmState) -> String {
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
        let place = joint.map_or("not reported".into(), |p| {
            format!("{:.1} deg", p.to_degrees())
        });
        let _ = writeln!(text, "  joint {}: {place}", index + 1);
    }
    if let Some([x, y, z]) = state.tip {
        let _ = writeln!(text, "  tip: {x:.4} {y:.4} {z:.4}");
    }
    if let Some(notice) = &state.notice {
        let _ = writeln!(text, "{notice}");
    }
    text
}
