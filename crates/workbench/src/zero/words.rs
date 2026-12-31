//! What the user is told about the start position and lost steps.

use mechanism::MotorAddress;

/// What a person can do when the pictures do not help.
const BY_HAND: &str = "Learn the machine again. Or switch the motors off, put the machine by hand in the position where the learning began, and start the program again.";

pub const AFTER_START: &str = "The motors only count their steps, and the count began again. The machine must stand where the learning began. The program looks at the pictures to check this before it moves.";
pub const NO_PICTURES: &str = "The motors only count their steps, and this saved model has no pictures of the start position. Learn the machine again, or confirm that it stands exactly where the learning began.";
pub const POWER_LOST: &str = "A motor that only counts its steps stopped answering or began its count again, so the program does not know where the machine stands. Start the program again with the machine in the position where the learning began.";
pub const LEARNING_ENDED: &str = "The learning ended early, and a motor may have lost steps meanwhile. The machine must go to its start position and look before it is moved.";
pub const NO_CAMERA: &str = "No camera shows the start position as before, so the program cannot see whether a motor lost steps. Learn the machine again to have this check.";
pub const SURE: &str = "The pictures show that the machine stands in its start position.";
pub const CONFIRMED: &str = "The start position is confirmed.";
pub const ANNOUNCED: &str = "The machine soon goes to its start position to look for lost steps, and then comes back. Press Stop if it must not.";
pub const CHECKING: &str =
    "The machine goes to its start position and looks for lost steps. Stop ends this.";
pub const NO_LOSS: &str = "No motor lost steps.";

/// A tip stayed off its place although the camera tried to help.
pub fn tip_is_off(can_look: bool) -> String {
    let next = match can_look {
        true => "Let the machine check its start position before you go on.",
        false => "Learn the machine again before you go on.",
    };
    format!(
        "The camera sees the tip far from where the motor counts put it, so the machine stopped. A motor probably lost steps. {next}"
    )
}

pub fn cameras_moved() -> String {
    "The camera does not stand where it stood during the learning, or it sees nothing behind the machine to tell. So the pictures do not show whether the machine is in its start position. Put the camera back and look again, confirm that the machine stands exactly where the learning began, or learn it again.".into()
}

pub fn unseen() -> String {
    format!(
        "The pictures do not show the machine in its start position. Something hides it, or it stands elsewhere, for example because a motor lost steps. Clear the view and look again. {BY_HAND}"
    )
}

/// The names of some motors: "motor 1, 3".
fn named(motors: &[usize], names: &[MotorAddress]) -> String {
    let names = motors.iter().filter_map(|&motor| names.get(motor));
    let names: Vec<&str> = names.map(|name| name.0.as_str()).collect();
    format!("motor {}", names.join(", "))
}

pub fn hidden(motors: &[usize], names: &[MotorAddress]) -> String {
    format!(
        "The pictures do not show well enough where {} stands. Confirm that the machine stands exactly where the learning began, or learn it again.",
        named(motors, names)
    )
}

/// How far the machine is away, so that a person can put it back: "motor 2 by about 7 degrees".
fn distances(away: &[usize], off: &[f64], names: &[MotorAddress]) -> String {
    let each = away.iter().map(|&motor| {
        let degrees = off[motor].abs().to_degrees();
        format!("{} by about {degrees:.0} degrees", named(&[motor], names))
    });
    each.collect::<Vec<_>>().join(", ")
}

pub fn far(away: &[usize], off: &[f64], names: &[MotorAddress]) -> String {
    format!(
        "The machine does not stand in its start position: {} away. {BY_HAND}",
        distances(away, off, names)
    )
}

pub fn near(away: &[usize], off: &[f64], names: &[MotorAddress]) -> String {
    let distances = distances(away, off, names).replace(" 0 degrees", " half a degree");
    format!(
        "The machine stands a little beside its start position: {distances}. It must go there and look again before you move it."
    )
}

pub fn correcting(away: &[usize], names: &[MotorAddress]) -> String {
    format!(
        "The pictures show that {} lost steps. The machine goes back to its start position and corrects the count.",
        named(away, names)
    )
}

pub fn lost(away: &[usize], names: &[MotorAddress]) -> String {
    format!(
        "The machine stopped. Probably {} lost steps, and the pictures do not show well enough where it stands now. {BY_HAND}",
        named(away, names)
    )
}

pub fn not_at_start(motor: &str) -> String {
    format!(
        "Motor {motor} measures its position and is not in its start position, so the pictures cannot be compared. Put it there by hand."
    )
}

pub fn no_way(reason: &str) -> String {
    format!(
        "Lost steps were not looked for, because the start position cannot be reached: {reason}."
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_words_say_which_motor_is_how_far_away() {
        let names: Vec<_> = ["a", "b", "c"].map(|n| MotorAddress(n.into())).into();
        let off = [0.0, -0.126, 0.004];
        assert!(far(&[1], &off, &names).contains("motor b by about 7 degrees away"));
        assert!(near(&[2], &off, &names).contains("motor c by about half a degree"));
        assert!(lost(&[1, 2], &names).contains("motor b, c lost steps"));
    }
}
