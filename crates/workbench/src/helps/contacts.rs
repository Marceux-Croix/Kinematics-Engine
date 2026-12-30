//! What the touches of the table give: a fact, or the reason why there is none, in words for the
//! user.

use super::facts::Fact;
use estimator::TouchedSurface;
use touch::TouchError;

/// Fewer contacts say nothing about the joints (see the method of the estimator).
pub const FEWEST: usize = 7;

/// The names of the motors in the two orders that meet here.
pub struct Motors<'a> {
    /// In the order of the motors of the model, which is the order of the contacts.
    pub model: &'a [String],
    /// In the order of the recording, which is the order of the facts.
    pub recording: &'a [String],
    /// The present positions, in the order of the recording, for motors that the model does not
    /// have.
    pub now: &'a [f64],
}

/// The fact and what to tell the user, or why nothing changes. `surface` has its error in units
/// of the model. `ended` is the reason for an early end.
pub fn fact(
    surface: TouchedSurface,
    ended: Option<TouchError>,
    motors: &Motors,
) -> Result<(Fact, String), String> {
    let count = surface.touches.len();
    let early = ended.map(|reason| format!(" The run ended early: {reason}."));
    let early = early.unwrap_or_default();
    if count < FEWEST {
        return Err(format!(
            "The table was touched {count} times, and {FEWEST} are needed, so nothing changed.{early}"
        ));
    }
    let contacts = surface.touches.iter().map(|touch| {
        let at = |(name, now): (&String, &f64)| {
            let found = motors.model.iter().position(|other| other == name);
            found.and_then(|at| touch.get(at)).copied().unwrap_or(*now)
        };
        motors.recording.iter().zip(motors.now).map(at).collect()
    });
    let words = format!("The program touched the table {count} times.{early}");
    let fact = Fact::Table {
        joint: surface.link,
        contacts: contacts.collect(),
        error: surface.error,
    };
    Ok((fact, words))
}

/// Why a run that did not move changed nothing.
pub fn refusal(reason: &TouchError) -> String {
    format!("The table was not touched: {reason}. Nothing changed.")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn surface(count: usize) -> TouchedSurface {
        TouchedSurface {
            link: 5,
            touches: (0..count).map(|n| vec![n as f64, 10.0]).collect(),
            error: 0.002,
        }
    }

    fn names(names: &[&str]) -> Vec<String> {
        names.iter().map(|name| name.to_string()).collect()
    }

    #[test]
    fn the_contacts_take_the_order_of_the_recording() {
        let (model, recording) = (names(&["b", "a"]), names(&["a", "c", "b"]));
        let motors = Motors {
            model: &model,
            recording: &recording,
            now: &[0.0, 0.5, 0.0],
        };
        let (fact, words) = fact(surface(FEWEST), None, &motors).unwrap();
        let Fact::Table {
            joint, contacts, ..
        } = fact
        else {
            panic!("not a table");
        };
        assert_eq!((joint, contacts.len()), (5, FEWEST));
        assert_eq!(contacts[1], [10.0, 0.5, 1.0]);
        assert_eq!(words, "The program touched the table 7 times.");
    }

    #[test]
    fn too_few_contacts_change_nothing_and_say_why() {
        let motors = Motors {
            model: &[],
            recording: &[],
            now: &[],
        };
        let words = fact(surface(3), Some(TouchError::OtherPart), &motors).unwrap_err();
        assert!(
            words.contains("3 times") && words.contains("another part"),
            "{words}"
        );
        assert!(refusal(&TouchError::NoPlace).contains("no position above the surface"));
    }
}
