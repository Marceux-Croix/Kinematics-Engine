//! What the caller allows the program to do while it touches things.

use crate::TouchError;

/// The most that a run may do. There is no default, because a person must confirm it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Allowance {
    /// A person has confirmed that nothing but the surface is near the machine.
    pub surroundings_clear: bool,
    /// Largest speed of a motor, in radians per second.
    pub speed: f64,
    /// Largest torque of a motor, as a share of its rated torque. It must be enough to carry the
    /// machine.
    pub torque: f64,
    /// Largest number of contacts.
    pub contacts: usize,
}

impl Allowance {
    /// Returns an error when this does not allow any motion.
    pub(crate) fn check(&self) -> Result<(), TouchError> {
        let is_share = self.torque > 0.0 && self.torque <= 1.0;
        let is_speed = self.speed > 0.0 && self.speed.is_finite();
        if self.surroundings_clear && is_share && is_speed && self.contacts > 0 {
            Ok(())
        } else {
            Err(TouchError::NotAllowed)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn anything_missing_forbids_the_run() {
        let whole = Allowance {
            surroundings_clear: true,
            speed: 0.3,
            torque: 0.5,
            contacts: 12,
        };
        assert_eq!(whole.check(), Ok(()));
        let missing = [
            Allowance {
                surroundings_clear: false,
                ..whole
            },
            Allowance {
                speed: 0.0,
                ..whole
            },
            Allowance {
                speed: f64::NAN,
                ..whole
            },
            Allowance {
                torque: 1.2,
                ..whole
            },
            Allowance {
                contacts: 0,
                ..whole
            },
        ];
        for allowance in missing {
            assert_eq!(allowance.check(), Err(TouchError::NotAllowed));
        }
    }
}
