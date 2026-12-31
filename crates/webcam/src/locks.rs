//! What happened when focus, exposure and white balance were locked, in words for the user.

/// What happened with one setting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Lock {
    Locked,
    /// The camera or the system gives no way to hold it. A fixed focus is also reported so.
    NotOffered,
    Refused,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Locks {
    pub focus: Lock,
    pub exposure: Lock,
    pub white_balance: Lock,
}

impl Locks {
    /// One sentence for the user, or `None` when everything is locked.
    pub(crate) fn warning(&self, name: &str) -> Option<String> {
        let open: Vec<&str> = [
            (self.focus, "focus"),
            (self.exposure, "exposure"),
            (self.white_balance, "white balance"),
        ]
        .into_iter()
        .filter(|(lock, _)| *lock != Lock::Locked)
        .map(|(_, word)| word)
        .collect();
        (!open.is_empty()).then(|| {
            format!(
                "Webcam {name}: cannot lock {}. The program works, but a change of focus changes \
                 the lens values that it calculates. If the camera maker's program can switch off \
                 the automatic settings, do that.",
                open.join(", ")
            )
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_what_is_not_locked_is_named() {
        let mut locks = Locks {
            focus: Lock::Locked,
            exposure: Lock::Locked,
            white_balance: Lock::Locked,
        };
        assert_eq!(locks.warning("A"), None);
        locks.focus = Lock::NotOffered;
        locks.white_balance = Lock::Refused;
        let warning = locks.warning("A").unwrap();
        assert!(warning.starts_with("Webcam A: cannot lock focus, white balance."));
    }
}
