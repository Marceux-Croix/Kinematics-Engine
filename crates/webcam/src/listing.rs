//! The order and the names of the webcams, and which of them a start option means.

/// One webcam of this computer.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Listed {
    /// Name for the user. Two webcams of the same model get different names.
    pub name: String,
    /// What the system calls this one camera. For a camera on USB it follows the port, so it
    /// stays the same between starts while the camera stays in its port.
    pub id: String,
}

/// Sorts by the system's identifier and numbers equal names: "Cam", "Cam (2)".
pub(crate) fn arrange(mut found: Vec<Listed>) -> Vec<Listed> {
    found.sort_by(|a, b| a.id.cmp(&b.id));
    found.dedup_by(|a, b| a.id == b.id);
    let names: Vec<String> = found.iter().map(|one| one.name.clone()).collect();
    for (place, one) in found.iter_mut().enumerate() {
        let before = names[..place].iter().filter(|name| **name == names[place]);
        match before.count() {
            0 => {}
            earlier => one.name = format!("{} ({})", names[place], earlier + 1),
        }
    }
    found
}

/// The webcams that `which` means: all for "", the one with that number (from 1), or the one
/// whose name contains `which`. A part that fits several names is refused.
pub(crate) fn select(all: &[Listed], which: &str) -> Result<Vec<Listed>, String> {
    if all.is_empty() {
        return Err("no webcam was found".into());
    }
    if which.is_empty() {
        return Ok(all.to_vec());
    }
    let names = || {
        let numbered = all.iter().enumerate();
        let numbered = numbered.map(|(place, one)| format!("{}: {}", place + 1, one.name));
        numbered.collect::<Vec<_>>().join(", ")
    };
    if let Ok(number) = which.parse::<usize>()
        && let Some(one) = number.checked_sub(1).and_then(|place| all.get(place))
    {
        return Ok(vec![one.clone()]);
    }
    let part = which.to_lowercase();
    // A whole name wins, so that "Cam" can be chosen beside "Cam (2)".
    let whole = all.iter().find(|one| one.name.to_lowercase() == part);
    let fits: Vec<&Listed> = match whole {
        Some(one) => vec![one],
        None => all
            .iter()
            .filter(|one| one.name.to_lowercase().contains(&part))
            .collect(),
    };
    match fits[..] {
        [one] => Ok(vec![one.clone()]),
        [] => Err(format!(
            "there is no webcam {which:?}; the webcams are {}",
            names()
        )),
        _ => Err(format!(
            "{which:?} fits several webcams; give the number: {}",
            names()
        )),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn found() -> Vec<Listed> {
        let one = |name: &str, id: &str| Listed {
            name: name.into(),
            id: id.into(),
        };
        arrange(vec![
            one("C920", "usb-2"),
            one("Built-in", "pci-1"),
            one("C920", "usb-1"),
        ])
    }

    #[test]
    fn the_order_follows_the_port_and_twins_stay_apart() {
        let names: Vec<_> = found().into_iter().map(|one| (one.name, one.id)).collect();
        let expected = [
            ("Built-in", "pci-1"),
            ("C920", "usb-1"),
            ("C920 (2)", "usb-2"),
        ];
        assert_eq!(names, expected.map(|(n, i)| (n.to_string(), i.to_string())));
    }

    #[test]
    fn a_number_or_a_part_of_a_name_picks_one() {
        let ids = |which| {
            let chosen = select(&found(), which).unwrap();
            chosen.into_iter().map(|one| one.id).collect::<Vec<_>>()
        };
        assert_eq!(ids(""), ["pci-1", "usb-1", "usb-2"]);
        assert_eq!(ids("2"), ["usb-1"]);
        assert_eq!(ids("built"), ["pci-1"]);
        assert_eq!(ids("c920"), ["usb-1"]);
        assert_eq!(ids("(2)"), ["usb-2"]);
        // A number that is not in the list is a part of a name.
        assert_eq!(ids("920 (2)"), ["usb-2"]);
    }

    #[test]
    fn what_fits_nothing_or_much_is_named_in_the_error() {
        for which in ["0", "4", "roof", "c"] {
            let error = select(&found(), which).unwrap_err();
            assert!(error.contains("1: Built-in"), "{which}: {error}");
        }
        assert!(select(&[], "").unwrap_err().contains("no webcam"));
    }
}
