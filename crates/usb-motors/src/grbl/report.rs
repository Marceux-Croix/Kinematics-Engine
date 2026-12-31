//! Reads the lines that a GRBL controller sends.
//!
//! Source: GRBL v1.1 interface,
//! <https://github.com/gnea/grbl/blob/master/doc/markdown/interface.md>, sections "Real-time Status
//! Reports" and "Grbl Response Messages".

/// One line of the controller.
#[derive(Clone, Debug, PartialEq)]
pub enum Line {
    /// The oldest line that is not answered yet was accepted.
    Ok,
    /// It was refused. Holds the number of the error.
    Error(String),
    Status(Status),
    /// One setting, such as `$100=250.000`.
    Setting(u16, f64),
    /// The controller has just started.
    Started,
    /// Something else, or damaged.
    Other,
}

/// A status report.
#[derive(Clone, Debug, PartialEq)]
pub struct Status {
    /// "Idle", "Jog", "Run", "Alarm" and others, without a number that follows.
    pub state: String,
    pub place: Option<Place>,
    /// How far the work position lies from the machine position. Only in some reports.
    pub offset: Option<Vec<f64>>,
}

/// The positions of the axes, in the length unit of the controller.
#[derive(Clone, Debug, PartialEq)]
pub enum Place {
    Machine(Vec<f64>),
    Work(Vec<f64>),
}

/// Reads one line without its end.
pub fn parse(line: &str) -> Line {
    let line = line.trim();
    if line == "ok" {
        return Line::Ok;
    }
    if let Some(number) = line.strip_prefix("error:") {
        return Line::Error(number.into());
    }
    if line.starts_with("Grbl") {
        return Line::Started;
    }
    if let Some(inside) = line.strip_prefix('<').and_then(|l| l.strip_suffix('>')) {
        return status(inside).map_or(Line::Other, Line::Status);
    }
    let setting = line.strip_prefix('$').and_then(|rest| {
        let (number, value) = rest.split_once('=')?;
        Some(Line::Setting(number.parse().ok()?, finite(value)?))
    });
    setting.unwrap_or(Line::Other)
}

fn status(inside: &str) -> Option<Status> {
    let mut fields = inside.split('|');
    let state = fields.next()?.split(':').next()?;
    let mut status = Status {
        state: state.into(),
        place: None,
        offset: None,
    };
    for field in fields {
        // A damaged number makes the whole report worthless.
        match field.split_once(':') {
            Some(("MPos", list)) => status.place = Some(Place::Machine(numbers(list)?)),
            Some(("WPos", list)) => status.place = Some(Place::Work(numbers(list)?)),
            Some(("WCO", list)) => status.offset = Some(numbers(list)?),
            _ => {}
        }
    }
    Some(status)
}

fn numbers(list: &str) -> Option<Vec<f64>> {
    list.split(',').map(finite).collect()
}

fn finite(text: &str) -> Option<f64> {
    text.parse().ok().filter(|value: &f64| value.is_finite())
}

#[cfg(test)]
mod tests {
    use super::*;

    // The lines are examples of the GRBL documentation.
    #[test]
    fn the_lines_of_the_manual_are_read() {
        let status = |line| match parse(line) {
            Line::Status(status) => status,
            other => panic!("{other:?}"),
        };
        let idle = status("<Idle|MPos:0.000,-10.000,5.000|FS:0.0,0>\r");
        assert_eq!(idle.state, "Idle");
        assert_eq!(idle.place, Some(Place::Machine(vec![0.0, -10.0, 5.0])));
        let work = status("<Hold:1|WPos:-2.5,0.0,11.0|WCO:0.000,1.551,5.664>");
        assert_eq!(work.state, "Hold");
        assert_eq!(work.place, Some(Place::Work(vec![-2.5, 0.0, 11.0])));
        assert_eq!(work.offset, Some(vec![0.0, 1.551, 5.664]));
        assert_eq!(parse("$100=250.000"), Line::Setting(100, 250.0));
        assert_eq!(parse("ok"), Line::Ok);
        assert_eq!(parse("error:15"), Line::Error("15".into()));
        assert_eq!(parse("Grbl 1.1h ['$' for help]"), Line::Started);
    }

    #[test]
    fn damaged_lines_give_no_position() {
        for line in [
            "<Idle|MPos:0.000,-10.0",
            "dle|MPos:0.000,-10.000,5.000>",
            "<Idle|MPos:0.000,-1x.000,5.000>",
            "<Idle|MPos:0.000,,5.000>",
            "<Idle|MPos:NaN,0,0>",
            "\u{fffd}\u{1}",
        ] {
            assert_eq!(parse(line), Line::Other, "{line}");
        }
    }
}
