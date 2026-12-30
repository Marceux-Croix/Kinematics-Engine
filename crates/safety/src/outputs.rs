//! The rules for outputs: each value is cut to the safe range of its output, sent no faster than
//! the output takes it, and set back to rest by a stop.

use device::{DeviceError, OutputBus, OutputInfo};
use std::time::Duration;

/// The outputs of the machine and what each was told.
pub(crate) struct Outputs {
    bus: Box<dyn OutputBus>,
    watched: Vec<Output>,
}

/// One output and what the guard remembers about it.
struct Output {
    info: OutputInfo,
    /// What the device was told last. `None` when that failed.
    told: Option<f64>,
    /// The value that it should have, inside its safe range.
    wanted: f64,
    /// When it was told, as time since the process started. `None` makes the next value due at
    /// once.
    told_at: Option<Duration>,
}

impl Outputs {
    /// Puts every output at rest. Fails when the range or the rest value or the rate of an output
    /// makes no sense, or a setting fails.
    pub fn new(mut bus: Box<dyn OutputBus>) -> Result<Self, DeviceError> {
        let mut watched = vec![];
        for info in bus.outputs()? {
            let [low, high] = info.range;
            let sane = low.is_finite()
                && high.is_finite()
                && (low..=high).contains(&info.safe)
                && info.rate > 0.0;
            if !sane {
                return Err(DeviceError::Lost(format!(
                    "output {} has no safe value",
                    info.id
                )));
            }
            bus.set_output(&info.id, info.safe)?;
            watched.push(Output {
                told: Some(info.safe),
                wanted: info.safe,
                told_at: None,
                info,
            });
        }
        Ok(Self { bus, watched })
    }

    /// Returns the facts of every output.
    pub fn infos(&self) -> Vec<OutputInfo> {
        self.watched
            .iter()
            .map(|output| output.info.clone())
            .collect()
    }

    /// Returns what each output is set to, as (id, value). An output whose last setting failed is
    /// left out.
    pub fn values(&self) -> Vec<(String, f64)> {
        let known = |output: &Output| Some((output.info.id.clone(), output.told?));
        self.watched.iter().filter_map(known).collect()
    }

    /// Whether any output is, or may be, away from rest.
    pub fn is_active(&self) -> bool {
        let rest = |output: &Output| {
            output.wanted == output.info.safe && output.told == Some(output.info.safe)
        };
        !self.watched.iter().all(rest)
    }

    /// Asks for a value, cut to the safe range, and sends what is due. `now` is the time since the
    /// process started. Fails for an unknown id, a value that is not a finite number, or a device
    /// that fails.
    pub fn want(&mut self, id: &str, value: f64, now: Duration) -> Result<(), DeviceError> {
        if !value.is_finite() {
            return Err(DeviceError::InvalidValue(id.into()));
        }
        let output = self.watched.iter_mut().find(|output| output.info.id == id);
        let output = output.ok_or_else(|| DeviceError::UnknownChannel(id.into()))?;
        let [low, high] = output.info.range;
        output.wanted = value.clamp(low, high);
        self.send(now)
    }

    /// Sends each new value whose output had its pause (1 / rate, at most an hour). Returns at the
    /// first device that fails.
    pub fn send(&mut self, now: Duration) -> Result<(), DeviceError> {
        for output in &mut self.watched {
            let pause = Duration::from_secs_f64((1.0 / output.info.rate).min(3600.0));
            let due = output
                .told_at
                .is_none_or(|at| now.saturating_sub(at) >= pause);
            if due && output.told != Some(output.wanted) {
                output.told = None;
                self.bus.set_output(&output.info.id, output.wanted)?;
                output.told = Some(output.wanted);
                output.told_at = Some(now);
            }
        }
        Ok(())
    }

    /// Puts every output at rest at once, whatever its rate. One that fails does not keep the
    /// others from being told, and `send` tries it again.
    pub fn rest(&mut self) {
        for output in &mut self.watched {
            output.wanted = output.info.safe;
            let told = self.bus.set_output(&output.info.id, output.wanted);
            output.told = told.is_ok().then_some(output.wanted);
            output.told_at = None;
        }
    }
}
