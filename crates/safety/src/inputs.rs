//! Reads the inputs no faster than they give new values, and watches that each reading stays in its
//! safe range.

use device::{DeviceError, InputBus, InputInfo, Reading};
use std::time::Duration;

/// The sensors of the machine and their newest readings.
pub(crate) struct Inputs {
    bus: Box<dyn InputBus>,
    watched: Vec<Input>,
}

/// One sensor and what the guard remembers about it.
struct Input {
    info: InputInfo,
    /// The newest reading.
    reading: Option<Reading>,
    /// When it was last read, as time since the process started.
    read_at: Option<Duration>,
    /// Bad readings in a row.
    bad: u32,
}

impl Inputs {
    /// Takes the list of inputs from the device. Fails when the list cannot be had.
    pub fn new(mut bus: Box<dyn InputBus>) -> Result<Self, DeviceError> {
        let watched = bus.inputs()?.into_iter().map(|info| Input {
            info,
            reading: None,
            read_at: None,
            bad: 0,
        });
        Ok(Self {
            watched: watched.collect(),
            bus,
        })
    }

    /// Returns the facts of every input.
    pub fn infos(&self) -> Vec<InputInfo> {
        self.watched
            .iter()
            .map(|input| input.info.clone())
            .collect()
    }

    /// Returns the newest reading of each input that was read.
    pub fn readings(&self) -> Vec<Reading> {
        self.watched
            .iter()
            .filter_map(|input| input.reading.clone())
            .collect()
    }

    /// Reads the inputs that are due. Returns why the machine must stop when one input was bad
    /// `strikes` times in a row: outside its safe range, without a value, or not readable.
    pub fn read(&mut self, now: Duration, strikes: u32) -> Option<String> {
        let mut trouble = None;
        for input in &mut self.watched {
            let pause = Duration::from_secs_f64((1.0 / input.info.rate.max(1e-3)).min(3600.0));
            if input
                .read_at
                .is_some_and(|at| now.saturating_sub(at) < pause)
            {
                continue;
            }
            input.read_at = Some(now);
            let id = &input.info.id;
            let [low, high] = input.info.range;
            let fault = match self.bus.read_input(id) {
                Ok(reading) => {
                    let value = reading.value;
                    input.reading = Some(reading);
                    match value {
                        Some(value) if (low..=high).contains(&value) => None,
                        Some(_) => Some(format!("Input {id} is outside its safe range.")),
                        None => Some(format!("Input {id} gives no value.")),
                    }
                }
                Err(error) => Some(error.to_string()),
            };
            input.bad = if fault.is_some() { input.bad + 1 } else { 0 };
            if input.bad >= strikes {
                trouble = trouble.or(fault);
            }
        }
        trouble
    }
}
