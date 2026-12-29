//! Checks for the backends of the output and input interfaces.

use crate::{DeviceError, InputBus, OutputBus};
use std::time::Duration;

const ABSENT: &str = "no such channel";

fn assert_facts(id: &str, range: [f64; 2], rate: f64, delay: f64) {
    assert!(
        range[0].is_finite() && range[1].is_finite() && range[0] < range[1],
        "{id} has an empty range"
    );
    assert!(rate.is_finite() && rate > 0.0, "{id} has no rate");
    assert!(delay.is_finite() && delay >= 0.0, "{id} has no delay");
}

/// Sets every output to a value in its range and then back to rest.
pub fn check_output_bus(bus: &mut dyn OutputBus, mut wait: impl FnMut(Duration)) {
    let outputs = bus.outputs().expect("list the outputs");
    assert_eq!(
        outputs,
        bus.outputs().expect("list again"),
        "the list is not stable"
    );
    assert_eq!(
        bus.set_output(ABSENT, 0.0),
        Err(DeviceError::UnknownChannel(ABSENT.into()))
    );
    for output in &outputs {
        let id = &output.id;
        assert!(!output.unit.is_empty(), "{id} has no unit");
        assert_facts(id, output.range, output.rate, output.delay);
        let [low, high] = output.range;
        assert!(
            (low..=high).contains(&output.safe),
            "{id} is not safe at rest"
        );
        assert!(
            matches!(
                bus.set_output(id, f64::NAN),
                Err(DeviceError::InvalidValue(_))
            ),
            "{id} accepted a value that is not a number"
        );
        for value in [(low + high) / 2.0, high + 1.0, output.safe] {
            bus.set_output(id, value).expect("set");
            wait(Duration::from_secs_f64(1.0 / output.rate));
        }
    }
}

pub fn check_input_bus(bus: &mut dyn InputBus, mut wait: impl FnMut(Duration)) {
    let inputs = bus.inputs().expect("list the inputs");
    assert_eq!(
        inputs,
        bus.inputs().expect("list again"),
        "the list is not stable"
    );
    assert_eq!(
        bus.read_input(ABSENT),
        Err(DeviceError::UnknownChannel(ABSENT.into()))
    );
    for input in &inputs {
        let id = &input.id;
        assert!(!input.unit.is_empty(), "{id} has no unit");
        assert_facts(id, input.range, input.rate, input.delay);
        let first = bus.read_input(id).expect("read");
        wait(Duration::from_secs_f64(2.0 / input.rate));
        let second = bus.read_input(id).expect("read again");
        assert!(second.time > first.time, "{id} time does not advance");
        assert!(
            second.value.is_some_and(f64::is_finite),
            "{id} has no value"
        );
    }
}
