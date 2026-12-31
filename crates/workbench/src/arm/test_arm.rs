//! The arm with the true model of a simulated machine, or one a little off, for the
//! tests.

use super::*;
use crate::{devices, following::Following};
use std::thread;

/// Starts the workbench's arm on a simulated machine, as if it had learned it.
pub fn known(name: &str) -> (Arm, sim::ArmDesign) {
    let design = sim::design_by_name(name).unwrap();
    let model = design.mechanism.clone();
    (started(name, model, &[]), design)
}

/// The same with a given model and simulated cameras, by their names.
pub fn started(name: &str, model: Mechanism, cameras: &[&str]) -> Arm {
    let knowledge = Knowledge {
        model: Some(model),
        learned: true,
        ..Knowledge::default()
    };
    with_knowledge(name, knowledge, cameras, Recorder::off())
}

/// The arm with what it knows at the start.
pub fn with_knowledge(
    name: &str,
    knowledge: Knowledge,
    cameras: &[&str],
    recorder: Recorder,
) -> Arm {
    opened(name, knowledge, cameras, recorder, false)
}

/// The arm on a hard table, or in the air.
pub fn opened(
    name: &str,
    knowledge: Knowledge,
    cameras: &[&str],
    recorder: Recorder,
    sim_table: bool,
) -> Arm {
    simulated(name, knowledge, cameras, recorder, sim_table, None)
}

/// The same, with motors that report the given readings.
pub fn simulated(
    name: &str,
    knowledge: Knowledge,
    cameras: &[&str],
    recorder: Recorder,
    sim_table: bool,
    sim_readings: Option<&str>,
) -> Arm {
    let motors = format!("sim:{name}");
    let folder = std::env::temp_dir().join("ke-arm-test");
    let cameras: Vec<String> = cameras.iter().map(|c| c.to_string()).collect();
    let devices = devices::open(devices::Choice {
        motors: &motors,
        steps_per_turn: None,
        cameras: &cameras,
        plugins: &folder,
        allowed: &[],
        sim_shape: None,
        sim_table,
        sim_readings,
    })
    .unwrap();
    Arm::new(Parts {
        bus: devices.motors,
        cameras: crate::pictures::start(devices.cameras).shared,
        knowledge,
        recorder,
        desk: Desk::new(folder.clone()),
        plugins: PluginDesk::new(&folder, folder.clone(), vec![]),
        following: Following::new(folder),
        record_pictures: false,
        hand: None,
    })
    .unwrap()
}

/// Cycles after which a test that waits has failed: two minutes. Drawing the pictures takes long when
/// many tests run at once.
pub const LONGEST_WAIT: usize = 6000;

/// Runs cycles until the arm rests again.
pub fn settle(arm: &mut Arm) -> ArmState {
    let mut resting = 0;
    for _ in 0..LONGEST_WAIT {
        thread::sleep(CYCLE);
        let state = arm.cycle();
        resting = if state.busy { 0 } else { resting + 1 };
        if resting > 15 {
            return state;
        }
    }
    panic!("the arm never rests");
}
