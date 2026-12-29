//! The arm with the true model of a simulated machine, for the tests.

use super::*;
use crate::{devices, following::Following};
use std::thread;

/// Starts the workbench's arm on a simulated machine, as if it had learned it.
pub fn known(name: &str) -> (Arm, sim::ArmDesign) {
    let design = sim::design_by_name(name).unwrap();
    let motors = format!("sim:{name}");
    let folder = std::env::temp_dir().join("ke-arm-test");
    let devices = devices::open(devices::Choice {
        motors: &motors,
        cameras: &[],
        plugins: &folder,
        allowed: &[],
        sim_shape: None,
    })
    .unwrap();
    let knowledge = Knowledge {
        model: Some(design.mechanism.clone()),
        learned: true,
        ..Knowledge::default()
    };
    let arm = Arm::new(Parts {
        bus: devices.motors,
        cameras: vec![],
        knowledge,
        recorder: Recorder::off(),
        desk: Desk::new(folder.clone()),
        plugins: PluginDesk::new(&folder, folder.clone(), vec![]),
        following: Following::new(folder),
        record_pictures: false,
        hand: None,
    })
    .unwrap();
    (arm, design)
}

/// Runs cycles until the arm rests again.
pub fn settle(arm: &mut Arm) -> ArmState {
    let mut resting = 0;
    for _ in 0..600 {
        thread::sleep(CYCLE);
        let state = arm.cycle();
        resting = if state.busy { 0 } else { resting + 1 };
        if resting > 15 {
            return state;
        }
    }
    panic!("the arm never rests");
}
