//! The touches of the table, on their own thread. They move motors and run under the rules of
//! learning: the same progress, the same Stop. The motors get their own limits back at the end.

use crate::{
    learning::{self, Learning, News},
    own_limits::OwnLimits,
};
use mechanism::Mechanism;
use safety::GuardedBus;
use std::{thread, time::Duration};
use touch::{Allowance, Toucher};

/// Low speed (radians per second) and torque (share of the rated torque) near the table. The
/// torque must still carry the machine.
const SPEED: f64 = 0.4;
const TORQUE: f64 = 0.7;
/// The most contacts of one run. The estimator needs seven, and more say more.
pub const CONTACTS: usize = 16;

/// What one run needs.
pub struct Run {
    pub bus: GuardedBus,
    pub model: Mechanism,
    /// The height above which everything around the machine is free.
    pub free_above: f64,
    pub contacts: usize,
}

/// Starts the run. The caller has the confirmation that only the table is near the machine.
pub fn start(run: Run) -> Learning {
    let own = OwnLimits(run.bus.clone());
    learning::run(run.bus, move |bus, tell| {
        // Dropped when this thread ends, after the last use of the motors.
        let _own = own;
        let result = Toucher {
            // A machine that the safety process stopped must not look like one that touched.
            bus: &mut bus.needing_ready(),
            wait: &mut |time: Duration| thread::sleep(time),
            model: &run.model,
            free_above: run.free_above,
            allowance: Allowance {
                surroundings_clear: true,
                speed: SPEED,
                torque: TORQUE,
                contacts: run.contacts,
            },
        }
        .run_with(&mut |done| {
            let _ = tell.send(News::Progress(done));
        });
        let _ = tell.send(News::Touched(Box::new(result)));
        Ok(())
    })
}
