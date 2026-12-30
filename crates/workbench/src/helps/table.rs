//! The touches of the table, on their own thread. They move motors and run under the rules of
//! learning: the same progress, the same Stop. The motors get their own limits back at the end.

use crate::learning::{self, Learning, News};
use device::MotorBus;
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
/// A request above the limits of the safety process is cut to them.
const FULL: f64 = 1e3;

/// What one run needs.
pub struct Run {
    pub bus: GuardedBus,
    pub model: Mechanism,
    /// The height above which everything around the machine is free.
    pub free_above: f64,
    pub contacts: usize,
}

/// Gives the motors the limits that they had before, also when the run ends by an error.
struct OwnLimits<B: MotorBus>(B);

impl<B: MotorBus> Drop for OwnLimits<B> {
    fn drop(&mut self) {
        let Ok(motors) = self.0.scan() else { return };
        for motor in motors {
            // A motor that does not answer must not keep the others low.
            let _ = self.0.set_caps(&motor.id, motor.max_speed.min(FULL), 1.0);
        }
    }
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

#[cfg(test)]
mod tests {
    use super::*;
    use device::{DeviceError, MotorId, MotorInfo, MotorState};
    use sim::{Clock, SimMotorBus, SimWorld, desktop_arm};
    use std::sync::{Arc, Mutex};

    /// Notes the limits that are set.
    struct Noted(SimMotorBus, Arc<Mutex<Vec<[f64; 2]>>>);

    impl MotorBus for Noted {
        fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
            self.0.scan()
        }
        fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
            self.0.read(id)
        }
        fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError> {
            self.0.set_goal(id, position)
        }
        fn set_caps(&mut self, id: &MotorId, speed: f64, torque: f64) -> Result<(), DeviceError> {
            self.1.lock().unwrap().push([speed, torque]);
            self.0.set_caps(id, speed, torque)
        }
        fn set_torque(&mut self, id: &MotorId, on: bool) -> Result<(), DeviceError> {
            self.0.set_torque(id, on)
        }
    }

    #[test]
    fn every_motor_gets_its_own_limits_back() {
        let bus = SimMotorBus::new(SimWorld::new(desktop_arm(), Clock::manual()));
        let set = Arc::new(Mutex::new(vec![]));
        let mut noted = Noted(bus, set.clone());
        let motors = noted.scan().unwrap();
        drop(OwnLimits(noted));
        let set = set.lock().unwrap();
        assert_eq!(set.len(), motors.len());
        for (limits, motor) in set.iter().zip(&motors) {
            assert_eq!(*limits, [motor.max_speed.min(FULL), 1.0]);
        }
    }
}
