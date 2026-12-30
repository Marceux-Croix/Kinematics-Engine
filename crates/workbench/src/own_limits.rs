//! A guard that gives the motors their own limits back after a job that lowered them.

use device::MotorBus;

/// A request above the limits of the safety process is cut to them.
const FULL: f64 = 1e3;

/// Gives the motors the limits that they had before, also when the run ends by an error.
pub struct OwnLimits<B: MotorBus>(pub B);

impl<B: MotorBus> Drop for OwnLimits<B> {
    fn drop(&mut self) {
        let Ok(motors) = self.0.scan() else { return };
        for motor in motors {
            // A motor that does not answer must not keep the others low.
            let _ = self.0.set_caps(&motor.id, motor.max_speed.min(FULL), 1.0);
        }
    }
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
