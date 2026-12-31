//! Reads and moves all motors together, in the order of the model.

use crate::{TouchError, feel::Sample};
use device::{MotorBus, MotorId, MotorInfo};
use mechanism::Mechanism;
use std::time::Duration;

/// Time between two goals. The safety process works in the same step.
pub(crate) const CYCLE: Duration = Duration::from_millis(20);

pub(crate) struct Motors<'a> {
    bus: &'a mut dyn MotorBus,
    wait: &'a mut dyn FnMut(Duration),
    pub infos: Vec<MotorInfo>,
    goals: Vec<f64>,
}

impl<'a> Motors<'a> {
    /// Finds the motors of the model. Nothing moves.
    pub fn new(
        bus: &'a mut dyn MotorBus,
        wait: &'a mut dyn FnMut(Duration),
        model: &Mechanism,
    ) -> Result<Self, TouchError> {
        let found = bus.scan()?;
        let info = |actuator: &mechanism::Actuator| {
            let mut all = found.iter();
            let info = all.find(|info| info.id.0 == actuator.address.0 && info.reports_position);
            let name = || actuator.address.0.clone();
            let info = info.ok_or_else(|| TouchError::MotorUnknown(name()))?;
            // A contact shows as a lag of the position or as a load. A counted position never lags.
            if info.counts_position {
                return Err(TouchError::OnlyCounts(name()));
            }
            Ok(info.clone())
        };
        let infos = model.actuators.iter().map(info).collect::<Result<_, _>>()?;
        let mut motors = Self {
            bus,
            wait,
            infos,
            goals: vec![],
        };
        motors.goals = motors.read()?.positions;
        Ok(motors)
    }

    pub fn read(&mut self) -> Result<Sample, TouchError> {
        let mut positions = vec![];
        let mut loads = vec![];
        for info in &self.infos {
            let state = self.bus.read(&info.id)?;
            let lost = || TouchError::MotorUnknown(info.id.0.clone());
            positions.push(state.position.ok_or_else(lost)?);
            loads.extend(state.load);
        }
        // Loads count only when every motor gives one.
        loads.truncate(if loads.len() == positions.len() {
            loads.len()
        } else {
            0
        });
        Ok(Sample {
            goals: self.goals.clone(),
            positions,
            loads,
        })
    }

    /// Limits every motor.
    pub fn limit(&mut self, speed: f64, torque: f64) -> Result<(), TouchError> {
        for info in &self.infos {
            self.bus
                .set_caps(&info.id, speed.min(info.max_speed), torque)?;
        }
        Ok(())
    }

    /// Sets a goal for each motor, waits one cycle and returns what the motors report.
    pub fn follow(&mut self, goals: Vec<f64>) -> Result<Sample, TouchError> {
        for (info, goal) in self.infos.iter().zip(&goals) {
            self.bus.set_goal(&info.id, *goal)?;
        }
        self.goals = goals;
        (self.wait)(CYCLE);
        self.read()
    }

    /// Holds every motor where it is, so that nothing pushes any more.
    pub fn stop(&mut self) -> Result<(), TouchError> {
        let here = self.read()?.positions;
        self.follow(here).map(|_| ())
    }

    pub fn id(&self, motor: usize) -> &MotorId {
        &self.infos[motor].id
    }
}
