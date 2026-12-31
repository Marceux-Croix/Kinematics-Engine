//! Joins the motors of all ports into one `MotorBus`.

use crate::chain::Chain;
use device::{DeviceError, MotorBus, MotorId, MotorInfo, MotorState};
use std::thread;

/// Every motor on every port. Dropping it sends nothing, so the motors keep holding.
pub struct UsbMotorBus {
    chains: Vec<Chain>,
    motors: Vec<Address>,
}

/// Where one motor is found.
struct Address {
    info: MotorInfo,
    chain: usize,
    index: usize,
}

impl UsbMotorBus {
    /// Joins the ports, each given as (name, motors). The id of a motor is the name of its port and
    /// its address there, so motors with the same address on two ports are not confused.
    pub fn new(ports: Vec<(String, Chain)>) -> Self {
        let mut chains = vec![];
        let mut motors = vec![];
        for (port, opened) in ports {
            for (index, facts) in opened.facts().iter().enumerate() {
                motors.push(Address {
                    info: MotorInfo {
                        id: MotorId(format!("{port}/{}", facts.address)),
                        model: facts.model.clone(),
                        range: facts.range,
                        max_speed: facts.max_speed,
                        reports_position: true,
                        counts_position: facts.counts_position,
                        reports_load: facts.reports_load,
                    },
                    chain: chains.len(),
                    index,
                });
            }
            chains.push(opened);
        }
        Self { chains, motors }
    }

    /// Returns the port and the place there of a motor.
    fn find(&mut self, id: &MotorId) -> Result<(&mut Chain, usize), DeviceError> {
        let motor = self.motors.iter().find(|motor| motor.info.id == *id);
        let motor = motor.ok_or_else(|| DeviceError::UnknownMotor(id.0.clone()))?;
        Ok((&mut self.chains[motor.chain], motor.index))
    }

    /// Asks the motors of every port whose readings are old, all ports at the same time. The time
    /// for a cycle is then that of the slowest port and not the sum.
    fn refresh(&mut self) {
        let mut stale: Vec<_> = self.chains.iter_mut().filter(|c| c.is_stale()).collect();
        match &mut stale[..] {
            [] => {}
            [only] => only.refresh(),
            many => thread::scope(|scope| {
                for chain in many {
                    scope.spawn(|| chain.refresh());
                }
            }),
        }
    }
}

impl MotorBus for UsbMotorBus {
    fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
        Ok(self.motors.iter().map(|motor| motor.info.clone()).collect())
    }

    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
        self.find(id)?;
        self.refresh();
        let (chain, index) = self.find(id)?;
        let reading = chain.read(index)?;
        Ok(MotorState {
            id: id.clone(),
            time: reading.time,
            position: Some(reading.position),
            velocity: reading.velocity,
            load: reading.load,
            temperature_celsius: reading.temperature_celsius,
            power_watts: reading.power_watts,
        })
    }

    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError> {
        let (chain, index) = self.find(id)?;
        if !position.is_finite() {
            return Err(DeviceError::InvalidGoal(id.0.clone()));
        }
        chain.set_goal(index, position)
    }

    fn set_caps(&mut self, id: &MotorId, speed: f64, torque: f64) -> Result<(), DeviceError> {
        let (chain, index) = self.find(id)?;
        if !speed.is_finite() || !torque.is_finite() {
            return Err(DeviceError::InvalidGoal(id.0.clone()));
        }
        chain.set_caps(index, speed, torque)
    }

    fn halt(&mut self) {
        self.chains.iter_mut().for_each(Chain::halt);
    }

    fn set_torque(&mut self, id: &MotorId, on: bool) -> Result<(), DeviceError> {
        let (chain, index) = self.find(id)?;
        chain.set_torque(index, on)
    }
}

#[cfg(test)]
mod tests;
