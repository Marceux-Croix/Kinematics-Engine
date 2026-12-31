//! The motor drives of a machine as a motor bus: the motors of one drive answer as one
//! motor, so a search that turns one motor turns them all together. A motor in no
//! drive is not on this bus, so nothing can move it.

use device::{DeviceError, MotorBus, MotorId, MotorInfo, MotorState};
use mechanism::{Mechanism, MotorAddress, MotorDrives};

/// One drive as a motor. Its position is that of its first motor.
struct Joined {
    info: MotorInfo,
    members: Vec<Member>,
}

/// One real motor of a drive.
struct Member {
    /// Number of the motor in the list of the real motors.
    index: usize,
    /// The real motor.
    id: MotorId,
    /// Its position at the start.
    start: f64,
    /// Movement for each unit of movement of the first motor.
    way: f64,
}

impl Member {
    /// Where this motor belongs when the first motor of its drive is at `position`.
    fn at(&self, first_start: f64, position: f64) -> f64 {
        self.start + self.way * (position - first_start)
    }
}

/// Which real motors make up each motor of a joined bus.
pub struct Joining {
    joined: Vec<Joined>,
    /// Positions of all real motors at the start.
    start: Vec<f64>,
}

impl Joining {
    /// Groups the motors by the drives of the model. `start` has the position of every real
    /// motor.
    pub fn new(model: &Mechanism, motors: &[MotorInfo], start: &[f64]) -> Self {
        let drives = MotorDrives::of(model);
        let number = |name: &MotorAddress| motors.iter().position(|m| m.id.0 == name.0);
        let mut joined: Vec<Joined> = drives
            .all()
            .iter()
            .filter_map(|drive| {
                let mut members: Vec<(usize, f64)> = drive
                    .motors
                    .iter()
                    .map(|(name, way)| Some((number(name)?, *way)))
                    .collect::<Option<_>>()?;
                members.sort_by_key(|member| member.0);
                let first = members[0].1;
                let members: Vec<Member> = members
                    .into_iter()
                    .map(|(index, way)| Member {
                        index,
                        id: motors[index].id.clone(),
                        start: start[index],
                        way: way / first,
                    })
                    .collect();
                Some(Joined {
                    info: joint_info(motors, &members),
                    members,
                })
            })
            .collect();
        joined.sort_by_key(|drive| drive.members[0].index);
        Self {
            joined,
            start: start.to_vec(),
        }
    }

    /// The motors of this bus.
    pub fn motors(&self) -> Vec<MotorInfo> {
        self.joined.iter().map(|drive| drive.info.clone()).collect()
    }

    /// Start positions of the motors of this bus.
    pub fn start(&self) -> Vec<f64> {
        let first = self.joined.iter().map(|drive| drive.members[0].start);
        first.collect()
    }

    /// Positions of the real motors, when the motors of this bus are at `positions`.
    /// A motor in no drive stays at its start.
    pub fn real(&self, positions: &[f64]) -> Vec<f64> {
        let mut real = self.start.clone();
        for (drive, &position) in self.joined.iter().zip(positions) {
            let first = drive.members[0].start;
            for member in &drive.members {
                real[member.index] = member.at(first, position);
            }
        }
        real
    }

    /// A `MotorBus` of the joined motors on top of the real one.
    pub fn over<'a>(&'a self, bus: &'a mut dyn MotorBus) -> DriveBus<'a> {
        DriveBus { bus, joining: self }
    }

    /// The drive with this motor id.
    fn drive(&self, id: &MotorId) -> Result<&Joined, DeviceError> {
        let found = self.joined.iter().find(|drive| drive.info.id == *id);
        found.ok_or_else(|| DeviceError::Lost(format!("there is no motor {id}")))
    }
}

/// What the motors can do together: where each of them may go, and the slowest.
fn joint_info(motors: &[MotorInfo], members: &[Member]) -> MotorInfo {
    let first = &motors[members[0].index];
    let mut info = first.clone();
    for member in members {
        let motor = &motors[member.index];
        let ends = motor
            .range
            .map(|end| members[0].start + (end - member.start) / member.way);
        info.range[0] = info.range[0].max(ends[0].min(ends[1]));
        info.range[1] = info.range[1].min(ends[0].max(ends[1]));
        info.max_speed = info.max_speed.min(motor.max_speed / member.way.abs());
        info.reports_position &= motor.reports_position;
        info.counts_position |= motor.counts_position;
        info.reports_load &= motor.reports_load;
    }
    info
}

/// A `MotorBus` on which one motor moves all real motors of a drive.
pub struct DriveBus<'a> {
    bus: &'a mut dyn MotorBus,
    joining: &'a Joining,
}

impl MotorBus for DriveBus<'_> {
    fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
        Ok(self.joining.motors())
    }

    /// The position is the mean of what the motors say, and the load the largest.
    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
        let drive = self.joining.drive(id)?;
        let first = &drive.members[0];
        let mut state = self.bus.read(&first.id)?;
        let mut positions = vec![state.position];
        for member in &drive.members[1..] {
            let other = self.bus.read(&member.id)?;
            let position = other.position;
            positions.push(position.map(|p| first.start + (p - member.start) / member.way));
            state.load = match (state.load, other.load) {
                (Some(a), Some(b)) if b.abs() > a.abs() => Some(b),
                (a, b) => a.or(b),
            };
        }
        let count = positions.len() as f64;
        let all: Option<Vec<f64>> = positions.into_iter().collect();
        state.position = all.map(|all| all.iter().sum::<f64>() / count);
        Ok(state)
    }

    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError> {
        let drive = self.joining.drive(id)?;
        let first = drive.members[0].start;
        for (number, member) in drive.members.iter().enumerate() {
            let goal = if number == 0 {
                position
            } else {
                member.at(first, position)
            };
            self.bus.set_goal(&member.id, goal)?;
        }
        Ok(())
    }

    fn set_caps(&mut self, id: &MotorId, speed: f64, torque: f64) -> Result<(), DeviceError> {
        for member in &self.joining.drive(id)?.members {
            self.bus
                .set_caps(&member.id, speed * member.way.abs(), torque)?;
        }
        Ok(())
    }

    fn set_torque(&mut self, id: &MotorId, on: bool) -> Result<(), DeviceError> {
        for member in &self.joining.drive(id)?.members {
            self.bus.set_torque(&member.id, on)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
