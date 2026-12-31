//! Feetech STS bus servos, such as the STS3215 of the SO-101 arm.
//!
//! Sources:
//! - Registers and units: "ST3215 Memory Table", version 3.7,
//!   <https://files.waveshare.com/upload/2/27/ST3215%20memory%20register%20map-EN.xls>.
//! - The sign bits (bit 15 of position and speed, bit 10 of load) are not in that table. They are in
//!   the library of the maker, `SMS_STS.cpp`,
//!   <https://files.waveshare.com/wiki/Bus-Servo-Adapter-(A)/SCSTServoLibrary.zip>.
//! - Model numbers of the family: `tables.py` of LeRobot 0.4.0 (Apache-2.0),
//!   <https://github.com/huggingface/lerobot/blob/v0.4.0/src/lerobot/motors/feetech/tables.py>.
//!
//! The SCS series of the same maker is refused. Its table
//! (<https://files.waveshare.com/upload/5/5c/SCS_Series_Memory_Table_Analysis.xls>) has a torque
//! limit only in permanent memory, and the address of the STS torque limit is there the lock of the
//! permanent memory.

mod frame;

use crate::{
    link::{Link, LinkError, answer_time, receive_until},
    protocol::{Answer, Caps, Facts, Protocol, Reading},
};
use frame::{BROADCAST, PING, READ, Reply, SYNC_READ, SYNC_WRITE, instruction, replies};
use std::{f64::consts::TAU, time::Duration};

/// Every speed that the motors can be set to, the usual one first.
const BAUDS: [u32; 8] = [
    1_000_000, 500_000, 250_000, 128_000, 115_200, 76_800, 57_600, 38_400,
];
/// Turning angle of one step, in radians.
const STEP: f64 = TAU / 4096.0;
/// First byte of the model number of the STS series.
const STS: u8 = 9;
/// Highest speed in steps per second.
const TOP_SPEED: f64 = 3400.0;
/// Highest goal in steps of a motor that can turn more than once.
const FARTHEST: f64 = 30_719.0;
/// Bit of the setting "phase" that makes the position count the turns.
const COUNTS_TURNS: u8 = 1 << 4;
/// Acceleration in units of 100 steps per second squared: about 8 radians per second squared. A
/// value of 0 would mean no limit.
const ACCELERATION: u8 = 50;
/// The errors that make a motor weak or blind: sensor, temperature, current and overload. The other
/// two are the voltage, which many adapters leave a little outside the set window, and the angle.
const FAULTS: [(u8, &str); 4] = [
    (1 << 1, "its position sensor fails"),
    (1 << 2, "it is too hot"),
    (1 << 3, "it takes too much current"),
    (1 << 5, "it is overloaded"),
];

// Register addresses. All values are little-endian.
/// Start of the permanent memory. It is only read.
const SETTINGS: u8 = 0;
const SETTINGS_LENGTH: usize = 40;
const TORQUE_SWITCH: u8 = 40;
/// Acceleration, goal position (2), time (2), speed (2) and torque limit (2).
const MOTION: u8 = 41;
const GOAL: u8 = 42;
/// Position (2), speed (2), load (2), voltage and temperature.
const STATE: u8 = 56;
const STATE_LENGTH: usize = 8;

/// The motors on one line.
pub struct Feetech {
    link: Box<dyn Link>,
    ids: Vec<u8>,
    facts: Vec<Facts>,
    /// Whether all motors answer one common request. Some firmware does not know it.
    groups: bool,
}

/// Looks for Feetech motors with requests that only read. Returns `None` when there are none, and a
/// reason for the user when there are some that cannot be used.
pub fn find(link: &mut Box<dyn Link>) -> Result<Option<Found>, String> {
    for baud in BAUDS {
        if link.set_baud(baud).is_err() {
            continue;
        }
        let gone = |error: LinkError| error.0;
        if !is_anyone_there(link.as_mut()).map_err(gone)? {
            continue;
        }
        let ids = list(link.as_mut()).map_err(gone)?;
        if !ids.is_empty() {
            let mut facts = vec![];
            for (id, settings) in &ids {
                facts.push(read_settings(*id, settings)?);
            }
            let ids = ids.into_iter().map(|(id, _)| id).collect();
            return Ok(Some(Found { ids, facts }));
        }
    }
    Ok(None)
}

/// What `find` found.
pub struct Found {
    ids: Vec<u8>,
    facts: Vec<Facts>,
}

impl Found {
    pub fn open(self, link: Box<dyn Link>) -> Result<Feetech, String> {
        let mut motors = Feetech {
            link,
            ids: self.ids,
            facts: self.facts,
            groups: true,
        };
        let all: Vec<usize> = (0..motors.ids.len()).collect();
        let answers = motors.read(&all).map_err(|error| error.0)?;
        motors.groups = !answers.contains(&Answer::Missing);
        Ok(motors)
    }
}

/// Whether something answers at this speed. The answers of several motors damage each other, so any
/// byte that is not the echo of the request counts.
fn is_anyone_there(link: &mut dyn Link) -> Result<bool, LinkError> {
    let request = instruction(BROADCAST, PING, &[]);
    link.discard()?;
    link.send(&request)?;
    let wait = answer_time(link, 2 * request.len());
    let heard = receive_until(link, wait, |inbox| {
        let rest = inbox.strip_prefix(&request[..]).unwrap_or(inbox);
        (!rest.is_empty() && !request.starts_with(rest)).then_some(())
    })?;
    Ok(heard.is_some())
}

/// Returns the id and the settings of each motor.
fn list(link: &mut dyn Link) -> Result<Vec<(u8, Vec<u8>)>, LinkError> {
    // The motors that follow the first one need no more than a few times as long as it did. The
    // full wait for each of the 254 ids would take 5 seconds.
    const SHORTEST: Duration = Duration::from_millis(5);
    let mut wait = None;
    let mut found = vec![];
    for id in 0..BROADCAST {
        let began = link.now();
        if let Some(reply) = read(link, id, SETTINGS, SETTINGS_LENGTH, wait)? {
            wait.get_or_insert(((link.now() - began) * 3).max(SHORTEST));
            found.push((id, reply.data));
        }
    }
    Ok(found)
}

/// Reads registers of one motor. `length` must not be 2 (see `replies`).
fn read(
    link: &mut dyn Link,
    id: u8,
    address: u8,
    length: usize,
    wait: Option<Duration>,
) -> Result<Option<Reply>, LinkError> {
    debug_assert_ne!(length, 2);
    let request = instruction(id, READ, &[address, length as u8]);
    link.discard()?;
    link.send(&request)?;
    let wait = wait.unwrap_or(answer_time(link, 2 * request.len() + length + 6));
    receive_until(link, wait, |inbox| {
        replies(inbox, length).into_iter().find(|r| r.id == id)
    })
}

/// Checks the settings of one motor and turns them into facts. The reason of a failure is for the
/// user, because the program never changes permanent settings.
fn read_settings(id: u8, settings: &[u8]) -> Result<Facts, String> {
    let model = (settings[3], settings[4]);
    if model.0 != STS {
        return Err(format!(
            "motor {id} is a Feetech servo of model {}.{}, and only the STS series is supported",
            model.0, model.1
        ));
    }
    if settings[33] != 0 {
        return Err(format!(
            "motor {id} is not in position mode; set its operation mode (address 33) to 0 with the \
             tool of the maker"
        ));
    }
    if settings[30] != 1 {
        return Err(format!(
            "motor {id} has an angle resolution (address 30) other than 1, which is not supported"
        ));
    }
    let limits = [9, 11].map(|at| signed(word(settings, at), 15));
    let range = match limits {
        [0.0, 0.0] if settings[18] & COUNTS_TURNS == 0 => {
            return Err(format!(
                "motor {id} can turn more than once, but its position starts again after each turn; \
                 set bit 4 of its phase (address 18), or an angle range (addresses 9 and 11), with \
                 the tool of the maker"
            ));
        }
        [0.0, 0.0] => [-FARTHEST, FARTHEST],
        [low, high] if low < high => [low, high],
        _ => return Err(format!("motor {id} has an empty angle range")),
    };
    Ok(Facts {
        address: id.to_string(),
        model: match model.1 {
            3 => "Feetech STS3215".into(),
            11 => "Feetech STS3250".into(),
            other => format!("Feetech STS, model {STS}.{other}"),
        },
        range: range.map(|end| end * STEP),
        max_speed: TOP_SPEED * STEP,
        slowest_cap: STEP,
        counts_position: false,
        reports_load: true,
        // Turns are not counted while the power is off.
        keeps_zero: limits != [0.0, 0.0],
    })
}

impl Feetech {
    /// Writes registers of some motors with one message. Nothing answers it.
    fn write(&mut self, address: u8, data: &[(usize, Vec<u8>)]) -> Result<(), LinkError> {
        let mut parameters = vec![address, data[0].1.len() as u8];
        for (motor, bytes) in data {
            parameters.push(self.ids[*motor]);
            parameters.extend(bytes);
        }
        self.link
            .send(&instruction(BROADCAST, SYNC_WRITE, &parameters))
    }

    /// Writes registers of one motor and reads them again. A motor can be set to not answer a
    /// write, so this is the only confirmation that always works.
    fn write_checked(
        &mut self,
        motor: usize,
        address: u8,
        data: Vec<u8>,
    ) -> Result<bool, LinkError> {
        self.write(address, &[(motor, data.clone())])?;
        let id = self.ids[motor];
        let reply = read(self.link.as_mut(), id, address, data.len(), None)?;
        Ok(reply.is_some_and(|reply| reply.data == data))
    }

    /// Asks all given motors with one message.
    fn read_group(&mut self, motors: &[usize]) -> Result<Vec<Reply>, LinkError> {
        let ids: Vec<u8> = motors.iter().map(|&motor| self.ids[motor]).collect();
        let mut parameters = vec![STATE, STATE_LENGTH as u8];
        parameters.extend(&ids);
        let request = instruction(BROADCAST, SYNC_READ, &parameters);
        self.link.discard()?;
        self.link.send(&request)?;
        let bytes = 2 * request.len() + ids.len() * (STATE_LENGTH + 6);
        let wait = answer_time(self.link.as_ref(), bytes);
        let mut found = vec![];
        receive_until(self.link.as_mut(), wait, |inbox| {
            found = replies(inbox, STATE_LENGTH);
            let all = ids.iter().all(|id| found.iter().any(|r| r.id == *id));
            all.then_some(())
        })?;
        Ok(found)
    }
}

impl Protocol for Feetech {
    fn facts(&self) -> &[Facts] {
        &self.facts
    }

    fn now(&self) -> Duration {
        self.link.now()
    }

    fn read(&mut self, motors: &[usize]) -> Result<Vec<Answer>, LinkError> {
        let mut found = vec![];
        if self.groups && motors.len() > 1 {
            found = self.read_group(motors)?;
        } else {
            for &motor in motors {
                let id = self.ids[motor];
                found.extend(read(self.link.as_mut(), id, STATE, STATE_LENGTH, None)?);
            }
        }
        let time = self.link.now();
        let answers = motors.iter().map(|&motor| {
            let reply = found.iter().find(|reply| reply.id == self.ids[motor]);
            reply.map_or(Answer::Missing, |reply| state(reply, time))
        });
        Ok(answers.collect())
    }

    fn send_goals(&mut self, goals: &[(usize, f64)]) -> Result<(), LinkError> {
        let data: Vec<_> = goals
            .iter()
            .map(|&(motor, goal)| (motor, steps(goal).to_vec()))
            .collect();
        self.write(GOAL, &data)
    }

    fn set_caps(&mut self, motor: usize, caps: Caps) -> Result<bool, LinkError> {
        // A speed of 0 would mean no limit.
        let speed = (caps.speed / STEP).floor().clamp(1.0, TOP_SPEED) as u16;
        let torque = (caps.torque * 1000.0).floor() as u16;
        let mut data = vec![ACCELERATION];
        data.extend(steps(caps.goal));
        data.extend([0, 0]);
        data.extend(speed.to_le_bytes());
        data.extend(torque.to_le_bytes());
        self.write_checked(motor, MOTION, data)
    }

    fn set_torque(&mut self, motor: usize, on: bool) -> Result<bool, LinkError> {
        self.write_checked(motor, TORQUE_SWITCH, vec![on.into()])
    }

    fn torque(&mut self, motor: usize) -> Result<Option<bool>, LinkError> {
        let id = self.ids[motor];
        let reply = read(self.link.as_mut(), id, TORQUE_SWITCH, 1, None)?;
        Ok(reply.map(|reply| reply.data[0] == 1))
    }
}

/// Turns the reply to a request for the state into a reading.
fn state(reply: &Reply, time: Duration) -> Answer {
    if let Some((_, reason)) = FAULTS.iter().find(|(bit, _)| reply.error & bit != 0) {
        return Answer::Fault((*reason).into());
    }
    let data = &reply.data;
    Answer::Good(Reading {
        time,
        position: signed(word(data, 0), 15) * STEP,
        velocity: Some(signed(word(data, 2), 15) * STEP),
        // The share of the full voltage that drives the motor, in thousandths.
        load: Some(signed(word(data, 4), 10) / 1000.0),
        temperature_celsius: Some(f64::from(data[7])),
        power_watts: None,
    })
}

fn word(bytes: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([bytes[at], bytes[at + 1]])
}

/// Reads a number whose bit `sign` says that it is negative.
fn signed(raw: u16, sign: u16) -> f64 {
    let size = f64::from(raw & ((1 << sign) - 1));
    if raw >> sign & 1 == 1 { -size } else { size }
}

/// Turns a position in radians into the bytes of the goal register.
fn steps(position: f64) -> [u8; 2] {
    let steps = (position / STEP).round().clamp(-FARTHEST, FARTHEST);
    let sign = if steps < 0.0 { 1 << 15 } else { 0 };
    (steps.abs() as u16 | sign).to_le_bytes()
}

#[cfg(test)]
mod tests;
