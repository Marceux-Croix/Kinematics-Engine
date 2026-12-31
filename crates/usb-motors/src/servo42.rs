//! Closed-loop steppers MKS SERVO28D, 35D, 42D and 57D with the RS485 or UART board.
//!
//! Source: Makerbase, "MKS SERVO42/57D RS485 User Manual V1.0.9", sections 5.1, 5.2.3, 5.7.2, 9.1,
//! 9.2.2 and 11.4,
//! <https://github.com/makerbase-motor/MKS-SERVO57D/tree/master/User%20Manual/V1.0.9>. Firmware
//! 1.0.7 is the first that can change the current without writing it to permanent memory, so an older
//! one is refused. The bytes of the version number are taken to be its three parts; the manual does
//! not say so.
//!
//! The heartbeat protection (98H) is not used. It came with firmware 1.0.9, the manual does not say
//! whether the shaft still holds after it has acted, and it lists the command with the settings that
//! are saved.
//!
//! The protocol has no request to several motors, so the time for a cycle grows with their number.

mod frame;

use crate::{
    link::{Link, LinkError, answer_time, receive_until},
    protocol::{Answer, Caps, FREE_TURNS, Facts, Protocol, Reading},
};
use frame::{answer, request};
use std::{f64::consts::TAU, time::Duration};

/// Every speed that the motors can be set to, that of a new motor first.
const BAUDS: [u32; 7] = [38_400, 115_200, 256_000, 57_600, 19_200, 9_600, 25_000];
/// The addresses that the menu of the motor offers.
const ADDRESSES: std::ops::RangeInclusive<u8> = 1..=16;
/// Turning angle of one position unit, in radians.
const STEP: f64 = TAU / 16_384.0;
/// One turn per minute in radians per second.
const RPM: f64 = TAU / 60.0;
/// The first firmware that can be used.
const FIRMWARE: [u8; 3] = [1, 0, 7];
/// How fast the motor reaches its speed. It gains 1 turn per minute each (256 - this) * 50
/// microseconds, so this is about 13 radians per second squared.
const ACCELERATION: u8 = 100;

// Function codes.
const READ_POSITION: u8 = 0x31;
const READ_ENABLED: u8 = 0x3A;
const READ_VERSION: u8 = 0x40;
const READ_SETTINGS: u8 = 0x47;
const SET_CURRENT: u8 = 0x83;
const ENABLE: u8 = 0xF3;
const GO_TO: u8 = 0xF5;

/// The boards with a serial line: hardware number, name, and the current that the maker sets, in
/// milliamperes.
const BOARDS: [(u8, &str, u16); 4] = [
    (1, "MKS SERVO42D", 1600),
    (3, "MKS SERVO57D", 3200),
    (5, "MKS SERVO28D", 600),
    (7, "MKS SERVO35D", 800),
];

/// The motors on one line.
pub struct Servo42 {
    link: Box<dyn Link>,
    motors: Vec<Motor>,
    facts: Vec<Facts>,
    /// The motor whose torque is looked at next.
    next: usize,
}

struct Motor {
    address: u8,
    /// The current that counts as the rated torque, and the most that the owner allows, in
    /// milliamperes.
    current: [u16; 2],
    /// Speed in radians per second that the motor takes for "1 turn per minute".
    speed_unit: f64,
    /// Speed cap in radians per second.
    speed: f64,
    /// The last goal that the motor confirmed, in position units.
    sent: Option<i32>,
    on: bool,
    /// Whether it let its shaft go although its torque was turned on.
    released: bool,
}

/// What `find` found.
pub struct Found {
    motors: Vec<Motor>,
    facts: Vec<Facts>,
}

impl Found {
    pub fn open(self, link: Box<dyn Link>) -> Servo42 {
        Servo42 {
            link,
            motors: self.motors,
            facts: self.facts,
            next: 0,
        }
    }
}

/// Looks for these motors with requests that only read. Returns `None` when there are none, and a
/// reason for the user when there are some that cannot be used.
pub fn find(link: &mut Box<dyn Link>) -> Result<Option<Found>, String> {
    let gone = |error: LinkError| error.0;
    for baud in BAUDS {
        if link.set_baud(baud).is_err() {
            continue;
        }
        let mut found = Found {
            motors: vec![],
            facts: vec![],
        };
        for address in ADDRESSES {
            let link = link.as_mut();
            if ask(link, address, READ_POSITION, &[], 6)
                .map_err(gone)?
                .is_none()
            {
                continue;
            }
            let (motor, facts) = read_settings(link, address)?;
            found.motors.push(motor);
            found.facts.push(facts);
        }
        if !found.motors.is_empty() {
            return Ok(Some(found));
        }
    }
    Ok(None)
}

/// Sends one request and returns the data of its answer. `None` when no whole answer came.
fn ask(
    link: &mut dyn Link,
    address: u8,
    code: u8,
    data: &[u8],
    length: usize,
) -> Result<Option<Vec<u8>>, LinkError> {
    let request = request(address, code, data);
    link.discard()?;
    link.send(&request)?;
    let wait = answer_time(link, 2 * request.len() + length + 4);
    receive_until(link, wait, |inbox| answer(inbox, address, code, length))
}

/// Reads the settings of one motor and turns them into facts. The reason of a failure is for the
/// user, because the program never changes permanent settings.
fn read_settings(link: &mut dyn Link, address: u8) -> Result<(Motor, Facts), String> {
    let mut get = |code, length| -> Result<Option<Vec<u8>>, String> {
        for _ in 0..3 {
            let data = ask(link, address, code, &[], length).map_err(|error| error.0)?;
            if data.is_some() {
                return Ok(data);
            }
        }
        Ok(None)
    };
    let old = || {
        format!(
            "motor {address} is an MKS closed-loop stepper with firmware older than 1.0.7; update \
             the firmware"
        )
    };
    let version = get(READ_VERSION, 5)?.ok_or_else(old)?;
    if version[1..4] < FIRMWARE[..] {
        return Err(old());
    }
    let board = version[0] & 0x0F;
    let known = BOARDS.iter().find(|known| known.0 == board);
    let &(_, name, rated) = known
        .ok_or_else(|| format!("motor {address} is an MKS stepper of the unknown board {board}"))?;
    if version[0] >> 4 == 0 {
        return Err(format!(
            "motor {address} is not calibrated; take it off the machine and choose \"Cal\" in its \
             menu"
        ));
    }
    let settings = get(READ_SETTINGS, 34)?
        .ok_or_else(|| format!("motor {address} does not say how it is set up"))?;
    if !matches!(settings[0], 4 | 5) {
        return Err(format!(
            "motor {address} does not take goals over the serial line; choose \"SR_vFOC\" or \
             \"SR_CLOSE\" under \"Mode\" in its menu"
        ));
    }
    let allowed = u16::from_be_bytes([settings[1], settings[2]]);
    // The speed is right for these numbers of microsteps, and is off by the ratio to 16 for others.
    let speed_unit = match settings[4] {
        16 | 32 | 64 => RPM,
        0 => RPM / 16.0,
        other => RPM * 16.0 / f64::from(other),
    };
    let top_speed: f64 = if settings[0] == 5 { 3000.0 } else { 1500.0 };
    let motor = Motor {
        address,
        current: [rated, allowed],
        speed_unit,
        speed: speed_unit,
        sent: None,
        on: false,
        released: false,
    };
    let facts = Facts {
        address: address.to_string(),
        model: name.into(),
        range: [-FREE_TURNS * TAU, FREE_TURNS * TAU],
        max_speed: top_speed * RPM,
        slowest_cap: speed_unit,
        counts_position: false,
        reports_load: false,
        // The turns are counted from the place where the power came on.
        keeps_zero: false,
    };
    Ok((motor, facts))
}

impl Servo42 {
    fn ask(
        &mut self,
        motor: usize,
        code: u8,
        data: &[u8],
        length: usize,
    ) -> Result<Option<Vec<u8>>, LinkError> {
        let address = self.motors[motor].address;
        ask(self.link.as_mut(), address, code, data, length)
    }

    /// Sends a goal with the speed cap in use.
    fn go(&mut self, motor: usize, goal: i32) -> Result<bool, LinkError> {
        let state = &self.motors[motor];
        // A speed of 0 is the stop command.
        let speed = (state.speed / state.speed_unit).floor().clamp(1.0, 3000.0) as u16;
        let mut data = speed.to_be_bytes().to_vec();
        data.push(ACCELERATION);
        data.extend(goal.to_be_bytes());
        let taken = self.ask(motor, GO_TO, &data, 1)?;
        // 1 means started and 2 means arrived.
        let taken = taken.is_some_and(|status| matches!(status[0], 1 | 2));
        self.motors[motor].sent = taken.then_some(goal);
        Ok(taken)
    }
}

impl Protocol for Servo42 {
    fn facts(&self) -> &[Facts] {
        &self.facts
    }

    fn now(&self) -> Duration {
        self.link.now()
    }

    fn read(&mut self, motors: &[usize]) -> Result<Vec<Answer>, LinkError> {
        let mut answers = vec![];
        for &motor in motors {
            let data = self.ask(motor, READ_POSITION, &[], 6)?;
            answers.push(data.map_or(Answer::Missing, |data| {
                Answer::Good(Reading {
                    time: self.link.now(),
                    position: position(&data),
                    ..Reading::default()
                })
            }));
        }
        // The driver lets the shaft go when its stall protection acts, and does not say so. One
        // motor is checked each time, to keep the cycle short. What was seen counts until the next
        // check, because one bad reading alone does not stop the machine.
        self.next = (self.next + 1) % motors.len();
        let motor = motors[self.next];
        if self.motors[motor].on
            && let Some(on) = self.torque(motor)?
        {
            self.motors[motor].released = !on;
        }
        for (answer, &motor) in answers.iter_mut().zip(motors) {
            if self.motors[motor].released && matches!(answer, Answer::Good(_)) {
                *answer = Answer::Fault(
                    "it let its shaft go, because its stall protection acted or its power was off"
                        .into(),
                );
            }
        }
        Ok(answers)
    }

    fn send_goals(&mut self, goals: &[(usize, f64)]) -> Result<(), LinkError> {
        for &(motor, goal) in goals {
            let goal = (goal / STEP).round() as i32;
            // Each goal costs an answer, and a second one when the motor arrives.
            if self.motors[motor].sent != Some(goal) {
                self.go(motor, goal)?;
            }
        }
        Ok(())
    }

    fn set_caps(&mut self, motor: usize, caps: Caps) -> Result<bool, LinkError> {
        let state = &mut self.motors[motor];
        state.speed = caps.speed;
        let [rated, allowed] = state.current;
        let current = (caps.torque * f64::from(rated)).floor() as u16;
        let mut data = current.min(allowed).to_be_bytes().to_vec();
        // This last byte says that the value is not written to permanent memory.
        data.push(0);
        let taken = self.ask(motor, SET_CURRENT, &data, 1)?;
        // 2 means "set and not saved".
        if taken.is_none_or(|status| status[0] != 2) {
            return Ok(false);
        }
        if !self.motors[motor].on {
            return Ok(true);
        }
        self.go(motor, (caps.goal / STEP).round() as i32)
    }

    fn set_torque(&mut self, motor: usize, on: bool) -> Result<bool, LinkError> {
        let taken = self.ask(motor, ENABLE, &[on.into()], 1)?;
        let taken = taken.is_some_and(|status| status[0] == 1);
        if taken {
            self.motors[motor].on = on;
            self.motors[motor].released = false;
            self.motors[motor].sent = None;
        }
        Ok(taken)
    }

    fn torque(&mut self, motor: usize) -> Result<Option<bool>, LinkError> {
        let data = self.ask(motor, READ_ENABLED, &[], 1)?;
        Ok(data.map(|data| data[0] == 1))
    }
}

/// Turns the 6 bytes of a position into radians.
fn position(data: &[u8]) -> f64 {
    let mut whole = [if data[0] & 0x80 == 0 { 0 } else { 0xFF }; 8];
    whole[2..].copy_from_slice(data);
    i64::from_be_bytes(whole) as f64 * STEP
}

#[cfg(test)]
mod tests;
