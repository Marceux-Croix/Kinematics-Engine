//! Dynamixel servos of the X series, with protocol 2.0, such as those of the LEAP hand.
//!
//! Source: ROBOTIS e-Manual, the control table page of each model below
//! <https://emanual.robotis.com/docs/en/dxl/x/>, for example `xl330-m288` and `xm430-w350`. The
//! addresses and units used here are the same on all of these pages. Other models are refused.
//!
//! The bus watchdog (address 98) is not used. The manual says that it stops the motor, but not that
//! the motor goes on holding, and after it has acted the profile velocity is 0, which means no limit.
//!
//! The torque cap is the goal PWM (the share of the full voltage), and in the current-based
//! position mode the goal current. Both lie in memory that a restart clears.

mod frame;

#[cfg(any(test, feature = "doubles"))]
pub use frame::crc;

use crate::{
    link::{Link, LinkError, answer_time, receive_until},
    protocol::{Answer, Caps, FREE_TURNS, Facts, Protocol, Reading},
};
use frame::{BROADCAST, PING, READ, SYNC_READ, SYNC_WRITE, Status, instruction, statuses};
use std::{f64::consts::TAU, time::Duration};

/// Every speed that the motors can be set to: that of a new motor and the common choices first.
const BAUDS: [u32; 7] = [
    57_600, 1_000_000, 4_000_000, 115_200, 2_000_000, 3_000_000, 9_600,
];
/// Turning angle of one position unit, in radians.
const STEP: f64 = TAU / 4096.0;
/// One velocity unit, 0.229 turns per minute, in radians per second.
const SPEED: f64 = 0.229 * TAU / 60.0;
/// The goal PWM that gives the full voltage.
const FULL_PWM: f64 = 885.0;
/// Acceleration in units of 214.577 turns per minute squared: about 7.5 radians per second squared.
/// A value of 0 would mean no limit.
const ACCELERATION: u32 = 20;
/// Each id waits longer before it answers a common ping. ROBOTIS allows 3 ms for each id in its
/// software, <https://github.com/ROBOTIS-GIT/DynamixelSDK>, `broadcastPing`.
const PING_ALL: Duration = Duration::from_millis(3 * 253 + 20);
/// Enough for the ids up to about 25.
const PING_FIRST: Duration = Duration::from_millis(100);

/// Model number, name, and the highest current limit, in the unit of the present current. A model
/// with 0 there cannot measure its current and reports its load in thousandths.
const MODELS: [(u16, &str, u16); 31] = [
    (1190, "XL330-M077", 1750),
    (1200, "XL330-M288", 1750),
    (1230, "XC330-M181", 2352),
    (1240, "XC330-M288", 2352),
    (1210, "XC330-T181", 910),
    (1220, "XC330-T288", 910),
    (1060, "XL430-W250", 0),
    (1090, "2XL430-W250", 0),
    (1070, "XC430-150", 0),
    (1080, "XC430-240", 0),
    (1160, "2XC430-W250", 0),
    (1710, "XM335-T323", 910),
    (1030, "XM430-W210", 1193),
    (1020, "XM430-W350", 1193),
    (1130, "XM540-W150", 2047),
    (1120, "XM540-W270", 2047),
    (1010, "XH430-W210", 648),
    (1000, "XH430-W350", 648),
    (1050, "XH430-V210", 689),
    (1040, "XH430-V350", 689),
    (1110, "XH540-W150", 2047),
    (1100, "XH540-W270", 2047),
    (1150, "XH540-V150", 1188),
    (1140, "XH540-V270", 1188),
    (1011, "XD430-T210", 648),
    (1001, "XD430-T350", 648),
    (1111, "XD540-T150", 2047),
    (1101, "XD540-T270", 2047),
    (1270, "XW430", 648),
    (1180, "XW540-T140", 2047),
    (1170, "XW540-T260", 2047),
];

// Register addresses. All values are little-endian. Those below 64 are permanent memory and are
// only read.
const MODEL: u16 = 0;
/// Drive mode, operating mode and second id, one byte each.
const MODES: u16 = 10;
const PWM_LIMIT: u16 = 36;
const CURRENT_LIMIT: u16 = 38;
const VELOCITY_LIMIT: u16 = 44;
/// Highest and lowest position (4 each).
const POSITION_LIMITS: u16 = 48;
const TORQUE_SWITCH: u16 = 64;
const GOAL_PWM: u16 = 100;
const GOAL_CURRENT: u16 = 102;
/// Profile acceleration, profile velocity and goal position (4 each).
const MOTION: u16 = 108;
const GOAL: u16 = 116;
/// From the present current or load (2), velocity (4) and position (4) to the temperature.
const STATE: u16 = 126;
const STATE_LENGTH: u16 = 21;

/// Highest second id that a motor obeys. A higher value means that it has none.
const LAST_ID: u8 = 252;
/// An answer that comes later than this never comes. The answers carry no word on what was asked, so
/// a late one could be taken for that to the next request.
const TOO_LATE: Duration = Duration::from_millis(100);

/// Bit of the drive mode that turns the profile velocity into a time.
const TIME_PROFILE: u8 = 1 << 2;
/// Bit of the drive mode that lets each new goal turn the torque on.
const TORQUE_BY_GOAL: u8 = 1 << 3;

/// The motors on one line.
pub struct Dynamixel {
    link: Box<dyn Link>,
    servos: Vec<Servo>,
    facts: Vec<Facts>,
}

/// What the program must know about one motor to talk to it.
struct Servo {
    id: u8,
    /// Address and full value of the register that limits the torque, and the most that it takes.
    torque: (u16, f64, f64),
    /// Highest profile velocity.
    top_speed: f64,
    /// The present load that counts as the rated torque.
    full_load: f64,
}

/// What `find` found.
pub struct Found {
    servos: Vec<Servo>,
    facts: Vec<Facts>,
}

impl Found {
    pub fn open(self, link: Box<dyn Link>) -> Dynamixel {
        Dynamixel {
            link,
            servos: self.servos,
            facts: self.facts,
        }
    }
}

/// Looks for Dynamixel motors with requests that only read. Returns `None` when there are none, and
/// a reason for the user when there are some that cannot be used.
pub fn find(link: &mut Box<dyn Link>) -> Result<Option<Found>, String> {
    let gone = |error: LinkError| error.0;
    for wait in [PING_FIRST, PING_ALL] {
        for baud in BAUDS {
            if link.set_baud(baud).is_err() {
                continue;
            }
            if ping(link.as_mut(), wait).map_err(gone)?.is_empty() {
                continue;
            }
            // The answers to one ping can damage each other, so a second one is compared.
            let mut ids = ping(link.as_mut(), PING_ALL).map_err(gone)?;
            ids.extend(ping(link.as_mut(), PING_ALL).map_err(gone)?);
            ids.sort();
            ids.dedup();
            let mut found = Found {
                servos: vec![],
                facts: vec![],
            };
            for id in ids {
                let (servo, facts) = read_settings(link.as_mut(), id)?;
                found.servos.push(servo);
                found.facts.push(facts);
            }
            return Ok(Some(found));
        }
    }
    Ok(None)
}

/// Asks who is there and listens for `wait`. Returns the ids that answered.
fn ping(link: &mut dyn Link, wait: Duration) -> Result<Vec<u8>, LinkError> {
    link.discard()?;
    link.send(&instruction(BROADCAST, PING, &[]))?;
    let mut ids = vec![];
    receive_until(link, wait, |inbox| {
        ids = statuses(inbox)
            .into_iter()
            .map(|status| status.id)
            .collect();
        None::<()>
    })?;
    Ok(ids)
}

/// Reads registers of one motor. `None` when no whole answer came.
fn read(
    link: &mut dyn Link,
    id: u8,
    address: u16,
    length: u16,
) -> Result<Option<Status>, LinkError> {
    let mut parameters = address.to_le_bytes().to_vec();
    parameters.extend(length.to_le_bytes());
    let request = instruction(id, READ, &parameters);
    link.discard()?;
    link.send(&request)?;
    let wait = answer_time(link, 2 * request.len() + usize::from(length) + 11);
    receive_until(link, wait, |inbox| {
        let mut found = statuses(inbox).into_iter();
        found.find(|s| s.id == id && s.error == 0 && s.data.len() == usize::from(length))
    })
}

/// Reads the settings of one motor and turns them into facts. The reason of a failure is for the
/// user, because the program never changes permanent settings.
fn read_settings(link: &mut dyn Link, id: u8) -> Result<(Servo, Facts), String> {
    let mut get = |address, length| -> Result<Vec<u8>, String> {
        for _ in 0..3 {
            let status = read(link, id, address, length).map_err(|error| error.0)?;
            if let Some(status) = status {
                return Ok(status.data);
            }
            receive_until(link, TOO_LATE, |_| None::<()>).map_err(|error| error.0)?;
        }
        Err(format!("motor {id} does not say how it is set up"))
    };
    let number = half(&get(MODEL, 2)?, 0);
    let known = MODELS.iter().find(|model| model.0 == number);
    let &(_, name, full_current) = known
        .ok_or_else(|| format!("motor {id} is a Dynamixel of the unknown model number {number}"))?;
    let modes = get(MODES, 3)?;
    if modes[0] & TIME_PROFILE != 0 {
        return Err(format!(
            "motor {id} takes times and not speeds; clear bit 2 of its drive mode (address 10) \
             with the tool of the maker"
        ));
    }
    if modes[0] & TORQUE_BY_GOAL != 0 {
        // After a dip of its power, the next goal would start it without any cap.
        return Err(format!(
            "motor {id} turns its torque on by itself when it gets a goal; clear bit 3 of its drive \
             mode (address 10) with the tool of the maker"
        ));
    }
    if modes[2] <= LAST_ID {
        return Err(format!(
            "motor {id} also obeys the second id {}, so it could copy another motor; set its \
             secondary id (address 12) to 255 with the tool of the maker",
            modes[2]
        ));
    }
    let limits = get(POSITION_LIMITS, 8)?;
    let turns = [-FREE_TURNS * TAU, FREE_TURNS * TAU];
    let single = [whole(&limits, 4), whole(&limits, 0)].map(|end| f64::from(end) * STEP);
    let (range, by_current) = match modes[1] {
        3 => (single, false),
        4 => (turns, false),
        5 => (turns, true),
        other => {
            return Err(format!(
                "motor {id} is in operating mode {other}, which does not go to positions; set its \
                 operating mode (address 11) to 3, 4 or 5 with the tool of the maker"
            ));
        }
    };
    if range[0] >= range[1] {
        return Err(format!("motor {id} has an empty position range"));
    }
    let torque = if by_current {
        let most = half(&get(CURRENT_LIMIT, 2)?, 0);
        (GOAL_CURRENT, f64::from(full_current), f64::from(most))
    } else {
        let most = half(&get(PWM_LIMIT, 2)?, 0);
        (GOAL_PWM, FULL_PWM, f64::from(most))
    };
    let top_speed = f64::from(whole(&get(VELOCITY_LIMIT, 4)?, 0)).max(1.0);
    let servo = Servo {
        id,
        torque,
        top_speed,
        full_load: match full_current {
            0 => 1000.0,
            current => f64::from(current),
        },
    };
    let facts = Facts {
        address: id.to_string(),
        model: format!("Dynamixel {name}"),
        range,
        max_speed: top_speed * SPEED,
        // The pages of the smaller models say that the profile velocity does nothing in the
        // current-based mode.
        slowest_cap: if by_current { f64::INFINITY } else { SPEED },
        counts_position: false,
        reports_load: true,
        keeps_zero: modes[1] == 3,
    };
    Ok((servo, facts))
}

impl Dynamixel {
    /// Writes registers of some motors with one message. Nothing answers it.
    fn write(&mut self, address: u16, data: &[(usize, Vec<u8>)]) -> Result<(), LinkError> {
        let mut parameters = address.to_le_bytes().to_vec();
        parameters.extend((data[0].1.len() as u16).to_le_bytes());
        for (motor, bytes) in data {
            parameters.push(self.servos[*motor].id);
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
        address: u16,
        data: Vec<u8>,
    ) -> Result<bool, LinkError> {
        self.write(address, &[(motor, data.clone())])?;
        let id = self.servos[motor].id;
        let status = read(self.link.as_mut(), id, address, data.len() as u16)?;
        Ok(status.is_some_and(|status| status.data == data))
    }
}

impl Protocol for Dynamixel {
    fn facts(&self) -> &[Facts] {
        &self.facts
    }

    fn now(&self) -> Duration {
        self.link.now()
    }

    fn read(&mut self, motors: &[usize]) -> Result<Vec<Answer>, LinkError> {
        let ids: Vec<u8> = motors.iter().map(|&motor| self.servos[motor].id).collect();
        let mut parameters = STATE.to_le_bytes().to_vec();
        parameters.extend(STATE_LENGTH.to_le_bytes());
        parameters.extend(&ids);
        let request = instruction(BROADCAST, SYNC_READ, &parameters);
        self.link.discard()?;
        self.link.send(&request)?;
        let bytes = 2 * request.len() + ids.len() * (usize::from(STATE_LENGTH) + 11);
        let wait = answer_time(self.link.as_ref(), bytes);
        let mut found = vec![];
        receive_until(self.link.as_mut(), wait, |inbox| {
            found = statuses(inbox);
            found.retain(|s| s.error == 0 && s.data.len() == usize::from(STATE_LENGTH));
            let all = ids.iter().all(|id| found.iter().any(|s| s.id == *id));
            all.then_some(())
        })?;
        let time = self.link.now();
        let answers = motors.iter().map(|&motor| {
            let servo = &self.servos[motor];
            let status = found.iter().find(|status| status.id == servo.id);
            status.map_or(Answer::Missing, |status| state(status, servo, time))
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
        let servo = &self.servos[motor];
        let (address, full, most) = servo.torque;
        let torque = (caps.torque * full).floor().min(most) as u16;
        // A speed of 0 would mean no limit.
        let speed = (caps.speed / SPEED).floor().clamp(1.0, servo.top_speed) as u32;
        let mut motion = ACCELERATION.to_le_bytes().to_vec();
        motion.extend(speed.to_le_bytes());
        // A new speed counts only from the next goal on, so the goal goes with it.
        motion.extend(steps(caps.goal));
        Ok(
            self.write_checked(motor, address, torque.to_le_bytes().to_vec())?
                && self.write_checked(motor, MOTION, motion)?,
        )
    }

    fn set_torque(&mut self, motor: usize, on: bool) -> Result<bool, LinkError> {
        self.write_checked(motor, TORQUE_SWITCH, vec![on.into()])
    }

    fn torque(&mut self, motor: usize) -> Result<Option<bool>, LinkError> {
        let id = self.servos[motor].id;
        let status = read(self.link.as_mut(), id, TORQUE_SWITCH, 1)?;
        Ok(status.map(|status| status.data[0] == 1))
    }
}

/// Turns the answer to a request for the state into a reading.
fn state(status: &Status, servo: &Servo, time: Duration) -> Answer {
    if status.alert {
        return Answer::Fault(
            "it reports a hardware error (overload, heat, voltage or shock); switch its power off \
             and on"
                .into(),
        );
    }
    let data = &status.data;
    Answer::Good(Reading {
        time,
        position: f64::from(whole(data, 6)) * STEP,
        velocity: Some(f64::from(whole(data, 2)) * SPEED),
        load: Some(f64::from(half(data, 0) as i16) / servo.full_load),
        temperature_celsius: Some(f64::from(data[20])),
        power_watts: None,
    })
}

fn half(bytes: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([bytes[at], bytes[at + 1]])
}

fn whole(bytes: &[u8], at: usize) -> i32 {
    i32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]])
}

/// Turns a position in radians into the bytes of the goal register.
fn steps(position: f64) -> [u8; 4] {
    ((position / STEP).round() as i32).to_le_bytes()
}

#[cfg(test)]
mod tests;
