//! The rules that keep the motors on one link safe, the same for every protocol.
//!
//! Each motor is `Off`, `Holding` or `Lost`. It becomes `Holding` only through `Chain::engage`,
//! which makes the present position its goal and sets low caps before the torque comes on. It
//! becomes `Lost` after `MISSES` refreshes without a good answer, and is engaged anew at the place
//! where it is when it answers again.

use crate::{
    link::LinkError,
    protocol::{Answer, Caps, Facts, Protocol, Reading},
};
use device::DeviceError;
use std::time::Duration;

/// The motors are asked again when the last answers are older than this, or than the time that the
/// last request took. It is shorter than a control cycle (20 ms), so each cycle gets new readings,
/// and one request serves the whole cycle.
const FRESH: Duration = Duration::from_millis(10);
/// Longest time that one request to all motors may take. The control cycle waits for it, and with
/// it a stop.
const SLOWEST: Duration = Duration::from_millis(40);
/// Refreshes in a row without a good answer that make a motor lost. After one, the last reading
/// still counts, because one damaged answer is normal on a long cable.
const MISSES: u32 = 2;
/// Time between two tries to reach a lost motor. Each try costs the wait for its answer.
const RETRY: Duration = Duration::from_millis(500);
/// Speed cap in radians per second and torque cap (fraction of rated torque) until the first call
/// of `set_caps`. The torque must carry a machine that already holds itself up.
const FIRST_CAPS: (f64, f64) = (0.2, 0.4);
/// A motor this far (radians) outside its range is held at the end of the range. That is about the
/// play of a hobby gear.
const OUTSIDE: f64 = 0.02;
/// The most that a motor may turn while its torque comes on, in radians.
const JUMP: f64 = 0.05;
/// How long after its torque came on a motor is watched, and how far (radians) it may then stand from
/// the place where it shall hold. At the first speed cap a motor that runs off gets that far in time,
/// and a machine that sinks a little into its gears does not.
const WATCH: Duration = Duration::from_secs(1);
const RUNS_OFF: f64 = 0.12;
/// A motor is never told to go farther than it gets in this time at its speed cap, and the goal goes
/// on with it in each cycle. When the program is killed or the cable is pulled, the motor comes to
/// rest after that way. It must be longer than some cycles and than the way to brake.
const RUN_ON: Duration = Duration::from_millis(200);
/// A motor that lags behind may get a goal this far (radians) ahead, when `RUN_ON` gives less. A
/// load pulls a motor away from its goal, and at a low speed cap it would never get there. Farther
/// would let a blocked motor rush when it comes free.
const LEAD: f64 = 0.1;
/// While a motor missed an answer, a goal this near (radians) to its place is still sent, because it
/// stops the motor.
const HERE: f64 = 0.02;
/// Time in one refresh for motors that must be checked after a missed answer. The others wait for
/// the next one.
const CHECKS: Duration = Duration::from_millis(8);
/// A motor with torque that was lost and stands farther than this (radians) from its last place has
/// counted its turns anew. The guard allows no goal farther away.
const SAME_COUNT: f64 = 0.7;
/// Longest time that one small step may stand for.
const LONGEST_STEP: Duration = Duration::from_millis(100);

/// All motors on one link.
pub struct Chain {
    protocol: Box<dyn Protocol>,
    motors: Vec<Motor>,
    refreshed: Option<Duration>,
    /// When the last answers are too old.
    stale: Duration,
    /// When a lost motor was last asked.
    retried: Duration,
    /// The lost motor that was asked last.
    asked: usize,
    /// Why the whole link can no longer be used.
    gone: Option<String>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum State {
    Off,
    Holding,
    Lost,
}

struct Motor {
    state: State,
    /// Where it shall go, in radians.
    goal: f64,
    /// The last goal that was sent. It is on the way to `goal`, not far ahead of the motor.
    sent: f64,
    /// It missed an answer, so its power may have been off for a moment. It then stands without
    /// torque or without caps, and gets no goal before both are looked at.
    doubted: bool,
    /// Its motion was canceled, so `sent` no longer says where it goes.
    halted: bool,
    /// Until when it must stay at `goal`, because its torque has just come on and nobody has given
    /// it another goal.
    watched: Option<Duration>,
    speed: f64,
    torque: f64,
    last: Option<Reading>,
    misses: u32,
    fault: Option<String>,
}

impl Chain {
    /// Takes the motors over: each one holds the place where it is, with low caps.
    ///
    /// Fails when a motor does not answer, reports a fault, or stands outside its range, because it
    /// would jump. No motor that was not reached before the failure is touched.
    pub fn open(protocol: Box<dyn Protocol>) -> Result<Self, String> {
        let motors = protocol.facts().iter().map(|_| Motor {
            state: State::Off,
            goal: 0.0,
            sent: 0.0,
            doubted: false,
            halted: false,
            watched: None,
            speed: FIRST_CAPS.0,
            torque: FIRST_CAPS.1,
            last: None,
            misses: 0,
            fault: None,
        });
        let mut chain = Self {
            motors: motors.collect(),
            protocol,
            refreshed: None,
            stale: Duration::ZERO,
            retried: Duration::ZERO,
            asked: 0,
            gone: None,
        };
        // Everything that can be wrong is looked for before the first motor gets torque.
        for index in 0..chain.motors.len() {
            chain.place(index)?;
        }
        chain.check_time()?;
        for index in 0..chain.motors.len() {
            chain.engage(index)?;
        }
        Ok(chain)
    }

    pub fn facts(&self) -> &[Facts] {
        self.protocol.facts()
    }

    /// Whether the next `read` needs new answers from the motors.
    pub fn is_stale(&self) -> bool {
        self.protocol.now() >= self.stale
    }

    /// Fails when the line is too slow for this number of motors.
    fn check_time(&mut self) -> Result<(), String> {
        let all: Vec<usize> = (0..self.motors.len()).collect();
        let mut time = Duration::MAX;
        // The best of some tries, because the computer may be busy or an answer damaged.
        for _ in 0..3 {
            let start = self.protocol.now();
            self.protocol.read(&all).map_err(|error| error.0)?;
            time = time.min(self.protocol.now() - start);
        }
        if time <= SLOWEST {
            return Ok(());
        }
        Err(format!(
            "it takes {} ms to read the {} motors, and {} ms is the most; set a higher line speed \
             in the motors or spread them over more ports",
            time.as_millis(),
            all.len(),
            SLOWEST.as_millis()
        ))
    }

    /// Asks all motors for their state and moves their goals on.
    pub fn refresh(&mut self) {
        if self.gone.is_some() {
            return;
        }
        let start = self.protocol.now();
        if let Err(error) = self.try_refresh() {
            self.gone = Some(error.0);
        }
        let end = self.protocol.now();
        self.stale = end + FRESH.max(end - start);
    }

    fn try_refresh(&mut self) -> Result<(), LinkError> {
        let now = self.protocol.now();
        let passed = self.refreshed.map_or(Duration::ZERO, |last| now - last);
        self.refreshed = Some(now);
        let mut asked: Vec<usize> = (0..self.motors.len())
            .filter(|&index| self.motors[index].state != State::Lost)
            .collect();
        if !asked.is_empty() {
            let answers = self.protocol.read(&asked)?;
            for (index, answer) in asked.drain(..).zip(answers) {
                self.take(index, answer)?;
            }
        }
        if now >= self.retried + RETRY {
            self.retried = now;
            self.retry_one()?;
        }
        self.check_doubted()?;
        self.step(passed.min(LONGEST_STEP))
    }

    /// Stores the answer of one motor that is not lost.
    fn take(&mut self, index: usize, answer: Answer) -> Result<(), LinkError> {
        let motor = &mut self.motors[index];
        motor.fault = None;
        match answer {
            Answer::Good(reading) if motor.can_be(&reading) => {
                motor.last = Some(reading);
                motor.misses = 0;
                if motor.halted {
                    motor.halted = false;
                    motor.goal = reading.position;
                    motor.sent = reading.position;
                }
                let ran_off = motor.watched.is_some_and(|end| reading.time < end)
                    && (reading.position - motor.goal).abs() > RUNS_OFF;
                if ran_off && motor.state == State::Holding {
                    return self.let_go(index);
                }
            }
            Answer::Good(_) | Answer::Missing => {
                motor.misses += 1;
                motor.doubted = true;
                if motor.misses >= MISSES {
                    motor.state = State::Lost;
                }
            }
            Answer::Fault(reason) => motor.fault = Some(reason),
        }
        Ok(())
    }

    /// Turns the torque of a motor off that does not hold its place, and gives up the whole link: what
    /// this motor does is not what it is told.
    fn let_go(&mut self, index: usize) -> Result<(), LinkError> {
        // With a second try, because a damaged answer is no refusal.
        let off =
            self.protocol.set_torque(index, false)? || self.protocol.set_torque(index, false)?;
        let name = &self.protocol.facts()[index].address;
        let then = if off {
            "its torque is off again"
        } else {
            "its torque does not go off, so switch its power off"
        };
        Err(LinkError(format!(
            "motor {name} moved when its torque came on; {then}"
        )))
    }

    /// Asks one lost motor whether it is back. The lost motors take turns.
    fn retry_one(&mut self) -> Result<(), LinkError> {
        let count = self.motors.len();
        let lost = |index: &usize| self.motors[*index].state == State::Lost;
        let Some(index) = (1..=count).map(|n| (self.asked + n) % count).find(lost) else {
            return Ok(());
        };
        self.asked = index;
        if let Some(Answer::Good(reading)) = self.protocol.read(&[index])?.first() {
            let last = self.motors[index].last;
            let far = last.is_none_or(|last| (reading.position - last.position).abs() > SAME_COUNT);
            match self.protocol.torque(index)? {
                // Only the line was broken, so a count of turns still holds.
                Some(true) if !far => {
                    let _ = self.engage(index);
                }
                Some(_) => self.regain(index),
                None => {}
            }
        }
        Ok(())
    }

    /// Checks motors that missed an answer and answer again, as long as there is time in this cycle.
    fn check_doubted(&mut self) -> Result<(), LinkError> {
        let end = self.protocol.now() + CHECKS;
        for index in 0..self.motors.len() {
            let motor = &self.motors[index];
            if motor.doubted && motor.misses == 0 && motor.state == State::Holding {
                self.recheck(index)?;
                if self.protocol.now() >= end {
                    break;
                }
            }
        }
        Ok(())
    }

    /// Looks whether a motor that was silent for a moment has lost its power, and engages it again
    /// then. A motor that still has its torque gets its caps again, and must confirm them.
    fn recheck(&mut self, index: usize) -> Result<(), LinkError> {
        match self.protocol.torque(index)? {
            Some(true) => {
                let caps = self.motors[index].caps();
                if self.protocol.set_caps(index, caps)? {
                    self.motors[index].doubted = false;
                }
            }
            Some(false) => {
                self.motors[index].state = State::Lost;
                self.regain(index);
            }
            // It is asked again in the next refresh.
            None => {}
        }
        Ok(())
    }

    /// Stops every motion at once, for devices that have a command for it.
    pub fn halt(&mut self) {
        if self.gone.is_some() {
            return;
        }
        match self.protocol.halt() {
            Ok(true) => {
                self.motors.iter_mut().for_each(|motor| motor.halted = true);
                // The next reading must be a new one.
                self.stale = Duration::ZERO;
            }
            Ok(false) => {}
            Err(error) => self.gone = Some(error.0),
        }
    }

    /// Engages a lost motor without power again. One that also forgot its position stays lost: the
    /// learned machine would be wrong by some turns.
    fn regain(&mut self, index: usize) {
        if self.protocol.facts()[index].keeps_zero {
            // On a failure the motor stays lost, and a later turn tries again.
            let _ = self.engage(index);
        } else {
            let reason = "its power was off, so it forgot its position; start again";
            self.motors[index].fault = Some(reason.into());
        }
    }

    /// Moves the goals that were sent on toward those that are wanted.
    fn step(&mut self, passed: Duration) -> Result<(), LinkError> {
        let mut goals = vec![];
        for (index, motor) in self.motors.iter_mut().enumerate() {
            let facts = &self.protocol.facts()[index];
            let may_go = motor.state == State::Holding && !motor.doubted && motor.fault.is_none();
            let Some(last) = motor.last.filter(|_| may_go) else {
                continue;
            };
            let next = motor.next_goal(facts, last.position, passed);
            if next != motor.sent {
                motor.sent = next;
                goals.push((index, next));
            }
        }
        if goals.is_empty() {
            return Ok(());
        }
        self.protocol.send_goals(&goals)
    }

    /// Returns the last reading of one motor.
    pub fn read(&self, index: usize) -> Result<Reading, DeviceError> {
        let motor = &self.motors[index];
        self.check(index)?;
        if let Some(fault) = &motor.fault {
            return Err(self.lost(index, fault));
        }
        motor.last.ok_or_else(|| self.lost(index, "no answer"))
    }

    /// Sets the goal of one motor, cut to its range.
    pub fn set_goal(&mut self, index: usize, position: f64) -> Result<(), DeviceError> {
        self.check(index)?;
        let facts = &self.protocol.facts()[index];
        let motor = &mut self.motors[index];
        motor.goal = position.clamp(facts.range[0], facts.range[1]);
        motor.watched = None;
        let Some(last) = motor.last.filter(|_| motor.state == State::Holding) else {
            return Ok(());
        };
        let stops = (motor.goal - last.position).abs() <= HERE;
        if motor.is_stepped(facts) || (motor.doubted && !stops) {
            return Ok(());
        }
        // Sent also when it is the same as before, in case the last one was damaged on its way.
        motor.sent = motor.next_goal(facts, last.position, Duration::ZERO);
        let goal = motor.sent;
        let sent = self.protocol.send_goals(&[(index, goal)]);
        self.keep_link(sent)
    }

    /// Sets the caps of one motor. Fails when the motor does not confirm them.
    pub fn set_caps(&mut self, index: usize, speed: f64, torque: f64) -> Result<(), DeviceError> {
        self.check(index)?;
        let facts = &self.protocol.facts()[index];
        let motor = &mut self.motors[index];
        motor.speed = speed.clamp(0.0, facts.max_speed);
        motor.torque = torque.clamp(0.0, 1.0);
        if motor.state != State::Holding {
            return Ok(());
        }
        // It may be on its way to a goal that is too far for the new cap.
        if let Some(last) = motor.last
            && (motor.sent - last.position).abs() > LEAD.max(motor.speed * RUN_ON.as_secs_f64())
        {
            motor.sent = last.position.clamp(facts.range[0], facts.range[1]);
            motor.sent = motor.next_goal(facts, last.position, Duration::ZERO);
        }
        if motor.doubted {
            // Caps come with a goal, and a motor without torque must not get one.
            let checked = self.recheck(index);
            self.keep_link(checked)?;
            return match self.motors[index].doubted {
                false => self.check(index),
                true => Err(self.lost(index, "it does not take its speed and torque caps")),
            };
        }
        let caps = motor.caps();
        let taken = self.write_caps(index, caps);
        match self.keep_link(taken)? {
            true => Ok(()),
            false => Err(self.lost(index, "it does not take its speed and torque caps")),
        }
    }

    /// Turns the torque of one motor on, at the place where it is, or off.
    pub fn set_torque(&mut self, index: usize, on: bool) -> Result<(), DeviceError> {
        self.check(index)?;
        if on {
            if self.motors[index].state == State::Off {
                self.engage(index).map_err(DeviceError::Lost)?;
            }
            return Ok(());
        }
        let taken = self.protocol.set_torque(index, false);
        match self.keep_link(taken)? {
            true => {
                self.motors[index].state = State::Off;
                Ok(())
            }
            false => Err(self.lost(index, "its torque does not go off")),
        }
    }

    /// Makes a motor hold the place where it is. The goal and the caps are set and confirmed before
    /// the torque comes on, and the place is checked again after that.
    fn engage(&mut self, index: usize) -> Result<(), String> {
        let before = self.place(index)?;
        let [low, high] = self.protocol.facts()[index].range;
        let motor = &mut self.motors[index];
        motor.goal = before.clamp(low, high);
        motor.sent = motor.goal;
        let caps = motor.caps();
        let name = self.protocol.facts()[index].address.clone();
        let gone = |error: LinkError| error.0;
        if !self.write_caps(index, caps).map_err(gone)? {
            return Err(format!(
                "motor {name} does not take its speed and torque caps, so it gets no torque"
            ));
        }
        if !self.protocol.set_torque(index, true).map_err(gone)? {
            return Err(format!("the torque of motor {name} does not come on"));
        }
        let after = self.place(index)?;
        if (after - before).abs() > JUMP {
            let _ = self.protocol.set_torque(index, false);
            return Err(format!(
                "motor {name} moved when its torque came on; its torque is off again"
            ));
        }
        self.motors[index].state = State::Holding;
        self.motors[index].doubted = false;
        self.motors[index].watched = Some(self.protocol.now() + WATCH);
        Ok(())
    }

    /// Reads where a motor is, with a few tries. Fails with words for the user when it cannot be
    /// held there.
    fn place(&mut self, index: usize) -> Result<f64, String> {
        const TRIES: usize = 3;
        let facts = self.protocol.facts()[index].clone();
        let name = &facts.address;
        for _ in 0..TRIES {
            let answers = self.protocol.read(&[index]).map_err(|error| error.0)?;
            match answers.into_iter().next() {
                Some(Answer::Good(reading)) => {
                    let motor = &mut self.motors[index];
                    motor.last = Some(reading);
                    motor.misses = 0;
                    motor.fault = None;
                    let place = reading.position;
                    if place < facts.range[0] - OUTSIDE || place > facts.range[1] + OUTSIDE {
                        return Err(format!(
                            "motor {name} stands outside the range that is set in it, at {place:.2} \
                             radians; turn its power off, turn it into its range by hand and start \
                             again"
                        ));
                    }
                    return Ok(place);
                }
                Some(Answer::Fault(reason)) => return Err(format!("motor {name}: {reason}")),
                Some(Answer::Missing) | None => {}
            }
        }
        Err(format!("motor {name} does not say where it is"))
    }

    /// Writes the caps, with a second try, because a damaged answer is no refusal.
    fn write_caps(&mut self, index: usize, caps: Caps) -> Result<bool, LinkError> {
        Ok(self.protocol.set_caps(index, caps)? || self.protocol.set_caps(index, caps)?)
    }

    /// Fails when the link or this motor is lost.
    fn check(&self, index: usize) -> Result<(), DeviceError> {
        match &self.gone {
            Some(reason) => Err(self.lost(index, reason)),
            None if self.motors[index].state == State::Lost => {
                let why = self.motors[index].fault.as_deref();
                Err(self.lost(index, why.unwrap_or("no answer")))
            }
            None => Ok(()),
        }
    }

    /// Remembers that the link is gone when a call says so.
    fn keep_link<T>(&mut self, result: Result<T, LinkError>) -> Result<T, DeviceError> {
        result.map_err(|error| {
            self.gone = Some(error.0.clone());
            DeviceError::Lost(error.0)
        })
    }

    fn lost(&self, index: usize, why: &str) -> DeviceError {
        let address = &self.protocol.facts()[index].address;
        DeviceError::Lost(format!("motor {address}: {why}"))
    }
}

impl Motor {
    /// Whether its goal goes on only as fast as the speed cap, because the motor cannot keep a cap
    /// this low.
    fn is_stepped(&self, facts: &Facts) -> bool {
        self.speed < facts.slowest_cap
    }

    /// Returns the goal to send now, for a motor that stands at `place`. `passed` is the time since
    /// the last step.
    fn next_goal(&self, facts: &Facts, place: f64, passed: Duration) -> f64 {
        let way = self.speed * passed.as_secs_f64();
        let reach = self.speed * RUN_ON.as_secs_f64();
        if self.is_stepped(facts) {
            let next = self.sent + (self.goal - self.sent).clamp(-way, way);
            // A counted position has no load to lag behind.
            let most = if facts.counts_position {
                reach
            } else {
                LEAD.max(reach)
            };
            let ahead = |goal: f64| (goal - place).abs();
            let is_near = ahead(next) <= most || ahead(next) < ahead(self.sent);
            return if is_near { next } else { self.sent };
        }
        let toward = (self.goal - place).signum();
        // How far the last goal still lies ahead. It is not taken back when a load pushes the motor
        // away from it, or the motor would sink more and more.
        let ahead = ((self.sent - place) * toward).max(0.0);
        let next = (ahead + way).min(LEAD.max(ahead)).max(reach);
        if next >= (self.goal - place).abs() {
            self.goal
        } else {
            place + toward * next
        }
    }

    fn caps(&self) -> Caps {
        Caps {
            speed: self.speed,
            torque: self.torque,
            goal: self.sent,
        }
    }

    /// Whether the motor can have got from its last place to this one. Some protocols have a
    /// checksum of only 8 bits, so 1 of 256 damaged answers looks good.
    fn can_be(&self, reading: &Reading) -> bool {
        // Room for a push from outside and for the steps of the sensor.
        const ROOM: f64 = 0.2;
        const FASTER: f64 = 4.0;
        // A motor that is pushed faster than this has left its cap, and counts as lost.
        let top_speed = self.speed.max(2.0);
        self.last.is_none_or(|last| {
            let passed = reading.time.saturating_sub(last.time).as_secs_f64();
            (reading.position - last.position).abs() <= ROOM + FASTER * top_speed * passed
        })
    }
}

#[cfg(test)]
mod tests;
