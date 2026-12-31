//! Open-loop steppers on a motion controller with GRBL 1.1, or grblHAL, which speaks the same
//! language. One axis is one motor.
//!
//! Sources, all in <https://github.com/gnea/grbl/tree/master/doc/markdown>: `interface.md` (status
//! reports and answers), `jogging.md` (`$J=`) and `settings.md` (`$1`, `$13`, `$20`, `$100`, `$110`
//! and `$130`).
//!
//! **Position.** The controller counts steps and measures nothing. A blocked motor goes on
//! "moving" in its reports.
//!
//! **Scale.** The controller knows its steps for each millimeter, but nothing in it tells how many
//! steps make one turn of the motor. The user must give that number (`StepsPerTurn`). A guess would
//! be a danger: with a driver that makes full steps, a motor that is taken for one with 16 microsteps
//! turns 16 times faster than its cap.
//!
//! **Speed.** GRBL has no speed cap that holds for goals which change all the time. `Chain` moves
//! the goal in small steps and each step becomes one short jog. When the steps no longer come, the
//! motor stops at the end of the last one. A stop, and the end of the program, cancel the jogs.
//!
//! **Torque.** The current is set on the driver board by hand. A torque cap changes nothing.

mod report;

use crate::steps_per_turn::StepsPerTurn;
use crate::{
    link::{Link, LinkError, answer_time, receive_until},
    protocol::{Answer, Caps, FREE_TURNS, Facts, Protocol, Reading},
};
use report::{Line, Place, Status, parse};
use std::{collections::HashMap, f64::consts::TAU, time::Duration};

const BAUD: u32 = 115_200;
/// Asks for a status report. It is no line and works at any time.
const ASK_STATUS: &[u8] = b"?";
/// Cancels the jog that runs and those that wait (`commands.md`). It works at any time, and does
/// nothing when no jog runs.
const CANCEL_JOG: &[u8] = &[0x85];
/// Time between two status reports. The manual names 10 for each second as the most.
const POLL: Duration = Duration::from_millis(100);
/// A board that restarts when its port opens needs up to this time.
const START: Duration = Duration::from_millis(2500);
/// A line that is not answered in this time was lost.
const PATIENCE: Duration = Duration::from_secs(1);
const AXES: [char; 3] = ['X', 'Y', 'Z'];

/// The controller on one line.
pub struct Grbl {
    link: Box<dyn Link>,
    facts: Vec<Facts>,
    axes: Vec<Axis>,
    /// Bytes of a line that has not ended yet.
    partial: Vec<u8>,
    status: Option<(Status, Duration)>,
    /// Work offset, when the controller reports work positions.
    offset: Option<Vec<f64>>,
    /// When the last report was asked for.
    asked: Option<Duration>,
    /// Whether the last request for a report was answered.
    answered: bool,
    /// When the line was sent that is not answered yet.
    waiting: Option<Duration>,
    /// Why the last jog was refused.
    refused: Option<String>,
    /// The jogs were canceled, and the motors have not come to rest yet.
    halting: bool,
}

struct Axis {
    /// Radians for each millimeter.
    scale: f64,
    /// Speed cap in radians per second.
    speed: f64,
    /// Where the jogs that were sent end, and where the next one shall end, in radians.
    queued: f64,
    wanted: f64,
}

/// What `find` found.
pub struct Found {
    axes: Vec<Axis>,
    facts: Vec<Facts>,
}

impl Found {
    pub fn open(self, link: Box<dyn Link>) -> Result<Grbl, String> {
        let mut motors = Grbl {
            link,
            facts: self.facts,
            axes: self.axes,
            partial: vec![],
            status: None,
            offset: None,
            asked: None,
            answered: false,
            waiting: None,
            refused: None,
            halting: false,
        };
        // Where work positions are reported, the first reports do not have the offset.
        for _ in 0..40 {
            motors.poll().map_err(|error| error.0)?;
            if let Some(place) = motors.place() {
                for (axis, millimeters) in motors.axes.iter_mut().zip(place) {
                    axis.queued = millimeters * axis.scale;
                    axis.wanted = axis.queued;
                }
                return Ok(motors);
            }
        }
        Err("the motion controller does not say where its axes are".into())
    }
}

/// Looks for a GRBL controller with requests that only read. Returns `None` when there is none, and
/// a reason for the user when it cannot be used.
pub fn find(
    link: &mut Box<dyn Link>,
    steps: Option<StepsPerTurn>,
) -> Result<Option<Found>, String> {
    let gone = |error: LinkError| error.0;
    if link.set_baud(BAUD).is_err() {
        return Ok(None);
    }
    let link = link.as_mut();
    let end = link.now() + START;
    let mut status = None;
    while status.is_none() && link.now() < end {
        link.send(ASK_STATUS).map_err(gone)?;
        status = receive_until(link, Duration::from_millis(250), |inbox| {
            lines(inbox).into_iter().find_map(|line| match line {
                Line::Status(status) => Some(status),
                _ => None,
            })
        })
        .map_err(gone)?;
    }
    let Some(status) = status else {
        return Ok(None);
    };
    if !is_working(&status.state) {
        return Err(format!(
            "the motion controller is in the state {:?}; home or unlock it first",
            status.state
        ));
    }
    let steps = steps.ok_or(
        "a motion controller with steppers was found, and it cannot tell how many steps make one \
         turn of its motors; give the number with --steps-per-turn: the full steps of the motor for \
         one turn (usually 200) times the microsteps that are set on its driver (1, 2, 4, 8 or 16), \
         for example 3200 for 200 x 16",
    )?;
    let settings = settings(link).map_err(gone)?;
    let count = match &status.place {
        Some(Place::Machine(list) | Place::Work(list)) => list.len(),
        None => return Err("the motion controller reports no positions ($10)".into()),
    };
    let (axes, facts) = read_settings(count, &settings, steps)?;
    Ok(Some(Found { axes, facts }))
}

/// Asks for all settings and returns them by number.
fn settings(link: &mut dyn Link) -> Result<HashMap<u16, f64>, LinkError> {
    // The list is about 1 KB long, and the board sends it at 115200 bits per second.
    const LIST: Duration = Duration::from_millis(1000);
    let mut found = HashMap::new();
    for _ in 0..2 {
        link.discard()?;
        link.send(b"$$\n")?;
        let whole = receive_until(link, LIST, |inbox| {
            let lines = lines(inbox);
            let end = lines.contains(&Line::Ok);
            end.then_some(lines)
        })?;
        if let Some(lines) = whole {
            for line in lines {
                if let Line::Setting(number, value) = line {
                    found.insert(number, value);
                }
            }
            break;
        }
    }
    Ok(found)
}

/// Checks the settings and turns them into facts. The reason of a failure is for the user, because
/// the program never changes permanent settings.
fn read_settings(
    count: usize,
    settings: &HashMap<u16, f64>,
    steps: StepsPerTurn,
) -> Result<(Vec<Axis>, Vec<Facts>), String> {
    let get = |number: u16| {
        let value = settings.get(&number).copied();
        value.ok_or_else(|| format!("the motion controller does not report its setting ${number}"))
    };
    if count > AXES.len() {
        return Err(format!(
            "the motion controller has {count} axes, and only 3 are supported"
        ));
    }
    if get(1)? != 255.0 {
        return Err(
            "the motion controller switches its motors off when they stand still, so a machine \
             could fall; set $1=255"
                .into(),
        );
    }
    if get(13)? != 0.0 {
        return Err("the motion controller reports inches; set $13=0".into());
    }
    let limited = get(20)? != 0.0;
    let mut axes = vec![];
    let mut facts = vec![];
    for (number, name) in (0..count as u16).zip(AXES) {
        let scale = get(100 + number)? * TAU / steps.get();
        let max_speed = get(110 + number)? / 60.0 * scale;
        let travel = get(130 + number)? * scale;
        if !(scale > 0.0 && max_speed > 0.0 && travel > 0.0) {
            return Err(format!(
                "axis {name} of the motion controller is not set up"
            ));
        }
        axes.push(Axis {
            scale,
            speed: 0.0,
            queued: 0.0,
            wanted: 0.0,
        });
        facts.push(Facts {
            address: name.to_string(),
            model: "stepper on a GRBL controller".into(),
            // Homing puts zero at the high end of the travel.
            range: if limited {
                [-travel, 0.0]
            } else {
                [-FREE_TURNS * TAU, FREE_TURNS * TAU]
            },
            max_speed,
            slowest_cap: f64::INFINITY,
            counts_position: true,
            reports_load: false,
            keeps_zero: false,
        });
    }
    Ok((axes, facts))
}

/// Whether the controller takes jogs in this state.
fn is_working(state: &str) -> bool {
    matches!(state, "Idle" | "Jog")
}

/// Returns the whole lines in the bytes.
fn lines(bytes: &[u8]) -> Vec<Line> {
    let whole = bytes
        .iter()
        .rposition(|&b| b == b'\n')
        .map_or(0, |at| at + 1);
    let text = String::from_utf8_lossy(&bytes[..whole]);
    text.lines().map(parse).collect()
}

impl Grbl {
    /// Asks for a report and waits for it.
    fn poll(&mut self) -> Result<(), LinkError> {
        let now = self.link.now();
        self.asked = Some(now);
        self.answered = false;
        self.link.send(ASK_STATUS)?;
        const REPORT: usize = 100;
        let end = now + answer_time(self.link.as_ref(), REPORT);
        while !self.answered && self.link.now() < end {
            self.listen(end - self.link.now())?;
        }
        Ok(())
    }

    /// Takes in what arrives. Returns as soon as something did.
    fn listen(&mut self, wait: Duration) -> Result<(), LinkError> {
        self.link.receive(&mut self.partial, wait)?;
        let found = lines(&self.partial);
        if let Some(end) = self.partial.iter().rposition(|&byte| byte == b'\n') {
            self.partial.drain(..=end);
        }
        for line in found {
            match line {
                Line::Ok => {
                    self.waiting = None;
                    self.refused = None;
                    // The jog was on its way when the others were canceled, and starts only now.
                    if self.halting {
                        self.link.send(CANCEL_JOG)?;
                    }
                }
                Line::Error(number) => {
                    self.waiting = None;
                    self.refused = Some(number);
                    // The refused jog moved nothing.
                    let place = self.place().unwrap_or_default();
                    for (axis, millimeters) in self.axes.iter_mut().zip(place) {
                        axis.queued = millimeters * axis.scale;
                    }
                }
                Line::Status(status) => {
                    if let Some(offset) = &status.offset {
                        self.offset = Some(offset.clone());
                    }
                    self.answered = true;
                    self.status = Some((status, self.link.now()));
                }
                // The count of the steps begins at 0 again, and the program does not know where the
                // machine stands.
                Line::Started => {
                    return Err(LinkError(
                        "the motion controller restarted and forgot its position; start again"
                            .into(),
                    ));
                }
                Line::Setting(..) | Line::Other => {}
            }
        }
        Ok(())
    }

    /// Takes the place where the motors stand as their goal once a canceled jog has come to rest.
    fn settle(&mut self) {
        let is_still = |(status, _): &(Status, Duration)| status.state == "Idle";
        let is_coming = self
            .waiting
            .is_some_and(|sent| self.link.now() < sent + PATIENCE);
        if !self.halting
            || is_coming
            || !self.answered
            || !self.status.as_ref().is_some_and(is_still)
        {
            return;
        }
        if let Some(place) = self.place() {
            for (axis, millimeters) in self.axes.iter_mut().zip(place) {
                axis.queued = millimeters * axis.scale;
                axis.wanted = axis.queued;
            }
            self.waiting = None;
            self.halting = false;
        }
    }

    /// Returns the last reported machine positions in millimeters.
    fn place(&self) -> Option<Vec<f64>> {
        let place = match self.status.as_ref()?.0.place.as_ref()? {
            Place::Machine(list) => list.clone(),
            Place::Work(list) => {
                let offset = self.offset.as_ref()?;
                list.iter()
                    .zip(offset)
                    .map(|(work, off)| work + off)
                    .collect()
            }
        };
        (place.len() == self.axes.len()).then_some(place)
    }

    /// Sends one jog to where the axes shall be, unless the last one is not answered yet. The next
    /// one then covers both.
    fn push(&mut self) -> Result<(), LinkError> {
        let now = self.link.now();
        if self.halting {
            return Ok(());
        }
        if self.waiting.is_some_and(|sent| now < sent + PATIENCE) {
            return Ok(());
        }
        let mut words = String::new();
        // Length of the way in millimeters, squared, and the seconds that the slowest axis needs.
        // The feed rate is that of the common way of all axes.
        let mut length = 0.0;
        let mut time: f64 = 0.0;
        for (axis, name) in self.axes.iter_mut().zip(AXES) {
            let turn = axis.wanted - axis.queued;
            if turn == 0.0 || axis.speed <= 0.0 {
                continue;
            }
            words += &format!("{name}{:.4}", axis.wanted / axis.scale);
            length += (turn / axis.scale).powi(2);
            time = time.max(turn.abs() / axis.speed);
            axis.queued = axis.wanted;
        }
        if words.is_empty() {
            return Ok(());
        }
        let feed = length.sqrt() / time * 60.0;
        self.link
            .send(format!("$J=G53G21{words}F{feed:.3}\n").as_bytes())?;
        self.waiting = Some(now);
        Ok(())
    }
}

impl Protocol for Grbl {
    fn facts(&self) -> &[Facts] {
        &self.facts
    }

    fn now(&self) -> Duration {
        self.link.now()
    }

    fn read(&mut self, motors: &[usize]) -> Result<Vec<Answer>, LinkError> {
        let now = self.link.now();
        if self.asked.is_none_or(|asked| now >= asked + POLL) || !self.answered || self.halting {
            self.poll()?;
            self.settle();
        } else {
            // The answers to the jogs.
            self.listen(Duration::ZERO)?;
        }
        self.push()?;
        let place = self.place();
        let (Some((status, time)), Some(place), true) = (&self.status, place, self.answered) else {
            return Ok(vec![Answer::Missing; motors.len()]);
        };
        // A canceled jog comes to rest through a hold.
        let is_held = self.halting && status.state == "Hold";
        let fault = if !is_working(&status.state) && !is_held {
            Some(format!(
                "the motion controller is in the state {:?}",
                status.state
            ))
        } else {
            let refused = self.refused.as_ref();
            refused.map(|number| format!("the motion controller refused a motion, error {number}"))
        };
        let answers = motors.iter().map(|&motor| match &fault {
            Some(reason) => Answer::Fault(reason.clone()),
            None => Answer::Good(Reading {
                time: *time,
                position: place[motor] * self.axes[motor].scale,
                ..Reading::default()
            }),
        });
        Ok(answers.collect())
    }

    fn send_goals(&mut self, goals: &[(usize, f64)]) -> Result<(), LinkError> {
        for &(motor, goal) in goals {
            self.axes[motor].wanted = goal;
        }
        self.push()
    }

    fn set_caps(&mut self, motor: usize, caps: Caps) -> Result<bool, LinkError> {
        self.axes[motor].speed = caps.speed;
        Ok(true)
    }

    fn halt(&mut self) -> Result<bool, LinkError> {
        self.link.send(CANCEL_JOG)?;
        self.halting = true;
        Ok(true)
    }

    /// The motors have torque as long as the controller runs.
    fn set_torque(&mut self, _: usize, on: bool) -> Result<bool, LinkError> {
        Ok(on)
    }

    fn torque(&mut self, _: usize) -> Result<Option<bool>, LinkError> {
        Ok(Some(true))
    }
}

impl Drop for Grbl {
    /// The jogs that wait must not go on without the program.
    fn drop(&mut self) {
        let _ = self.halt();
        // A jog that was on its way starts after that. `listen` cancels it when it is answered.
        let end = self.link.now() + answer_time(self.link.as_ref(), 100);
        while self.waiting.is_some() && self.link.now() < end {
            if self.listen(end - self.link.now()).is_err() {
                return;
            }
        }
    }
}

#[cfg(test)]
mod tests;
