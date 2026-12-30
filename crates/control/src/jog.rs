//! Jogging: moves while a control on the screen is held, either one joint or the tip (the end of
//! the arm) in a straight line.

use mechanism::{Mechanism, MotorDrives};
use motion::{find_tip, find_tips, tip_step};
use nalgebra::{Point3, Vector3};
use std::time::Duration;

/// What a held control asks for. The root frame is the coordinates fixed to the base of the
/// machine.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Jog {
    /// Turns one joint. `speed` is from -1 to 1.
    Joint { joint: usize, speed: f64 },
    /// Moves the tip along a direction in the root frame. Its length is the speed,
    /// up to 1.
    Tip { direction: [f64; 3] },
    /// The same for one tip of a machine with several, by its number in
    /// `find_tips`.
    TipOf { tip: usize, direction: [f64; 3] },
}

/// A jog ends when the control is not reported as held again within this time.
const HELD_FOR: Duration = Duration::from_millis(250);
/// Motor radians per second at full speed.
const JOINT_SPEED: f64 = 0.5;
/// Tip speed at full speed, as a share of the arm's size per second.
const TIP_SPEED: f64 = 0.25;
/// Time from rest to full speed, in seconds.
const RAMP: f64 = 0.25;
/// Time that the arm needs to follow its goal, in seconds.
const LAG: f64 = 0.1;

/// The state of one held motion.
pub struct Jogging {
    /// What the control asks for now.
    pub wanted: Jog,
    /// When the control was last reported as held.
    last_word: Duration,
    /// Part of full speed, from 0 to 1, for a soft start.
    share: f64,
    /// Where the joints were last told to go.
    goals: Vec<f64>,
    /// Set for a tip motion.
    line: Option<Line>,
}

/// The straight line that the tip follows.
struct Line {
    /// Number of the link (rigid part) that carries the tip.
    tip: usize,
    /// Where the tip began.
    start: Point3<f64>,
    /// Unit vector in the root frame.
    direction: Vector3<f64>,
    /// How far the tip has come.
    along: f64,
}

impl Jogging {
    /// Starts a jog from the joint positions `present`.
    pub fn new(wanted: Jog, present: &[f64], now: Duration) -> Self {
        Self {
            wanted,
            last_word: now,
            share: 0.0,
            goals: present.to_vec(),
            line: None,
        }
    }

    /// The control is still held.
    pub fn go_on(&mut self, wanted: Jog, now: Duration) {
        self.wanted = wanted;
        self.last_word = now;
    }

    /// Where the joints were last told to go.
    pub fn goals(&self) -> &[f64] {
        &self.goals
    }

    /// Whether the control was not reported for longer than `HELD_FOR`.
    pub fn is_released(&self, now: Duration) -> bool {
        now.saturating_sub(self.last_word) > HELD_FOR
    }

    /// Returns the joint goals for `seconds` more of motion. `None` when the arm cannot move that
    /// way, for example past the end of a range. The goals stand still while the arm lags behind
    /// them.
    pub fn next(&mut self, model: &Mechanism, present: &[f64], seconds: f64) -> Option<Vec<f64>> {
        self.share = (self.share + seconds / RAMP).min(1.0);
        let time = self.share * seconds;
        let drives = MotorDrives::of(model);
        let per_joint = drives.per_joint();
        let step = match self.wanted {
            Jog::Joint { joint, speed } => {
                let way = JOINT_SPEED * time * speed.clamp(-1.0, 1.0) / per_joint.get(joint)?;
                let to = drives.reach(&self.goals, &[(joint, self.goals.get(joint)? + way)]);
                to.iter().zip(&self.goals).map(|(to, g)| to - g).collect()
            }
            Jog::Tip { direction } => {
                self.along_line(model, &drives, None, direction.into(), time)?
            }
            Jog::TipOf { tip, direction } => {
                self.along_line(model, &drives, Some(tip), direction.into(), time)?
            }
        };
        let next: Vec<f64> = self.goals.iter().zip(&step).map(|(g, s)| g + s).collect();
        let inside = |(index, goal): (usize, &f64)| {
            let [low, high] = model.joints[index].range.value;
            let moves = step[index].abs() > 1e-9;
            !moves || (low..=high).contains(goal)
        };
        if !next.iter().enumerate().all(inside) {
            return None;
        }
        // A joint that is held back must not let the goals run away.
        let most = 2.0 * JOINT_SPEED * LAG;
        let mut pairs = next.iter().zip(present).zip(&per_joint);
        let keeps_up = pairs.all(|((g, p), per)| (g - p).abs() * per < most);
        if keeps_up {
            self.goals = next;
        }
        Some(self.goals.clone())
    }

    /// The step of the joints that brings the tip farther along its line. It also
    /// takes back what the tip has drifted from the line.
    fn along_line(
        &mut self,
        model: &Mechanism,
        drives: &MotorDrives,
        number: Option<usize>,
        wanted: Vector3<f64>,
        time: f64,
    ) -> Option<Vec<f64>> {
        let tip = match number {
            Some(number) => *find_tips(model).get(number)?,
            None => find_tip(model)?,
        };
        let here = tip.place(model, &self.goals)?;
        let speed = wanted.norm().min(1.0);
        let direction = wanted.try_normalize(1e-9)?;
        let number = tip.link.0;
        let same = |line: &Line| line.tip == number && (line.direction - direction).norm() < 1e-9;
        let line = match self.line.take().filter(same) {
            Some(line) => self.line.insert(line),
            None => self.line.insert(Line {
                tip: number,
                start: here,
                direction,
                along: 0.0,
            }),
        };
        let ahead = line.along + speed * TIP_SPEED * here.coords.norm() * time;
        let shift = line.start + direction * ahead - here;
        let step = tip_step(model, &tip, &self.goals, &shift)?;
        // Near a stretched pose the joints would have to race.
        let fastest = drives.motor_span(&step);
        let slower = (JOINT_SPEED * time / fastest.max(1e-12)).min(1.0);
        line.along += (ahead - line.along) * slower;
        Some(step.iter().map(|s| s * slower).collect())
    }
}
