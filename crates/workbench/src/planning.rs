//! Plans motions beside the control loop, which must not wait for them.

use crate::knowledge::clearance;
use mechanism::{Mechanism, solve_passive};
use motion::{ContactChecker, Pace, Surroundings};
use protocol::Preview;
use sequence::{Leg, Move, Problem, Sequence, Stage, plan};
use std::{sync::mpsc, thread, time::Duration};

/// What happens with a finished plan.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Purpose {
    /// One move that the user asked for. The ghost arm shows it first.
    Move,
    /// The user's sequence.
    Run,
    /// The user's sequence, only to look at.
    Check,
    /// The way to the pose of the first pictures.
    LookAgain,
    /// A small move after a look at the tips.
    Correct,
    /// The way to the start position, before a second look at a joint.
    Help,
    /// The way to the start position and back, to look for lost steps.
    Steps,
}

/// What the planner needs for one plan.
pub struct Job {
    pub purpose: Purpose,
    pub sequence: Sequence,
    pub model: Mechanism,
    pub surroundings: Surroundings,
    /// Joint positions from which the plan starts.
    pub present: Vec<f64>,
}

/// The planner's answer to a job.
pub struct Plan {
    pub purpose: Purpose,
    /// The pose that the plan starts from.
    pub start: Vec<f64>,
    pub result: Result<(Vec<Leg>, Preview), Problem>,
}

/// A thread that plans, and the count of its unfinished jobs.
pub struct Planner {
    jobs: mpsc::Sender<Job>,
    plans: mpsc::Receiver<Plan>,
    waiting: usize,
}

impl Planner {
    /// Starts the planning thread.
    pub fn start() -> std::io::Result<Self> {
        let (jobs, received) = mpsc::channel::<Job>();
        let (answer, plans) = mpsc::channel();
        thread::Builder::new()
            .name("planner".into())
            .spawn(move || {
                for job in received {
                    if answer.send(work(job)).is_err() {
                        return;
                    }
                }
            })?;
        Ok(Self {
            jobs,
            plans,
            waiting: 0,
        })
    }

    /// Queues a job.
    pub fn ask(&mut self, job: Job) {
        if self.jobs.send(job).is_ok() {
            self.waiting += 1;
        }
    }

    /// Whether a plan is still to come.
    pub fn is_busy(&self) -> bool {
        self.waiting > 0
    }

    /// The next finished plan, without waiting.
    pub fn finished(&mut self) -> Option<Plan> {
        let plan = self.plans.try_recv().ok()?;
        self.waiting = self.waiting.saturating_sub(1);
        Some(plan)
    }

    /// Drops every plan that is not finished, because the user pressed Stop.
    pub fn forget(&mut self) {
        while self.waiting > 0 && self.plans.recv().is_ok() {
            self.waiting -= 1;
        }
    }
}

/// Plans one job and makes the ghost motion for it.
fn work(job: Job) -> Plan {
    let checker = ContactChecker::new(&job.model, &job.surroundings, clearance(&job.model));
    let stage = Stage {
        model: &job.model,
        checker: &checker,
        pace: Pace::default(),
    };
    let legs = plan(&job.sequence, &stage, &job.present);
    Plan {
        purpose: job.purpose,
        result: legs.map(|legs| {
            let mut preview = preview(&legs, &job.present);
            // The ghost draws every joint, so passive ones are solved for it.
            for pose in &mut preview.poses {
                *pose = solve_passive(&job.model, pose);
            }
            (legs, preview)
        }),
        start: job.present,
    }
}

/// The ghost arm shows a plan this many times faster than the arm runs it.
const FASTER: f64 = 3.0;
/// Poses per second of ghost motion.
const LOOKS_PER_SECOND: f64 = 15.0;
/// Most poses in one ghost motion.
const MOST_LOOKS: usize = 900;

/// The poses of a plan for the ghost arm.
fn preview(legs: &[Leg], start: &[f64]) -> Preview {
    let mut poses = vec![start.to_vec()];
    let mut total = Duration::ZERO;
    for leg in legs {
        match &leg.action {
            Move::Follow(trajectory) => {
                let time = trajectory.duration();
                total += time;
                let looks = (time.as_secs_f64() * LOOKS_PER_SECOND / FASTER).ceil();
                poses.extend(trajectory.samples((looks as usize).max(2)));
            }
            Move::Grip { joint, position } => {
                let mut pose = poses[poses.len() - 1].clone();
                pose[*joint] = *position;
                poses.push(pose);
                total += Duration::from_millis(500);
            }
            Move::Wait(_) => {}
        }
    }
    let every = poses.len().div_ceil(MOST_LOOKS);
    let last = poses[poses.len() - 1].clone();
    let mut poses: Vec<_> = poses.into_iter().step_by(every).collect();
    poses.push(last);
    Preview {
        seconds: total.as_secs_f64() / FASTER,
        poses,
    }
}
