//! Searches the limits of a learned machine, one motor drive after the other.

use crate::{
    drive_bus::Joining,
    knowledge::{clearance, joints_at, lowest},
    learning::Cancellable,
};
use device::MotorInfo;
use learner::{End, Open, ProbePlan, Prober};
use mechanism::{JointKind, Learned, Mechanism, MotorAddress, MotorDrive, MotorDrives};
use motion::{Block, ContactChecker, Surroundings};
use std::{
    sync::atomic::Ordering,
    thread,
    time::{Duration, Instant},
};

/// What the search for the limits needs.
pub struct Limits {
    pub bus: Cancellable,
    pub motors: Vec<MotorInfo>,
    /// Motor positions at the start.
    pub start: Vec<f64>,
    pub blocks: Vec<Block>,
    pub model: Mechanism,
}

/// Joint positions from motor positions, in the order of the model's actuators.
pub fn joints(model: &Mechanism, motors: &[f64]) -> Vec<f64> {
    let position = |address: &MotorAddress| {
        let index = model.actuators.iter().position(|a| a.address == *address)?;
        motors.get(index).copied()
    };
    let joints = joints_at(model, position);
    joints.into_iter().map(Option::unwrap_or_default).collect()
}

/// Why not both ends of a joint are known. The nearest cause that a person can change
/// comes first.
fn why_open(ends: &[End; 2], kind: JointKind) -> Option<&'static str> {
    let is = |wanted: Open| {
        let open = |end: &End| matches!(end, End::NotFound(_, why) if *why == wanted);
        ends.iter().any(open)
    };
    if is(Open::InTheWay) {
        Some("something blocks it before its end stop")
    } else if is(Open::NoLoad) {
        Some(
            "the motor does not report its load, so the limits are the farthest positions that it has reached",
        )
    } else if is(Open::TurnsFar) && kind == JointKind::Sliding {
        Some("no end stop within one machine length, so that length is the limit")
    } else if is(Open::TurnsFar) {
        Some("no end stop within half a turn, so half a turn is the limit")
    } else {
        None
    }
}

/// The model that the search checks its moves with. The solid shapes are too large and would end
/// the search long before the true end of a joint. The search is slow and gentle and stops at the
/// first resistance, so the bars are enough here. What it reaches then tells the contact check
/// how much the shapes overlap by mistake.
fn without_shapes(model: &Mechanism) -> Mechanism {
    let mut model = model.clone();
    model.links.iter_mut().for_each(|link| link.body = None);
    model
}

/// How long a person has to look at a stopped arm.
const PATIENCE: Duration = Duration::from_secs(120);
const TRIES: usize = 3;
/// Usual error of a found end, in motor radians.
const END_ERROR: f64 = 0.02;

impl Limits {
    /// The model with measured ranges, and the lowest place that the arm reached.
    pub fn find(mut self, progress: &dyn Fn(f64)) -> anyhow::Result<(Mechanism, Option<f64>)> {
        let joining = Joining::new(&self.model, &self.motors, &self.start);
        let drives = MotorDrives::of(&self.model);
        let count = joining.motors().len();
        let mut reached = vec![];
        for index in 0..count {
            progress(index as f64 / count as f64);
            let Some(drive) = self.drive_of(&drives, &joining, index) else {
                continue;
            };
            // A joint that two drives move has no range that one of them can measure.
            let alone = |joint: usize| {
                let moving = drives.all().iter();
                let moving = moving.filter(|d| d.joints.iter().any(|j| j.0 == joint));
                moving.count() == 1
            };
            let measured: Vec<usize> = drive
                .joints
                .iter()
                .map(|joint| joint.0)
                .filter(|&joint| self.model.joints[joint].axis.is_known() && alone(joint))
                .collect();
            if measured.is_empty() {
                continue;
            }
            let Some(ends) = self.probe(&joining, index, &drive)? else {
                continue;
            };
            let poses = ends.map(|end| {
                let mut pose = joining.start();
                pose[index] = end.position();
                joints(&self.model, &joining.real(&pose))
            });
            reached.extend(poses.clone());
            for joint in measured {
                let mut range = [poses[0][joint], poses[1][joint]];
                range.sort_by(f64::total_cmp);
                let error = END_ERROR / drives.motor_per_unit(joint);
                let kind = self.model.joints[joint].kind.value;
                self.model.joints[joint].range = match why_open(&ends, kind) {
                    None => Learned::estimated(range, error),
                    Some(reason) => Learned::unknown(range, reason),
                };
            }
        }
        let floor = lowest(&self.model, reached.into_iter());
        Ok((self.model, floor))
    }

    /// The drive that motor `index` of the joined bus stands for.
    fn drive_of(
        &self,
        drives: &MotorDrives,
        joining: &Joining,
        index: usize,
    ) -> Option<MotorDrive> {
        let name = MotorAddress(joining.motors()[index].id.0.clone());
        let has = |drive: &&MotorDrive| drive.motors.iter().any(|m| m.0 == name);
        drives.all().iter().find(has).cloned()
    }

    /// The two ends of one drive. After a safety stop, the search waits for the
    /// person and starts again. `None` when it stops again and again.
    fn probe(
        &mut self,
        joining: &Joining,
        index: usize,
        drive: &MotorDrive,
    ) -> anyhow::Result<Option<[End; 2]>> {
        let model = without_shapes(&self.model);
        let around = Surroundings {
            blocks: self.blocks.clone(),
            table: None,
        };
        let checker = ContactChecker::new(&model, &around, clearance(&model));
        let is_free =
            |positions: &[f64]| checker.is_free(&joints(&model, &joining.real(positions)));
        let motors = joining.motors();
        let start = joining.start();
        // The range that was visited, as positions of this drive.
        let &(joint, _) = &drive.joints[0];
        let here = joints(&model, &self.start)[joint];
        let mut moved = start.clone();
        moved[index] += 1.0;
        let moved = joints(&model, &joining.real(&moved));
        let per_unit = moved[joint] - here;
        let at_start = joints(&model, &self.start);
        let plan = ProbePlan::default();
        let moving = drive.joints.iter().map(|&(joint, _)| {
            (
                model.joints[joint].kind.value,
                moved[joint] - at_start[joint],
            )
        });
        let farthest = travel::farthest(&model, moving, plan.farthest);
        let visited = model.joints[joint]
            .range
            .value
            .map(|end| start[index] + (end - here) / per_unit);
        let visited = [visited[0].min(visited[1]), visited[0].max(visited[1])];
        for _ in 0..TRIES {
            let mut bus = joining.over(&mut self.bus);
            let mut prober = Prober {
                bus: &mut bus,
                wait: &mut thread::sleep,
                is_free: &is_free,
                plan: ProbePlan {
                    farthest,
                    ..ProbePlan::default()
                },
            };
            match prober.probe_motor(&motors, index, &start, visited) {
                Ok(ends) => return Ok(Some(ends)),
                Err(error) => self.wait_for_person(error)?,
            }
        }
        Ok(None)
    }

    /// Waits until the machine is ready again after a stop. Returns the error when the run
    /// is cancelled or nobody comes.
    fn wait_for_person(&self, error: learner::LearnError) -> anyhow::Result<()> {
        let since = Instant::now();
        while self.bus.check().is_err() {
            let cancelled = self.bus.cancelled.load(Ordering::SeqCst);
            if cancelled || since.elapsed() > PATIENCE {
                return Err(error.into());
            }
            thread::sleep(Duration::from_millis(200));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
mod travel;
