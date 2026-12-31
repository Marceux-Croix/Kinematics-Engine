//! The arm as the workbench sees it. Each cycle reads the motors, moves the goals on
//! and reports.

mod background;
mod channels;
mod commands;
mod correction;
#[cfg(test)]
mod correction_tests;
mod draft_pose;
#[cfg(test)]
mod draft_tests;
#[cfg(test)]
mod driving_tests;
mod helps;
mod helps_follow;
mod helps_table;
#[cfg(test)]
mod helps_table_tests;
#[cfg(test)]
mod helps_tests;
mod job;
mod measured;
#[cfg(test)]
mod moving_tips_tests;
#[cfg(test)]
mod start_pictures;
mod step_check;
#[cfg(test)]
mod step_check_tests;
#[cfg(test)]
mod test_arm;
mod tips;
mod weighing;
#[cfg(test)]
mod weighing_tests;
mod zero;
#[cfg(test)]
mod zero_tests;

use crate::{
    bumps::BumpWatch,
    control::CYCLE,
    desk::Desk,
    devices::Hand,
    drafts::Drafts,
    following::Following,
    helps::{Helps, table},
    knowledge::{Knowledge, clearance, joints_at},
    learning::{self, Learning, News, Setup},
    overlay::skeletons,
    pictures::SharedCamera,
    planning::{Job, Plan, Planner, Purpose},
    plugin_desk::PluginDesk,
    record::Recorder,
    weighing as weigh_state, zero as zero_state,
};
use control::{Jog, Mover, Scene};
use device::{Camera, CameraInfo, DeviceError, MotorBus, MotorId, MotorInfo, MotorState};
use measured::{measured_at, with_passive};
use mechanism::{Gripper, JointId, Learned, Mechanism, MotorAddress, MotorDrives};
use motion::{ContactChecker, find_tip};
use protocol::{ArmState, Command, Hello, Measurable, Preview, Running};
use safety::{GuardedBus, messages::Mode};
use sequence::{Action, Sequence, Step, fingerprint};
use std::time::{Duration, Instant};

/// Everything that the arm needs at the start.
pub struct Parts {
    pub bus: GuardedBus,
    pub cameras: Vec<SharedCamera>,
    pub knowledge: Knowledge,
    pub recorder: Recorder,
    pub desk: Desk,
    pub plugins: PluginDesk,
    pub following: Following,
    /// Whether the pictures of a learning run go to the session record.
    pub record_pictures: bool,
    /// Only a simulated arm has one.
    pub hand: Option<Hand>,
}

pub struct Arm {
    /// The motors, outputs and inputs, reached through the safety process.
    bus: GuardedBus,
    /// The motors that the bus found at the start.
    motors: Vec<MotorInfo>,
    cameras: Vec<SharedCamera>,
    /// Name and picture size of each camera.
    views: Vec<CameraInfo>,
    /// The outputs and inputs besides motors.
    channels: channels::Channels,
    knowledge: Knowledge,
    /// Whether `hello` has something new to say.
    changed: bool,
    /// Turns plans and held buttons into joint goals.
    mover: Mover,
    /// Why the present motion runs.
    running: Option<Purpose>,
    /// The look at the tips and the small correction after a move.
    correction: Option<correction::Correction>,
    /// Whether the counts of motors without a sensor can be trusted.
    zero: zero_state::Zero,
    /// The look for lost steps between the moves.
    check: Option<step_check::Check>,
    /// The rest before a check. Only the tests make it shorter.
    zero_pause: Duration,
    /// Set when a look with the neural network took too long.
    slow_network: std::sync::Arc<std::sync::atomic::AtomicBool>,
    planner: Planner,
    /// A ghost motion that is not sent to the window yet.
    preview: Option<Preview>,
    /// The running learning and the share of it that is done.
    learning: Option<(Learning, f64)>,
    /// What the learning understands so far, for the window only.
    drafts: Drafts,
    /// Watches for cameras that were moved.
    watch: BumpWatch,
    /// Numbers of the cameras that were moved and not found again.
    bumped: Vec<usize>,
    desk: Desk,
    plugins: PluginDesk,
    following: Following,
    record_pictures: bool,
    hand: Option<Hand>,
    /// Where the simulated hand pulls each joint.
    pulls: Vec<Option<f64>>,
    recorder: Recorder,
    /// Where each joint was last told to go.
    goals: Vec<Option<f64>>,
    /// Measured position of each joint of the model.
    joints: Vec<Option<f64>>,
    /// Motor positions of the same moment, in the order of the model's actuators.
    measured: Vec<Option<f64>>,
    notice: Option<String>,
    /// The optional helps for joints that stay unknown.
    helps: Helps,
    /// The most contacts of one run at the table. Only the tests make it smaller.
    touch_contacts: usize,
    /// The weighing of the parts.
    weighing: weigh_state::State,
    /// Positions for each joint of a weighing, and repeats of each speed. Only the tests make
    /// them smaller.
    weigh_positions: usize,
    weigh_repeats: usize,
    mode: Mode,
    started: Instant,
}

type Done = Result<(), String>;

const LOCKED: &str = "Confirm first that the area is clear.";
const LEARNING: &str = "The machine is busy with its own work. Press Stop to end that.";
const NOT_LEARNED: &str = "Learn the machine first.";
/// The arm waits for the ghost arm, but no longer than this.
const LONGEST_PREVIEW: Duration = Duration::from_millis(1500);
/// An arm whose motors moved farther than this (radians) since its plan was asked for needs
/// a new plan.
const SAME_POSE: f64 = 0.03;

impl Arm {
    /// Scans the devices and starts the planner and the camera watch. No motor moves.
    pub fn new(parts: Parts) -> anyhow::Result<Self> {
        let mut bus = parts.bus;
        let count = parts.knowledge.joint_count();
        let motors = bus.scan()?;
        Ok(Self {
            zero: zero_state::Zero::new(motors.iter().any(|motor| motor.counts_position)),
            check: None,
            zero_pause: step_check::PAUSE,
            motors,
            channels: channels::Channels::of(&mut bus)?,
            bus,
            views: parts.cameras.iter().map(|camera| camera.info()).collect(),
            watch: BumpWatch::start(parts.cameras.clone())?,
            cameras: parts.cameras,
            knowledge: parts.knowledge,
            changed: false,
            mover: Mover::default(),
            running: None,
            correction: None,
            slow_network: Default::default(),
            planner: Planner::start()?,
            preview: None,
            learning: None,
            drafts: Drafts::default(),
            bumped: vec![],
            desk: parts.desk,
            plugins: parts.plugins,
            following: parts.following,
            record_pictures: parts.record_pictures,
            hand: parts.hand,
            pulls: vec![None; count],
            recorder: parts.recorder,
            goals: vec![None; count],
            joints: vec![None; count],
            measured: vec![],
            notice: None,
            helps: Helps::default(),
            touch_contacts: table::CONTACTS,
            weighing: Default::default(),
            weigh_positions: 12,
            weigh_repeats: 2,
            mode: Mode::Locked,
            started: Instant::now(),
        })
    }

    /// What the window and other programs need to know that changes seldom.
    pub fn hello(&self) -> Hello {
        let model = &self.knowledge.model;
        let measurable = model.iter().flat_map(Mechanism::measurable_distances);
        Hello {
            model: model.clone(),
            learned: self.knowledge.learned,
            simulated: self.hand.is_some(),
            cameras: self.views.clone(),
            measurable: measurable
                .map(|([a, b], distance)| Measurable {
                    joints: [a.0, b.0],
                    distance,
                })
                .collect(),
            boxes: self.knowledge.boxes.clone(),
            floor: self.knowledge.floor,
            sequence: self.desk.sequence.clone(),
            saved: self.desk.saved(),
            plugins: self.plugins.list(),
            problem: self.desk.problem.clone(),
            outputs: self.channels.outputs.clone(),
            inputs: self.channels.inputs.clone(),
            helps: self.helps.report(
                model.as_ref().filter(|_| self.knowledge.learned),
                self.free_height().is_ok(),
            ),
            weighing: (self.weighing.report.clone())
                .or_else(|| model.as_ref().and_then(crate::weighing::report::held)),
        }
    }

    /// Whether `hello` has something new to say.
    pub fn take_changed(&mut self) -> bool {
        std::mem::take(&mut self.changed) | self.plugins.take_changed()
    }

    /// The next message about the draft, when there is one.
    pub fn take_draft(&mut self) -> Option<protocol::Draft> {
        self.drafts.take_changed()
    }

    /// The newly planned motion for the ghost arm, once.
    pub fn take_preview(&mut self) -> Option<Preview> {
        self.preview.take()
    }

    /// Says why no motion may start now: the machine is learning, is being guided, or the
    /// area is not confirmed clear.
    fn may_move(&self) -> Done {
        if self.learning.is_some() {
            return Err(LEARNING.into());
        }
        match self.mode {
            Mode::Ready => Ok(()),
            Mode::Guiding => Err("End the hand guiding first.".into()),
            Mode::Locked | Mode::Stopped => Err(LOCKED.into()),
        }
    }

    /// Ends every motion that the program wants.
    fn halt(&mut self) {
        self.planner.forget();
        self.mover.stop();
        self.running = None;
        self.correction = None;
        self.end_check(None);
        self.helps.returning = None;
        self.goals.fill(None);
        self.pulls.fill(None);
        self.preview = Some(Preview::default());
    }

    /// The measured joint positions, or an error when a joint does not report.
    fn present(&self) -> Result<Vec<f64>, String> {
        let all: Option<Vec<f64>> = self.joints.iter().copied().collect();
        all.ok_or_else(|| "Not every joint reports its position.".into())
    }

    /// Runs `act` with the model and a collision check of it and its surroundings. Fails
    /// before the machine is learned.
    fn with_scene<T>(&mut self, act: impl FnOnce(&mut Mover, &Scene) -> T) -> Result<T, String> {
        let model = self.knowledge.model.as_ref().ok_or(NOT_LEARNED)?;
        let around = self.knowledge.surroundings();
        let checker = ContactChecker::new(model, &around, clearance(model));
        let scene = Scene {
            model,
            checker: &checker,
        };
        Ok(act(&mut self.mover, &scene))
    }

    /// The present position of every motor.
    fn motor_positions(&self) -> Result<Vec<f64>, String> {
        let mut bus = self.bus.clone();
        self.motors
            .iter()
            .map(|motor| bus.read(&motor.id).ok()?.position)
            .collect::<Option<_>>()
            .ok_or_else(|| "A motor does not report its position.".into())
    }

    /// One step of the control loop: reads the machine, takes over finished work, sends the
    /// next goals (moves motors) and returns the state.
    pub fn cycle(&mut self) -> ArmState {
        let alive = self.bus.say_alive();
        self.note(alive);
        self.follow_mode();
        self.follow_learning();
        self.drafts.publish(Instant::now());
        self.follow_cameras();
        self.read_joints();
        self.follow_planner();
        self.pursue();
        self.follow_correction();
        self.follow_step_check();
        self.follow_helps();
        if let Some(hand) = self.hand.as_ref().filter(|_| self.mode == Mode::Guiding) {
            hand(&self.pulls);
        }
        if self.mode == Mode::Guiding
            && let Ok(positions) = self.motor_positions()
        {
            self.desk.record(&positions);
        }
        self.report()
    }

    /// Takes over the mode of the safety process. A new stop ends every motion and is noted.
    fn follow_mode(&mut self) {
        let (mode, reason) = self.bus.mode();
        if mode == Mode::Stopped && self.mode != Mode::Stopped {
            let reason = reason.unwrap_or_default();
            self.halt();
            self.desk.drop_recording();
            self.recorder.stopped(&reason);
            self.notice = Some(reason);
        }
        self.mode = mode;
    }

    /// Reads the motors and calculates the joint positions from them.
    fn read_joints(&mut self) {
        let Some(model) = &self.knowledge.model else {
            self.joints = vec![];
            return;
        };
        let mut bus = self.bus.clone();
        let mut read = |address: &MotorAddress| {
            let state = bus.read(&MotorId(address.0.clone()));
            state.ok()?.position
        };
        self.measured = model.actuators.iter().map(|a| read(&a.address)).collect();
        let joints = joints_at(model, |motor| measured_at(model, &self.measured, motor));
        self.joints = with_passive(model, joints);
    }

    /// Sends the goals of this cycle to the safety process.
    fn pursue(&mut self) {
        if self.may_move().is_err() || self.mover.is_resting() {
            return;
        }
        let Ok(present) = self.present() else { return };
        let now = self.started.elapsed();
        let seconds = CYCLE.as_secs_f64();
        let cycle = self.with_scene(|mover, scene| mover.cycle(scene, &present, now, seconds));
        let Ok(cycle) = cycle else { return };
        let sent = self.send(&cycle.goals);
        self.note(sent);
        self.goals = cycle.goals;
        if let Some(aim) = cycle.reached {
            self.arrived(aim);
        }
        if let Some(blocked) = cycle.blocked {
            self.notice = Some(blocked.words().into());
        }
        if self.mover.is_resting() {
            if cycle.finished && self.running == Some(Purpose::LookAgain) {
                let model = self.knowledge.model.clone().expect("a motion needs one");
                self.watch.look_again(self.bumped.clone(), model, present);
            }
            if cycle.finished && self.running == Some(Purpose::Help) {
                self.start_look();
            }
            if cycle.finished && self.running == Some(Purpose::Steps) {
                self.at_start();
            }
            self.running = None;
        }
    }

    /// Sends the motor goals that bring the joints to `goals`. Moves motors.
    fn send(&mut self, goals: &[Option<f64>]) -> Result<(), DeviceError> {
        let Some(model) = &self.knowledge.model else {
            return Ok(());
        };
        let here: Vec<f64> = self.joints.iter().map(|j| j.unwrap_or_default()).collect();
        let wanted: Vec<(usize, f64)> = goals
            .iter()
            .enumerate()
            .filter(|(joint, _)| self.joints.get(*joint).is_some_and(Option::is_some))
            .filter_map(|(joint, goal)| Some((joint, (*goal)?)))
            .collect();
        let at = |motor: &MotorAddress| measured_at(model, &self.measured, motor);
        for (motor, position) in MotorDrives::of(model).motor_goals(&wanted, &here, at) {
            let motor = MotorId(motor.0);
            self.recorder.goal(&motor, position);
            self.bus.set_goal(&motor, position)?;
        }
        Ok(())
    }

    /// Gathers the state for the window and records the motor readings.
    fn report(&mut self) -> ArmState {
        let read = self.motors.iter().map(|motor| self.bus.read(&motor.id));
        let motors: Result<Vec<MotorState>, _> = read.collect();
        let motors = motors.unwrap_or_default();
        self.recorder.readings(&motors);
        let present = self.present().ok();
        let model = self.knowledge.model.as_ref();
        let tip = model.zip(present.as_ref()).and_then(|(model, present)| {
            let place = find_tip(model)?.place(model, present)?;
            Some([place.x, place.y, place.z])
        });
        let mut skeletons = match (model, &present) {
            (Some(model), Some(present)) if self.knowledge.learned => {
                skeletons(model, present, &self.views)
            }
            _ => vec![],
        };
        for camera in &self.bumped {
            if let Some(lines) = skeletons.get_mut(*camera) {
                lines.clear();
            }
        }
        let running = self.mover.progress().map(|progress| Running {
            step: (self.running == Some(Purpose::Run)).then_some(progress.step),
            paused: progress.paused,
        });
        let draft = self.draft_pose(&motors);
        ArmState {
            draft,
            joints: self.joints.clone(),
            goals: self.ghost_goals(),
            tips: self.tip_marks(present.as_deref()),
            tip,
            motors,
            mode: self.mode,
            job: self.job(),
            learning: self.learning.as_ref().map(|(_, done)| *done),
            running,
            busy: !self.mover.is_resting()
                || self.planner.is_busy()
                || self.watch.is_looking()
                || self.zero.looking.is_some()
                || self.is_checking(),
            bumped: self.bumped.clone(),
            notice: self.notice.clone(),
            start_check: self.zero.report(),
            skeletons,
            outputs: self.channels.values(&self.bus),
            readings: self.channels.readings(&mut self.bus),
        }
    }

    /// Stops and tells the user when a device fails.
    fn note(&mut self, result: Result<(), DeviceError>) {
        if let Err(error) = result {
            self.mode = Mode::Stopped;
            self.notice = Some(error.to_string());
        }
    }
}
