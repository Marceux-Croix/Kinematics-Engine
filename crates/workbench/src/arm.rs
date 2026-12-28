//! The arm as the workbench sees it: decides what each command may do, and brings
//! motors, model, motion and learning together in each cycle.

use crate::{
    bumps::BumpWatch,
    control::CYCLE,
    desk::Desk,
    devices::Hand,
    knowledge::{Knowledge, clearance, joints_at},
    learning::{self, Learning, News, Setup},
    overlay::skeletons,
    pictures::SharedCamera,
    planning::{Job, Plan, Planner, Purpose},
    plugin_desk::PluginDesk,
    record::Recorder,
};
use control::{Jog, Mover, Scene};
use device::{Camera, CameraInfo, DeviceError, MotorBus, MotorId, MotorInfo, MotorState};
use mechanism::{Gripper, JointId, Learned, Mechanism, MotorAddress};
use motion::{ContactChecker, find_tip, point_under_pixel};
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
    /// Whether the pictures of a learning run go to the session record.
    pub record_pictures: bool,
    /// Only a simulated arm has one.
    pub hand: Option<Hand>,
}

pub struct Arm {
    bus: GuardedBus,
    motors: Vec<MotorInfo>,
    cameras: Vec<SharedCamera>,
    views: Vec<CameraInfo>,
    knowledge: Knowledge,
    changed: bool,
    mover: Mover,
    running: Option<Purpose>,
    planner: Planner,
    preview: Option<Preview>,
    learning: Option<(Learning, f64)>,
    watch: BumpWatch,
    bumped: Vec<usize>,
    desk: Desk,
    plugins: PluginDesk,
    record_pictures: bool,
    hand: Option<Hand>,
    pulls: Vec<Option<f64>>,
    recorder: Recorder,
    goals: Vec<Option<f64>>,
    joints: Vec<Option<f64>>,
    notice: Option<String>,
    mode: Mode,
    started: Instant,
}

type Done = Result<(), String>;

const LOCKED: &str = "Confirm first that the area is clear.";
const LEARNING: &str = "The arm is learning. Press Stop to end that.";
const NOT_LEARNED: &str = "Learn the arm first.";
/// The arm waits for the ghost arm, but no longer than this.
const LONGEST_PREVIEW: Duration = Duration::from_millis(1500);
/// An arm that moved farther than this (radians) since its plan was asked for needs
/// a new plan.
const SAME_POSE: f64 = 0.03;

impl Arm {
    pub fn new(parts: Parts) -> anyhow::Result<Self> {
        let mut bus = parts.bus;
        let count = parts.knowledge.joint_count();
        Ok(Self {
            motors: bus.scan()?,
            bus,
            views: parts.cameras.iter().map(|camera| camera.info()).collect(),
            watch: BumpWatch::start(parts.cameras.clone())?,
            cameras: parts.cameras,
            knowledge: parts.knowledge,
            changed: false,
            mover: Mover::default(),
            running: None,
            planner: Planner::start()?,
            preview: None,
            learning: None,
            bumped: vec![],
            desk: parts.desk,
            plugins: parts.plugins,
            record_pictures: parts.record_pictures,
            hand: parts.hand,
            pulls: vec![None; count],
            recorder: parts.recorder,
            goals: vec![None; count],
            joints: vec![None; count],
            notice: None,
            mode: Mode::Locked,
            started: Instant::now(),
        })
    }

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
        }
    }

    /// Whether `hello` has something new to say.
    pub fn take_changed(&mut self) -> bool {
        std::mem::take(&mut self.changed) | self.plugins.take_changed()
    }

    pub fn take_preview(&mut self) -> Option<Preview> {
        self.preview.take()
    }

    pub fn obey(&mut self, command: Command) -> Done {
        match command {
            Command::AreaIsClear => {
                self.notice = None;
                self.bus.area_is_clear().map_err(|e| e.to_string())
            }
            Command::Stop => self.stop(),
            Command::Learn => self.learn(),
            Command::LookAgain => self.look_again(),
            Command::SetJoint { joint, position } => {
                self.may_move()?;
                self.with_scene(|mover, scene| mover.drag(scene, joint, position))
            }
            Command::Click { camera, at } => {
                let place = self.clicked(camera, at)?;
                self.go(Action::Tip { place })
            }
            Command::MoveTip { place } => self.go(Action::Tip { place }),
            Command::JogJoint { joint, speed } => self.jog(Jog::Joint { joint, speed }),
            Command::JogTip { direction } => self.jog(Jog::Tip { direction }),
            Command::EndJog => {
                if !self.mover.is_resting() {
                    self.mover.end_jog();
                    self.hold_here();
                }
                Ok(())
            }
            Command::Gripper { open } => self.go(Action::Gripper { open }),
            Command::SetGripper {
                joint,
                open,
                closed,
            } => self.set_gripper(joint, open, closed),
            Command::SetLength {
                joints,
                millimeters,
            } => {
                let model = self.knowledge.model.as_mut().ok_or(NOT_LEARNED)?;
                self.changed = true;
                model
                    .set_measured(joints.map(JointId), millimeters)
                    .map_err(|error| error.to_string())
            }
            Command::SetBoxes { boxes } => {
                if !boxes
                    .as_flattened()
                    .as_flattened()
                    .iter()
                    .all(|v| v.is_finite())
                {
                    return Err("The corners of a box must be numbers.".into());
                }
                self.knowledge.boxes = boxes;
                self.desk.problem = None;
                self.changed = true;
                Ok(())
            }
            Command::AddStep { name, tip } => self.add_step(name, tip),
            Command::SetSequence { sequence } => {
                self.not_running()?;
                self.desk.replace(sequence);
                self.changed = true;
                Ok(())
            }
            Command::SaveSequence => {
                self.changed = true;
                self.desk.save()
            }
            Command::OpenSequence { name } => {
                self.not_running()?;
                self.changed = true;
                self.desk.open(&name)
            }
            Command::CheckSequence => {
                if !self.mover.is_resting() || self.learning.is_some() {
                    return Err("Wait until the arm rests.".into());
                }
                self.plan(Purpose::Check, self.desk.sequence.clone())
            }
            Command::RunSequence { area_is_clear } => {
                if !area_is_clear {
                    return Err(LOCKED.into());
                }
                self.may_move()?;
                self.plan(Purpose::Run, self.desk.sequence.clone())
            }
            Command::Pause { paused } => {
                self.mover.pause(paused);
                Ok(())
            }
            Command::Guide => self.guide(),
            Command::EndGuide => self.end_guide(),
            Command::UsePlugin { kind, name } => {
                if self.learning.is_some() {
                    return Err(LEARNING.into());
                }
                match name {
                    Some(name) => self.plugins.take(kind, &name),
                    None => {
                        self.plugins.put_away(kind);
                        Ok(())
                    }
                }
            }
            Command::SwapPlugin { kind } => self.plugins.swap(kind),
            Command::SetControl {
                kind,
                control,
                value,
            } => self.plugins.set(kind, &control, value),
            Command::SimulatedHand { joint, position } => {
                let pull = self.pulls.get_mut(joint).filter(|_| self.hand.is_some());
                *pull.ok_or("This arm has no simulated hand.")? = position;
                Ok(())
            }
        }
    }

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

    fn not_running(&self) -> Done {
        if self.running == Some(Purpose::Run) {
            return Err("Stop the sequence before you change it.".into());
        }
        Ok(())
    }

    fn stop(&mut self) -> Done {
        self.halt();
        self.desk.drop_recording();
        if let Some((learning, _)) = self.learning.take() {
            learning.cancel();
        }
        self.bus.stop().map_err(|error| error.to_string())
    }

    /// Ends every motion that the program wants.
    fn halt(&mut self) {
        self.planner.forget();
        self.mover.stop();
        self.running = None;
        self.goals.fill(None);
        self.pulls.fill(None);
        self.preview = Some(Preview::default());
    }

    fn present(&self) -> Result<Vec<f64>, String> {
        let all: Option<Vec<f64>> = self.joints.iter().copied().collect();
        all.ok_or_else(|| "Not every joint reports its position.".into())
    }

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

    /// Plans one step on its own and then does it.
    fn go(&mut self, action: Action) -> Done {
        self.may_move()?;
        let model = self.knowledge.model.as_ref().ok_or(NOT_LEARNED)?;
        let sequence = Sequence {
            name: String::new(),
            model: fingerprint(model),
            steps: vec![Step {
                name: String::new(),
                action,
            }],
        };
        self.plan(Purpose::Move, sequence)
    }

    fn plan(&mut self, purpose: Purpose, sequence: Sequence) -> Done {
        if self.planner.is_busy() || self.running == Some(Purpose::Run) {
            return Err("The arm is still busy with the last command.".into());
        }
        let present = self.present()?;
        let model = self.knowledge.model.clone().ok_or(NOT_LEARNED)?;
        self.notice = None;
        self.planner.ask(Job {
            purpose,
            sequence,
            model,
            surroundings: self.knowledge.surroundings(),
            present,
        });
        Ok(())
    }

    fn follow_planner(&mut self) {
        let Some(plan) = self.planner.finished() else {
            return;
        };
        let Plan {
            purpose,
            start,
            result,
        } = plan;
        let of_sequence = matches!(purpose, Purpose::Run | Purpose::Check);
        let (legs, preview) = match result {
            Ok(planned) => planned,
            Err(problem) => {
                if of_sequence {
                    self.desk.problem = Some((problem.step, problem.reason.clone()));
                    self.changed = true;
                    self.notice = Some(format!("{}.", capital(&problem.to_string())));
                } else {
                    self.notice = Some(format!("{}.", capital(&problem.reason)));
                }
                return;
            }
        };
        if of_sequence {
            self.desk.problem = None;
            self.changed = true;
        }
        let wait = match purpose {
            Purpose::Move => Duration::from_secs_f64(preview.seconds).min(LONGEST_PREVIEW),
            Purpose::Run | Purpose::LookAgain | Purpose::Check => Duration::ZERO,
        };
        if purpose != Purpose::Run {
            self.preview = Some(preview);
        }
        if purpose == Purpose::Check {
            self.notice = Some("Every step is possible.".into());
            return;
        }
        let Ok(present) = self.present() else { return };
        let moved = present
            .iter()
            .zip(&start)
            .any(|(a, b)| (a - b).abs() > SAME_POSE);
        if self.may_move().is_err() || moved {
            self.notice = Some("The arm moved meanwhile. Ask again.".into());
            return;
        }
        self.mover.run(legs, wait, &present);
        self.running = Some(purpose);
    }

    /// The place in space of a click, as far from the camera as the tip is now.
    fn clicked(&self, camera: usize, at: [f64; 2]) -> Result<[f64; 3], String> {
        let model = self.knowledge.model.as_ref();
        let model = model
            .filter(|_| self.knowledge.learned)
            .ok_or(NOT_LEARNED)?;
        if self.bumped.contains(&camera) {
            return Err("This camera was moved. Press Look again.".into());
        }
        let present = self.present()?;
        let place = || {
            let view = self.views.get(camera)?;
            let pixel = [
                at[0] * f64::from(view.width),
                at[1] * f64::from(view.height),
            ];
            let eye = model
                .cameras
                .get(camera)
                .filter(|eye| eye.pose.is_known())?;
            let tip = find_tip(model)?.place(model, &present)?;
            point_under_pixel(eye, pixel, &tip)
        };
        let place = place().ok_or("This camera does not see the arm well enough.")?;
        Ok([place.x, place.y, place.z])
    }

    fn jog(&mut self, wanted: Jog) -> Done {
        self.may_move()?;
        if self.running.is_some() {
            return Err("The arm is still busy with the last command.".into());
        }
        if self.knowledge.model.is_none() {
            return Err(NOT_LEARNED.into());
        }
        let present = self.present()?;
        self.mover.jog(wanted, &present, self.started.elapsed());
        Ok(())
    }

    fn hold_here(&mut self) {
        self.goals.clone_from(&self.joints);
        let goals = self.goals.clone();
        let sent = self.send(&goals);
        self.note(sent);
    }

    fn set_gripper(&mut self, joint: Option<usize>, open: f64, closed: f64) -> Done {
        self.not_running()?;
        let model = self.knowledge.model.as_mut().ok_or(NOT_LEARNED)?;
        let gripper = match joint {
            None => None,
            Some(index) => {
                let joint = model.joints.get(index).ok_or("There is no such joint.")?;
                let [low, high] = joint.range.value;
                let inside = |v: f64| v.is_finite() && (low..=high).contains(&v);
                if !inside(open) || !inside(closed) {
                    return Err("The gripper cannot turn that far.".into());
                }
                Some(Gripper {
                    joint: JointId(index),
                    open,
                    closed,
                })
            }
        };
        model.gripper = gripper;
        self.changed = true;
        Ok(())
    }

    fn add_step(&mut self, name: Option<String>, tip: bool) -> Done {
        self.not_running()?;
        let model = self.knowledge.model.as_ref().ok_or(NOT_LEARNED)?;
        let present = self.present()?;
        let action = if tip {
            let place = find_tip(model).and_then(|tip| tip.place(model, &present));
            let place = place.ok_or(NOT_LEARNED)?;
            Action::Tip {
                place: [place.x, place.y, place.z],
            }
        } else {
            let motors = self.motors.iter().zip(self.motor_positions()?);
            Action::Pose {
                motors: motors.map(|(m, p)| (m.id.0.clone(), p)).collect(),
            }
        };
        let model = fingerprint(model);
        self.changed = true;
        self.desk.add(name, action, &model)
    }

    fn motor_positions(&self) -> Result<Vec<f64>, String> {
        let mut bus = self.bus.clone();
        self.motors
            .iter()
            .map(|motor| bus.read(&motor.id).ok()?.position)
            .collect::<Option<_>>()
            .ok_or_else(|| "A motor does not report its position.".into())
    }

    fn guide(&mut self) -> Done {
        self.may_move()?;
        if !self.mover.is_resting() || self.planner.is_busy() {
            return Err("Wait until the arm rests.".into());
        }
        self.goals.fill(None);
        let motors = self.motors.iter().map(|motor| motor.id.0.clone());
        self.desk.start_recording(motors.collect());
        self.bus.guide().map_err(|error| error.to_string())
    }

    fn end_guide(&mut self) -> Done {
        if !self.desk.is_recording() {
            return Err("Nobody guides the arm.".into());
        }
        self.pulls.fill(None);
        self.bus.end_guide().map_err(|error| error.to_string())?;
        let model = self.knowledge.model.as_ref().map(fingerprint);
        self.changed = true;
        self.desk.end_recording(&model.unwrap_or_default())
    }

    fn learn(&mut self) -> Done {
        self.may_move()?;
        self.halt();
        self.notice = None;
        self.watch.watch(false);
        let cameras = self.cameras.iter().cloned();
        let cameras = cameras.map(|camera| Box::new(camera) as Box<dyn Camera>);
        let blocks = if self.knowledge.learned {
            // The boxes belong to the old model.
            self.knowledge.boxes.clear();
            vec![]
        } else {
            self.knowledge.surroundings().blocks
        };
        let learning = learning::start(Setup {
            bus: self.bus.clone(),
            cameras: cameras.collect(),
            blocks,
            plugins: self.plugins.clone(),
            record_pictures: self.record_pictures,
        });
        self.learning = Some((learning, 0.0));
        Ok(())
    }

    fn follow_learning(&mut self) {
        let Some((learning, _)) = &self.learning else {
            return;
        };
        let news: Vec<News> = learning.news.try_iter().collect();
        for item in news {
            match item {
                News::Progress(share) => {
                    if let Some((_, done)) = &mut self.learning {
                        *done = share;
                    }
                }
                News::Learned(lesson) => {
                    self.recorder.model("estimator", &lesson.model);
                    self.notice = doubts(&lesson.model);
                    self.watch.learned(lesson.steady);
                    self.knowledge = Knowledge {
                        learned: true,
                        boxes: vec![],
                        floor: lesson.floor,
                        reference: lesson.reference,
                        model: None,
                    };
                    self.set_model(lesson.model);
                    self.bumped.clear();
                }
                News::Limits(model, floor) => {
                    self.recorder.model("limits", &model);
                    self.knowledge.floor = floor;
                    self.set_model(*model);
                }
                News::Remark(words) => self.notice = Some(words),
                News::Watched(motors) => self.recorder.looks(&motors),
                News::Picture(camera, frame) => self.recorder.picture(camera, &frame),
                News::Done => self.learning = None,
                News::Failed(reason) => {
                    self.notice = Some(format!("Learning ended early: {reason}."));
                    self.learning = None;
                }
            }
        }
    }

    fn set_model(&mut self, model: Mechanism) {
        let count = model.joints.len();
        self.goals = vec![None; count];
        self.pulls = vec![None; count];
        self.knowledge.model = Some(model);
        self.changed = true;
    }

    fn look_again(&mut self) -> Done {
        self.may_move()?;
        if self.bumped.is_empty() {
            return Err("No camera was moved.".into());
        }
        let reference = self.knowledge.reference.iter();
        let named = self.motors.iter().zip(reference);
        let action = Action::Pose {
            motors: named.map(|(m, p)| (m.id.0.clone(), *p)).collect(),
        };
        let sequence = Sequence {
            name: String::new(),
            model: String::new(),
            steps: vec![Step {
                name: String::new(),
                action,
            }],
        };
        self.plan(Purpose::LookAgain, sequence)
    }

    fn follow_cameras(&mut self) {
        let resting = self.mover.is_resting() && self.mode != Mode::Guiding;
        let idle = resting && self.learning.is_none() && !self.watch.is_looking();
        self.watch.watch(self.knowledge.learned && idle);
        while let Some(camera) = self.watch.news() {
            if !self.bumped.contains(&camera) && self.learning.is_none() {
                self.bumped.push(camera);
                let name = &self.views[camera].name;
                self.notice = Some(format!(
                    "The {name} camera was moved or covered. The arm model is still good."
                ));
            }
        }
        match self.watch.found() {
            None => {}
            Some(Ok(cameras)) => {
                if let Some(model) = &mut self.knowledge.model {
                    for (index, camera) in cameras {
                        model.cameras[index] = camera;
                    }
                }
                self.bumped.clear();
                self.changed = true;
                self.notice = Some("The camera's new place is known.".into());
            }
            Some(Err(reason)) => self.notice = Some(capital(&reason)),
        }
    }

    pub fn cycle(&mut self) -> ArmState {
        let alive = self.bus.say_alive();
        self.note(alive);
        self.follow_mode();
        self.follow_learning();
        self.follow_cameras();
        self.joints = self.read_joints();
        self.follow_planner();
        self.pursue();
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

    fn read_joints(&self) -> Vec<Option<f64>> {
        let Some(model) = &self.knowledge.model else {
            return vec![];
        };
        let mut bus = self.bus.clone();
        let mut read = |address: &MotorAddress| {
            let state = bus.read(&MotorId(address.0.clone()));
            state.ok()?.position
        };
        let known: Vec<_> = model.actuators.iter().map(|a| read(&a.address)).collect();
        joints_at(model, |motor| {
            known[model.actuators.iter().position(|a| a.address == *motor)?]
        })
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
        if let Some(blocked) = cycle.blocked {
            self.notice = Some(blocked.words().into());
        }
        if self.mover.is_resting() {
            if cycle.finished && self.running == Some(Purpose::LookAgain) {
                let model = self.knowledge.model.clone().expect("a motion needs one");
                self.watch.look_again(self.bumped.clone(), model, present);
            }
            self.running = None;
        }
    }

    fn send(&mut self, goals: &[Option<f64>]) -> Result<(), DeviceError> {
        let Some(model) = &self.knowledge.model else {
            return Ok(());
        };
        for (joint, goal) in goals.iter().enumerate() {
            let asked = goal.and_then(|goal| model.actuation.motor_goal(JointId(joint), goal));
            if let Some((motor, position)) = asked {
                let motor = MotorId(motor.0);
                self.recorder.goal(&motor, position);
                self.bus.set_goal(&motor, position)?;
            }
        }
        Ok(())
    }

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
        ArmState {
            joints: self.joints.clone(),
            goals: self.goals.clone(),
            tip,
            motors,
            mode: self.mode,
            learning: self.learning.as_ref().map(|(_, done)| *done),
            running,
            busy: !self.mover.is_resting() || self.planner.is_busy() || self.watch.is_looking(),
            bumped: self.bumped.clone(),
            notice: self.notice.clone(),
            skeletons,
        }
    }

    fn note(&mut self, result: Result<(), DeviceError>) {
        if let Err(error) = result {
            self.mode = Mode::Stopped;
            self.notice = Some(error.to_string());
        }
    }
}

/// Names the joints that the program is not sure of, with the reason.
fn doubts(model: &Mechanism) -> Option<String> {
    let unsure = model.joints.iter().filter(|joint| !joint.axis.is_known());
    let words: Vec<String> = unsure
        .map(|joint| {
            let Learned { reason, .. } = &joint.axis;
            let reason = reason.as_deref().unwrap_or("no reason was given");
            format!("I am not sure of {}: {reason}.", joint.name)
        })
        .collect();
    (!words.is_empty()).then(|| words.join(" "))
}

fn capital(words: &str) -> String {
    let mut letters = words.chars();
    let first = letters.next().into_iter().flat_map(char::to_uppercase);
    first.chain(letters).collect()
}
