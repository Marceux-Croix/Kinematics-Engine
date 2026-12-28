//! Runs 50 times a second: passes goals to the safety process, follows the
//! learning and publishes the state of the arm.

use crate::{
    learning::{self, Learning, News},
    overlay::skeletons,
    pictures::SharedCamera,
    protocol::{ArmState, FromWindow, Hello},
    record::Recorder,
};
use device::{Camera, CameraInfo, DeviceError, MotorBus, MotorId, MotorInfo, MotorState};
use mechanism::{JointId, Mechanism, MotorAddress};
use motion::{find_tip, point_under_pixel, reach_point};
use safety::{GuardedBus, messages::Mode};
use std::{
    sync::mpsc,
    thread,
    time::{Duration, Instant},
};
use tokio::sync::watch;

const CYCLE: Duration = Duration::from_millis(20);
/// A goal this close to the joint has been reached.
const ARRIVED: f64 = 0.004;

#[derive(Clone)]
pub struct Control {
    pub hello: watch::Receiver<Hello>,
    pub state: watch::Receiver<ArmState>,
    pub commands: mpsc::Sender<FromWindow>,
}

pub fn start(
    mut bus: GuardedBus,
    cameras: Vec<SharedCamera>,
    model: Option<Mechanism>,
    recorder: Recorder,
) -> anyhow::Result<Control> {
    let motors = bus.scan()?;
    let mut arm = Arm::new(bus, motors, cameras, model, recorder);
    let (tell_hello, hello) = watch::channel(arm.hello());
    let (tell_state, state) = watch::channel(arm.cycle());
    let (commands, received) = mpsc::channel();
    thread::Builder::new()
        .name("control".into())
        .spawn(move || {
            let mut next = Instant::now();
            loop {
                for command in received.try_iter() {
                    arm.obey(command);
                }
                let state = arm.cycle();
                if std::mem::take(&mut arm.model_changed) {
                    tell_hello.send_replace(arm.hello());
                }
                if tell_state.send(state).is_err() {
                    return;
                }
                next = (next + CYCLE).max(Instant::now());
                thread::sleep(next - Instant::now());
            }
        })?;
    Ok(Control {
        hello,
        state,
        commands,
    })
}

struct Arm {
    bus: GuardedBus,
    motors: Vec<MotorInfo>,
    cameras: Vec<SharedCamera>,
    views: Vec<CameraInfo>,
    model: Option<Mechanism>,
    learned: bool,
    model_changed: bool,
    goals: Vec<Option<f64>>,
    learning: Option<(Learning, f64)>,
    notice: Option<String>,
    mode: Mode,
    recorder: Recorder,
}

impl Arm {
    fn new(
        bus: GuardedBus,
        motors: Vec<MotorInfo>,
        cameras: Vec<SharedCamera>,
        model: Option<Mechanism>,
        recorder: Recorder,
    ) -> Self {
        Self {
            bus,
            motors,
            views: cameras.iter().map(|camera| camera.info()).collect(),
            cameras,
            goals: vec![None; model.as_ref().map_or(0, |model| model.joints.len())],
            model,
            learned: false,
            model_changed: false,
            learning: None,
            notice: None,
            mode: Mode::Locked,
            recorder,
        }
    }

    fn hello(&self) -> Hello {
        Hello {
            model: self.model.clone(),
            learned: self.learned,
            cameras: self.views.clone(),
        }
    }

    fn obey(&mut self, command: FromWindow) {
        let result = match command {
            FromWindow::SetJoint { joint, position } => {
                self.set_joint(joint, position);
                Ok(())
            }
            FromWindow::Click { camera, at } => {
                self.move_tip_to(camera, at);
                Ok(())
            }
            FromWindow::Learn => {
                self.learn();
                Ok(())
            }
            FromWindow::Stop => {
                self.goals.fill(None);
                if let Some((learning, _)) = self.learning.take() {
                    learning.cancel();
                }
                self.bus.stop()
            }
            FromWindow::AreaIsClear => {
                self.notice = None;
                self.bus.area_is_clear()
            }
        };
        self.note(result);
    }

    fn may_move(&self) -> bool {
        self.mode == Mode::Ready && self.learning.is_none()
    }

    /// Ignores goals while the arm may not move, and keeps goals in the range.
    fn set_joint(&mut self, joint: usize, position: f64) {
        let range = self
            .model
            .as_ref()
            .and_then(|model| model.joints.get(joint));
        if let Some([low, high]) = range.map(|joint| joint.range.value)
            && self.may_move()
            && position.is_finite()
        {
            self.goals[joint] = Some(position.clamp(low, high));
        }
    }

    /// Moves the tip toward a clicked place, as far from the camera as it is now.
    fn move_tip_to(&mut self, camera: usize, at: [f64; 2]) {
        let Some(model) = self
            .model
            .as_ref()
            .filter(|_| self.learned && self.may_move())
        else {
            return;
        };
        let present: Option<Vec<f64>> = self.positions().into_iter().collect();
        let plan = || {
            let present = present?;
            let view = self.views.get(camera)?;
            let pixel = [
                at[0] * f64::from(view.width),
                at[1] * f64::from(view.height),
            ];
            let tip = find_tip(model)?;
            let place = tip.place(model, &present)?;
            let target = point_under_pixel(model.cameras.get(camera)?, pixel, &place)?;
            let reached = reach_point(model, &tip, &target, &present)?;
            Some((reached, place.coords.norm()))
        };
        match plan() {
            Some((reached, size)) if reached.miss < 0.02 * size => {
                self.notice = None;
                self.goals = reached.positions.into_iter().map(Some).collect();
            }
            _ => {
                self.notice = Some("The arm cannot reach that point yet.".into());
            }
        }
    }

    fn learn(&mut self) {
        if !self.may_move() {
            return;
        }
        self.goals.fill(None);
        self.notice = None;
        let cameras = self.cameras.iter().cloned();
        let cameras = cameras.map(|camera| Box::new(camera) as Box<dyn Camera>);
        let learning = learning::start(self.bus.clone(), cameras.collect());
        self.learning = Some((learning, 0.0));
    }

    fn follow_learning(&mut self) {
        let Some((learning, done)) = &mut self.learning else {
            return;
        };
        let mut end = None;
        for item in learning.news.try_iter() {
            match item {
                News::Progress(share) => *done = share,
                News::Learned(model) => end = Some(Ok(model)),
                News::Failed(reason) => end = Some(Err(reason)),
            }
        }
        match end {
            None => return,
            Some(Ok(model)) => {
                let text = serde_json::to_value(&model).unwrap_or_default();
                self.recorder.result("estimator", text);
                self.notice = doubts(&model);
                self.goals = vec![None; model.joints.len()];
                self.model = Some(*model);
                self.learned = true;
                self.model_changed = true;
            }
            Some(Err(reason)) => {
                self.notice = Some(format!("Learning ended early: {reason}."));
            }
        }
        self.learning = None;
    }

    fn positions(&self) -> Vec<Option<f64>> {
        let Some(model) = &self.model else {
            return vec![];
        };
        let mut bus = self.bus.clone();
        let mut position_of =
            |motor: &MotorAddress| bus.read(&MotorId(motor.0.clone())).ok()?.position;
        let known: Vec<_> = model
            .actuators
            .iter()
            .map(|a| position_of(&a.address))
            .collect();
        let look_up = |motor: &MotorAddress| {
            known[model.actuators.iter().position(|a| a.address == *motor)?]
        };
        (0..model.joints.len())
            .map(|joint| model.actuation.joint_position(JointId(joint), look_up))
            .collect()
    }

    fn cycle(&mut self) -> ArmState {
        let alive = self.bus.say_alive();
        self.note(alive);
        let (mode, reason) = self.bus.mode();
        if mode == Mode::Stopped && self.mode != Mode::Stopped {
            let reason = reason.unwrap_or_default();
            self.goals.fill(None);
            self.recorder.stopped(&reason);
            self.notice = Some(reason);
        }
        self.mode = mode;
        self.follow_learning();

        let joints = self.positions();
        self.pursue(&joints);
        let read: Result<Vec<MotorState>, _> = self
            .motors
            .iter()
            .map(|motor| self.bus.read(&motor.id))
            .collect();
        let motors = read.unwrap_or_default();
        self.recorder.readings(&motors);
        let present: Option<Vec<f64>> = joints.iter().copied().collect();
        let skeletons = match (&self.model, present) {
            (Some(model), Some(present)) if self.learned => skeletons(model, &present, &self.views),
            _ => vec![],
        };
        ArmState {
            joints,
            goals: self.goals.clone(),
            motors,
            mode: self.mode,
            learning: self.learning.as_ref().map(|(_, done)| *done),
            notice: self.notice.clone(),
            skeletons,
        }
    }

    /// Repeats each goal until the joint arrives, because the safety process
    /// allows only a short step at a time.
    fn pursue(&mut self, joints: &[Option<f64>]) {
        if !self.may_move() {
            return;
        }
        let mut result = Ok(());
        for (joint, goal) in self.goals.iter().enumerate() {
            let (Some(goal), Some(model)) = (*goal, &self.model) else {
                continue;
            };
            let arrived = joints[joint].is_some_and(|here| (here - goal).abs() < ARRIVED);
            let asked = model.actuation.motor_goal(JointId(joint), goal);
            if let Some((motor, position)) = asked.filter(|_| !arrived) {
                let motor = MotorId(motor.0);
                self.recorder.goal(&motor, position);
                result = result.and(self.bus.set_goal(&motor, position));
            }
        }
        self.note(result);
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
            let reason = joint
                .axis
                .reason
                .as_deref()
                .unwrap_or("no reason was given");
            format!("I am not sure of {}: {reason}.", joint.name)
        })
        .collect();
    (!words.is_empty()).then(|| words.join(" "))
}
