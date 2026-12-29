//! Runs the learning beside the control loop: first the joints, then their limits.

use crate::{
    knowledge::{clearance, joints_at, lowest},
    plugin_desk::PluginDesk,
    recorded_camera::RecordedCamera,
};
use device::{Camera, DeviceError, Frame, MotorBus, MotorId, MotorInfo, MotorState};
use estimator::{find_structure, fit, to_mechanism};
use learner::{End, Explorer, InformedExplorer, Open, Plan, ProbePlan, Prober, Tools, watch_arm};
use mechanism::{JointId, Learned, Mechanism, MotorAddress};
use motion::{Block, ContactChecker, Surroundings};
use plugins::{PluginExplorer, PluginTracker};
use protocol::PluginKind;
use safety::{GuardedBus, messages::Mode};
use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    thread,
    time::{Duration, Instant},
};
use vision::{ClassicTracker, Steady, Tracker};

/// Usual error of the point tracker, in pixels.
const TRACKING_NOISE: f64 = 0.4;
/// An explorer plugin can choose this many poses, so that it cannot go on forever.
const MOST_PLUGIN_POSES: usize = 14;
/// Shares of the progress display for watching the arm and for the solution.
const WATCHING: f64 = 0.6;
const SOLVING: f64 = 0.05;

/// The learned arm, before its limits are known.
pub struct Lesson {
    pub model: Mechanism,
    /// The first picture of each camera.
    pub steady: Vec<Steady>,
    /// Motor positions in the first pictures.
    pub reference: Vec<f64>,
    pub floor: Option<f64>,
}

pub enum News {
    /// Share that is done, from 0 to 1.
    Progress(f64),
    Learned(Box<Lesson>),
    /// The same model with measured limits, and the lowest place reached.
    Limits(Box<Mechanism>, Option<f64>),
    /// Something that the user should know.
    Remark(String),
    /// Motor positions of every look, for the session record.
    Watched(Vec<Vec<f64>>),
    Picture(usize, Frame),
    Done,
    Failed(String),
}

/// A learning run. It ends early when `cancel` is called.
pub struct Learning {
    pub news: mpsc::Receiver<News>,
    cancelled: Arc<AtomicBool>,
}

impl Learning {
    pub fn cancel(&self) {
        self.cancelled.store(true, Ordering::SeqCst);
    }
}

/// The guarded motors, until the learning is cancelled.
struct Cancellable {
    bus: GuardedBus,
    cancelled: Arc<AtomicBool>,
    /// While limits are searched, an arm that was stopped must not look like an arm
    /// at the end of its travel.
    needs_ready: bool,
}

impl Cancellable {
    fn check(&self) -> Result<(), DeviceError> {
        if self.cancelled.load(Ordering::SeqCst) {
            return Err(DeviceError::Lost("learning was cancelled".into()));
        }
        if self.needs_ready && self.bus.mode().0 != Mode::Ready {
            return Err(DeviceError::Lost("the machine was stopped".into()));
        }
        Ok(())
    }
}

impl MotorBus for Cancellable {
    fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
        self.bus.scan()
    }
    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
        self.check()?;
        self.bus.read(id)
    }
    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError> {
        self.check()?;
        self.bus.set_goal(id, position)
    }
    fn set_caps(&mut self, id: &MotorId, speed: f64, torque: f64) -> Result<(), DeviceError> {
        self.bus.set_caps(id, speed, torque)
    }
    fn set_torque(&mut self, id: &MotorId, on: bool) -> Result<(), DeviceError> {
        self.bus.set_torque(id, on)
    }
}

/// What a learning run works with.
pub struct Setup {
    pub bus: GuardedBus,
    pub cameras: Vec<Box<dyn Camera>>,
    pub blocks: Vec<Block>,
    pub plugins: PluginDesk,
    /// Whether the pictures go to the session record.
    pub record_pictures: bool,
}

pub fn start(setup: Setup) -> Learning {
    let (tell, news) = mpsc::channel();
    let cancelled = Arc::<AtomicBool>::default();
    let bus = Cancellable {
        bus: setup.bus,
        cancelled: Arc::clone(&cancelled),
        needs_ready: false,
    };
    let mut cameras = setup.cameras;
    if setup.record_pictures {
        let all = cameras.into_iter().enumerate();
        cameras = all
            .map(|(index, camera)| recorded(index, camera, tell.clone()))
            .collect();
    }
    let (blocks, plugins) = (setup.blocks, setup.plugins);
    thread::spawn(move || {
        let end = match learn(bus, cameras, blocks, &plugins, &tell) {
            Ok(()) => News::Done,
            Err(error) => News::Failed(error.to_string()),
        };
        let _ = tell.send(end);
    });
    Learning { news, cancelled }
}

fn learn(
    mut bus: Cancellable,
    mut cameras: Vec<Box<dyn Camera>>,
    blocks: Vec<Block>,
    plugins: &PluginDesk,
    tell: &mpsc::Sender<News>,
) -> anyhow::Result<()> {
    let one_camera = cameras.len() == 1;
    let progress = |done| {
        let _ = tell.send(News::Progress(done));
    };
    let motors: Vec<MotorInfo> = bus.scan()?;
    let motors: Vec<_> = motors.into_iter().filter(|m| m.reports_position).collect();
    let tracker_slot = plugins.slot(PluginKind::Tracker);
    let tracker_fault = Arc::<Mutex<Option<String>>>::default();
    if tracker_slot.is_some() && !one_camera {
        let words = "A tracker plugin works with one camera only. The built-in tracker is used.";
        let _ = tell.send(News::Remark(words.into()));
    }
    // One tracker plugin follows the points of one camera.
    let tracker = || -> Box<dyn Tracker> {
        match &tracker_slot {
            Some(slot) if one_camera => {
                Box::new(PluginTracker::new(slot.clone(), tracker_fault.clone()))
            }
            _ => Box::<ClassicTracker>::default(),
        }
    };
    let mut built_in = InformedExplorer::new(TRACKING_NOISE, 1);
    let explorer_slot = plugins.slot(PluginKind::Explorer);
    let mut from_plugin = explorer_slot.map(|slot| PluginExplorer {
        slot,
        reserve: &mut built_in,
        most: MOST_PLUGIN_POSES,
        fault: None,
    });
    let mut own = InformedExplorer::new(TRACKING_NOISE, 1);
    let explorer: &mut dyn Explorer = match &mut from_plugin {
        Some(plugin) => plugin,
        None => &mut own,
    };
    let tools = Tools {
        bus: &mut bus,
        cameras: &mut cameras,
        wait: &mut thread::sleep,
        tracker: &tracker,
        explorer,
        progress: &mut |done| progress(WATCHING * done),
    };
    let watched = watch_arm(tools, &Plan::default());
    if let Some(fault) = tracker_fault.lock().expect("no panic while locked").take() {
        anyhow::bail!("the tracker plugin failed: {fault}; learn again without it");
    }
    let watched = watched?;
    if let Some(fault) = from_plugin.and_then(|plugin| plugin.fault) {
        let _ = tell.send(News::Remark(format!(
            "The explorer plugin failed, so the built-in one went on: {fault}."
        )));
    }
    let _ = tell.send(News::Watched(watched.seen.motors.clone()));
    progress(WATCHING);
    let seen = watched.seen;
    let structure = find_structure(&seen, TRACKING_NOISE);
    let fit = fit(&seen, &structure, TRACKING_NOISE)?;
    let names: Vec<_> = motors
        .iter()
        .map(|m| MotorAddress(m.id.0.clone()))
        .collect();
    let mut model = to_mechanism(&fit, &seen, &names);
    // Only the present place of each camera matters from here on.
    let cameras = watched
        .views
        .iter()
        .map(|view| model.cameras[*view].clone());
    model.cameras = cameras.collect();
    let poses = seen.motors.iter().map(|motors| joints(&model, motors));
    let floor = lowest(&model, poses);
    let _ = tell.send(News::Learned(Box::new(Lesson {
        model: model.clone(),
        steady: watched.steady,
        reference: seen.motors[0].clone(),
        floor,
    })));

    bus.needs_ready = true;
    let limits = Limits {
        bus,
        motors,
        start: seen.motors[0].clone(),
        blocks,
        model,
    };
    let (model, reached) = limits.find(&|done| {
        progress(WATCHING + SOLVING + (1.0 - WATCHING - SOLVING) * done);
    })?;
    let floor = [floor, reached]
        .into_iter()
        .flatten()
        .min_by(f64::total_cmp);
    let _ = tell.send(News::Limits(Box::new(model), floor));
    Ok(())
}

fn recorded(index: usize, camera: Box<dyn Camera>, tell: mpsc::Sender<News>) -> Box<dyn Camera> {
    Box::new(RecordedCamera {
        camera,
        every: Plan::default().pictures,
        taken: 0,
        tell: Box::new(move |frame| {
            let _ = tell.send(News::Picture(index, frame.clone()));
        }),
    })
}

/// Joint positions from the positions of the motors, in the order of the model.
fn joints(model: &Mechanism, motors: &[f64]) -> Vec<f64> {
    let position = |address: &MotorAddress| {
        let index = model.actuators.iter().position(|a| a.address == *address)?;
        motors.get(index).copied()
    };
    let joints = joints_at(model, position);
    joints.into_iter().map(Option::unwrap_or_default).collect()
}

struct Limits {
    bus: Cancellable,
    motors: Vec<MotorInfo>,
    start: Vec<f64>,
    blocks: Vec<Block>,
    model: Mechanism,
}

/// Why not both ends of a joint are known. The nearest cause that a person can change
/// comes first.
fn why_open(ends: &[End; 2]) -> Option<&'static str> {
    let is = |wanted: Open| {
        let open = |end: &End| matches!(end, End::NotFound(_, why) if *why == wanted);
        ends.iter().any(open)
    };
    if is(Open::InTheWay) {
        Some("something is in the way before the end of its travel")
    } else if is(Open::NoLoad) {
        Some("the motor cannot feel an end, so it keeps to the places that it has visited")
    } else if is(Open::TurnsFar) {
        Some("no end within half a turn, so it keeps to that")
    } else {
        None
    }
}

/// How long a person has to look at a stopped arm.
const PATIENCE: Duration = Duration::from_secs(120);
const TRIES: usize = 3;
/// Usual error of a found end, in radians.
const END_ERROR: f64 = 0.02;

impl Limits {
    /// The model with measured ranges, and the lowest place that the arm reached.
    fn find(mut self, progress: &dyn Fn(f64)) -> anyhow::Result<(Mechanism, Option<f64>)> {
        let mut reached = vec![];
        let count = self.motors.len();
        for index in 0..count {
            progress(index as f64 / count as f64);
            let motor = MotorAddress(self.motors[index].id.0.clone());
            // The ends of a joint that shares its motor are not looked for yet.
            let joint = self.model.actuation.own_joint(&motor);
            let Some(joint) = joint.filter(|j| self.model.joints[j.0].axis.is_known()) else {
                continue;
            };
            let Some(ends) = self.probe(index, joint)? else {
                continue;
            };
            for end in ends {
                let mut pose = self.start.clone();
                pose[index] = end.position();
                reached.push(joints(&self.model, &pose));
            }
            let mut range = ends.map(|end| {
                let mut pose = self.start.clone();
                pose[index] = end.position();
                joints(&self.model, &pose)[joint.0]
            });
            range.sort_by(f64::total_cmp);
            self.model.joints[joint.0].range = match why_open(&ends) {
                None => Learned::estimated(range, END_ERROR),
                Some(reason) => Learned::unknown(range, reason),
            };
        }
        let floor = lowest(&self.model, reached.into_iter());
        Ok((self.model, floor))
    }

    /// The two ends of one motor. After a safety stop, the search waits for the
    /// person and starts again. `None` when it stops again and again.
    fn probe(&mut self, index: usize, joint: JointId) -> anyhow::Result<Option<[End; 2]>> {
        let model = self.model.clone();
        let range = model.joints[joint.0].range.value;
        let around = Surroundings {
            blocks: self.blocks.clone(),
            table: None,
        };
        let checker = ContactChecker::new(&model, &around, clearance(&model));
        let is_free = |motors: &[f64]| checker.is_free(&joints(&model, motors));
        let visited = range.map(|end| {
            let goal = model.actuation.motor_goal(joint, end);
            goal.map_or(self.start[index], |(_, position)| position)
        });
        for _ in 0..TRIES {
            let mut prober = Prober {
                bus: &mut self.bus,
                wait: &mut thread::sleep,
                is_free: &is_free,
                plan: ProbePlan::default(),
            };
            match prober.probe_motor(&self.motors, index, &self.start, visited) {
                Ok(ends) => return Ok(Some(ends)),
                Err(error) => self.wait_for_person(error)?,
            }
        }
        Ok(None)
    }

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
