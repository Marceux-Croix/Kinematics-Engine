//! Runs the learning beside the control loop: first the joints, then their limits.

use crate::{
    draft_model,
    early_drafts::EarlyDrafts,
    following::Following,
    helps::recording::Recording,
    knowledge::lowest,
    limits::{Limits, joints},
    part_shapes::Albums,
    plugin_desk::PluginDesk,
    recorded_camera::RecordedCamera,
    uncounted,
};
use device::{Camera, DeviceError, Frame, MotorBus, MotorId, MotorInfo, MotorState};
use estimator::{Fit, find_structure, fit, to_mechanism};
use learner::{Explorer, InformedExplorer, Plan, StartLook, Tools, usual_error, watch_arm};
use mechanism::{Mechanism, MotorAddress};
use motion::Block;
use plugins::PluginExplorer;
use protocol::PluginKind;
use safety::{GuardedBus, messages::Mode};
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    thread,
};
use vision::Steady;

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
    /// The lowest height that the machine reached while it was watched.
    pub floor: Option<f64>,
    /// What the helps need later: all that was seen, the answer from it, and the model of
    /// that answer with every view of the cameras.
    pub recording: Recording,
    pub fit: Fit,
    pub full: Mechanism,
    /// What the user should know about the run itself.
    pub remark: Option<String>,
    /// What the start position looks like, for a machine with motors that only count.
    pub start_look: Option<StartLook>,
}

/// What a learning run tells the control loop.
pub enum News {
    /// Share that is done, from 0 to 1.
    Progress(f64),
    /// What is understood so far. It is not the model.
    Draft(Box<Mechanism>),
    /// The model is solved. Its limits are not searched yet.
    Learned(Box<Lesson>),
    /// The same model with measured limits, and the lowest place reached.
    Limits(Box<Mechanism>, Option<f64>),
    /// Something that the user should know.
    Remark(String),
    /// A second look at one joint ended: the old and the new data, and the first picture of
    /// each camera in the new look.
    LookedAgain(Box<(Recording, Vec<Steady>)>),
    /// The touches of the table ended.
    Touched(Box<Result<touch::Report, touch::TouchError>>),
    /// What the weighing of the parts tells.
    Weighing(Box<crate::weighing::Told>),
    /// Motor positions of every look, for the session record.
    Watched(Vec<Vec<f64>>),
    /// A picture of the camera with this number, for the session record.
    Picture(usize, Frame),
    /// The run finished.
    Done,
    /// The run ended early, with the reason.
    Failed(String),
}

/// A learning run. It ends early when `cancel` is called.
pub struct Learning {
    /// Messages from the learning thread.
    pub news: mpsc::Receiver<News>,
    cancelled: Arc<AtomicBool>,
}

impl Learning {
    /// Makes every further motor reading and goal of the run fail, so that it ends.
    pub fn cancel(&self) {
        self.cancelled.store(true, Ordering::SeqCst);
    }
}

/// The guarded motors, until the learning is cancelled.
pub struct Cancellable {
    bus: GuardedBus,
    /// Set to end the run.
    pub cancelled: Arc<AtomicBool>,
    /// While limits are searched, an arm that was stopped must not look like an arm
    /// at the end of its travel.
    needs_ready: bool,
}

impl Cancellable {
    /// For the search of the limits, which needs a machine that is ready.
    #[cfg(test)]
    pub fn for_limits(bus: GuardedBus) -> Self {
        Self {
            bus,
            cancelled: Arc::default(),
            needs_ready: true,
        }
    }

    /// Makes a machine that was stopped fail too, so that no goal is taken for done.
    pub fn needing_ready(mut self) -> Self {
        self.needs_ready = true;
        self
    }

    /// Fails when the learning was cancelled, or, during the limit search, when the machine
    /// is not ready.
    pub fn check(&self) -> Result<(), DeviceError> {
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
    /// Obstacles that the search for the limits must keep clear of.
    pub blocks: Vec<Block>,
    pub plugins: PluginDesk,
    pub following: Following,
    /// Whether the pictures go to the session record.
    pub record_pictures: bool,
}

/// Starts a learning run on its own thread. It moves motors.
pub fn start(setup: Setup) -> Learning {
    run(setup.bus, move |bus, tell| {
        let cameras = watched_cameras(setup.cameras, setup.record_pictures, tell);
        let (blocks, plugins, following) = (setup.blocks, setup.plugins, setup.following);
        learn(bus, cameras, blocks, &plugins, &following, tell)
    })
}

/// Runs `work` with the guarded motors on its own thread, under the rules of learning.
pub fn run(
    bus: GuardedBus,
    work: impl FnOnce(Cancellable, &mpsc::Sender<News>) -> anyhow::Result<()> + Send + 'static,
) -> Learning {
    let (tell, news) = mpsc::channel();
    let cancelled = Arc::<AtomicBool>::default();
    let bus = Cancellable {
        bus,
        cancelled: Arc::clone(&cancelled),
        needs_ready: false,
    };
    thread::spawn(move || {
        let end = match work(bus, &tell) {
            Ok(()) => News::Done,
            Err(error) => News::Failed(error.to_string()),
        };
        let _ = tell.send(end);
    });
    Learning { news, cancelled }
}

/// The cameras, which also send their pictures to the session record when `record` is set.
pub fn watched_cameras(
    cameras: Vec<Box<dyn Camera>>,
    record: bool,
    tell: &mpsc::Sender<News>,
) -> Vec<Box<dyn Camera>> {
    if !record {
        return cameras;
    }
    let all = cameras.into_iter().enumerate();
    all.map(|(index, camera)| recorded(index, camera, tell.clone()))
        .collect()
}

/// The learning run: watches the machine, solves the model, then searches the limits.
fn learn(
    mut bus: Cancellable,
    mut cameras: Vec<Box<dyn Camera>>,
    blocks: Vec<Block>,
    plugins: &PluginDesk,
    following: &Following,
    tell: &mpsc::Sender<News>,
) -> anyhow::Result<()> {
    let one_camera = cameras.len() == 1;
    let noise = usual_error(&cameras);
    let progress = |done| {
        let _ = tell.send(News::Progress(done));
    };
    let motors: Vec<MotorInfo> = bus.scan()?;
    let motors: Vec<_> = motors.into_iter().filter(|m| m.reports_position).collect();
    let tracker_slot = plugins.slot(PluginKind::Tracker);
    if tracker_slot.is_some() && !one_camera {
        let words = "A tracker plugin works with one camera only. The built-in tracker is used.";
        let _ = tell.send(News::Remark(words.into()));
    }
    // One tracker plugin follows the points of one camera.
    let chosen = following.choose(tracker_slot.filter(|_| one_camera));
    if let Some(remark) = &chosen.remark {
        let _ = tell.send(News::Remark(remark.clone()));
    }
    let mut built_in = InformedExplorer::new(noise, 1);
    let explorer_slot = plugins.slot(PluginKind::Explorer);
    let mut from_plugin = explorer_slot.map(|slot| PluginExplorer {
        slot,
        reserve: &mut built_in,
        most: MOST_PLUGIN_POSES,
        fault: None,
    });
    let names: Vec<_> = motors
        .iter()
        .map(|m| MotorAddress(m.id.0.clone()))
        .collect();
    let mut own = InformedExplorer::new(noise, 1);
    let explorer: &mut dyn Explorer = match &mut from_plugin {
        Some(plugin) => plugin,
        None => &mut own,
    };
    let mut albums = Albums::default();
    let mut early = EarlyDrafts::new(names.clone(), noise);
    let tools = Tools {
        bus: &mut bus,
        cameras: &mut cameras,
        wait: &mut thread::sleep,
        tracker: &|| chosen.make(),
        explorer,
        progress: &mut |done| progress(WATCHING * done),
        draft: &mut |draft| {
            if let Some(model) = early.hear(&draft) {
                let _ = tell.send(News::Draft(Box::new(model)));
            }
        },
        rest: &mut |news| albums.hear(news),
    };
    let watched = watch_arm(tools, &Plan::default());
    if let Some(failure) = chosen.failure() {
        anyhow::bail!(failure);
    }
    let watched = watched?;
    if let Some(fault) = from_plugin.and_then(|plugin| plugin.fault) {
        let _ = tell.send(News::Remark(format!(
            "The explorer plugin failed, so the built-in one went on: {fault}."
        )));
    }
    let _ = tell.send(News::Watched(watched.seen.motors.clone()));
    progress(WATCHING);
    let remark = uncounted::remark(&watched.counted, &names);
    let unsure = uncounted::unsure_motors(&watched.counted, &names);
    let seen = watched.seen;
    let structure = find_structure(&seen, noise);
    let fit = fit(&seen, &structure, noise)?;
    let mut model = to_mechanism(&fit, &seen, &names);
    uncounted::mark(&mut model, &unsure);
    albums.give_shapes(&mut model);
    let full = model.clone();
    // Only the present place of each camera matters from here on.
    let cameras = draft_model::present(&model.cameras, &watched.views);
    model.cameras = cameras.ok_or_else(|| anyhow::anyhow!("a camera has no place"))?;
    let poses = seen.motors.iter().map(|motors| joints(&model, motors));
    let floor = lowest(&model, poses);
    let _ = tell.send(News::Learned(Box::new(Lesson {
        model: model.clone(),
        steady: watched.steady,
        reference: seen.motors[0].clone(),
        floor,
        recording: Recording {
            seen: seen.clone(),
            motors: names.iter().map(|name| name.0.clone()).collect(),
            noise,
            views: watched.views.clone(),
            unsure,
            albums,
        },
        fit,
        full,
        remark,
        start_look: watched.start_look,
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

/// Wraps a camera so that its pictures also go to the news.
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
