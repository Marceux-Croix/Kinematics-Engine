//! The second look at one joint, on its own thread. It moves motors and takes pictures, and
//! runs under the rules of learning: the same progress, the same Stop.

use super::recording::Recording;
use crate::learning::{self, Cancellable, Learning, News, Setup};
use device::{Camera, MotorId};
use learner::{Earlier, JointExplorer, Plan, Tools, watch_again};
use protocol::PluginKind;
use std::{sync::Arc, sync::mpsc, thread};

/// Starts the look. The machine must stand at the start position of the recording.
/// `ranges` are the known ends of its motors, in the order of the recording.
pub fn start(
    setup: Setup,
    earlier: Arc<Recording>,
    motor: String,
    ranges: Vec<[f64; 2]>,
) -> Learning {
    learning::run(setup.bus, move |bus, tell| {
        let cameras = learning::watched_cameras(setup.cameras, setup.record_pictures, tell);
        let one_camera = cameras.len() == 1;
        let slot = setup.plugins.slot(PluginKind::Tracker);
        let chosen = setup.following.choose(slot.filter(|_| one_camera));
        if let Some(remark) = &chosen.remark {
            let _ = tell.send(News::Remark(remark.clone()));
        }
        let outcome = watch(
            bus,
            cameras,
            &earlier,
            (motor, ranges),
            &|| chosen.make(),
            tell,
        );
        if let Some(failure) = chosen.failure() {
            anyhow::bail!(failure);
        }
        let _ = tell.send(outcome?);
        Ok(())
    })
}

fn watch(
    mut bus: Cancellable,
    mut cameras: Vec<Box<dyn Camera>>,
    earlier: &Recording,
    (motor, ranges): (String, Vec<[f64; 2]>),
    tracker: &dyn Fn() -> learner::SendTracker,
    tell: &mpsc::Sender<News>,
) -> anyhow::Result<News> {
    let motors = earlier.motors.iter().cloned().map(MotorId);
    let before = Earlier {
        seen: earlier.seen.clone(),
        motors: motors.collect(),
        ranges,
    };
    let mut albums = earlier.albums.clone();
    let mut explorer = JointExplorer::new(&before, &MotorId(motor), earlier.noise, 1)?;
    let tools = Tools {
        bus: &mut bus,
        cameras: &mut cameras,
        wait: &mut thread::sleep,
        tracker,
        explorer: &mut explorer,
        progress: &mut |done| {
            let _ = tell.send(News::Progress(done));
        },
        draft: &mut |_| {},
        rest: &mut |news| albums.hear(news),
    };
    let watched = watch_again(tools, &Plan::default(), before)?;
    let _ = tell.send(News::Watched(watched.seen.motors.clone()));
    let recording = Recording {
        seen: watched.seen,
        views: watched.views,
        motors: earlier.motors.clone(),
        noise: earlier.noise,
        unsure: earlier.unsure.clone(),
        albums,
    };
    Ok(News::LookedAgain(Box::new((recording, watched.steady))))
}
