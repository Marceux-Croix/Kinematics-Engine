use super::*;
use crate::{
    convert::Range,
    locks::{Lock, Locks},
    source::Pixels,
};
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicU8, Ordering},
    },
    thread,
};

/// What a test does to the made-up camera while it runs.
#[derive(Default)]
struct Scene {
    brightness: AtomicU8,
    unplugged: AtomicBool,
    silent: AtomicBool,
    broken: AtomicBool,
}

struct MadeUp {
    scene: Arc<Scene>,
    focus: Lock,
}

const PERIOD: Duration = Duration::from_millis(5);

impl Source for MadeUp {
    fn size(&self) -> [u32; 2] {
        [4, 2]
    }

    fn read(&mut self, limit: Duration) -> Result<Option<Pixels>, String> {
        if self.scene.unplugged.load(Ordering::SeqCst) {
            return Err("unplugged".into());
        }
        if self.scene.silent.load(Ordering::SeqCst) {
            thread::sleep(limit);
            return Ok(None);
        }
        thread::sleep(PERIOD);
        let gray = self.scene.brightness.load(Ordering::SeqCst);
        if self.scene.broken.load(Ordering::SeqCst) {
            return Ok(Some(Pixels::Mjpeg(vec![0; 4])));
        }
        Ok(Some(Pixels::Yuyv {
            data: [gray, 128].repeat(8),
            stride: 8,
            range: Range::Full,
        }))
    }

    fn lock(&mut self) -> Locks {
        Locks {
            focus: self.focus,
            exposure: Lock::Locked,
            white_balance: Lock::Locked,
        }
    }
}

const QUICK: Timing = Timing {
    settle: Duration::from_millis(20),
    silence: Duration::from_millis(300),
    start: Duration::from_millis(500),
};

fn made_up(focus: Lock) -> (Webcam, Arc<Scene>) {
    let scene = Arc::new(Scene::default());
    let theirs = scene.clone();
    let camera = Webcam::start("made up".into(), Instant::now(), QUICK, move || {
        Ok(Box::new(MadeUp {
            scene: theirs,
            focus,
        }) as Box<dyn Source>)
    });
    (camera.unwrap(), scene)
}

#[test]
fn it_passes_the_shared_checks() {
    let (mut camera, _scene) = made_up(Lock::Locked);
    device::conformance::check_camera(&mut camera, thread::sleep);
    assert_eq!(camera.warning(), None);
}

#[test]
fn a_picture_is_taken_after_the_call() {
    let (mut camera, scene) = made_up(Lock::Locked);
    for gray in [10, 200, 60] {
        // Pictures of the old scene arrive all this time and must not be given.
        thread::sleep(4 * PERIOD);
        scene.brightness.store(gray, Ordering::SeqCst);
        assert_eq!(camera.capture().unwrap().rgb, [gray; 4 * 2 * 3]);
    }
}

#[test]
fn an_unplugged_camera_is_lost_and_gives_no_old_picture() {
    let (mut camera, scene) = made_up(Lock::Locked);
    camera.capture().unwrap();
    scene.unplugged.store(true, Ordering::SeqCst);
    for _ in 0..2 {
        let error = camera.capture().unwrap_err();
        assert!(error.to_string().contains("unplugged"), "{error}");
    }
}

#[test]
fn a_camera_that_falls_silent_is_lost_in_bounded_time() {
    let (mut camera, scene) = made_up(Lock::Locked);
    scene.silent.store(true, Ordering::SeqCst);
    let asked = Instant::now();
    assert!(matches!(camera.capture(), Err(DeviceError::Lost(_))));
    assert!(asked.elapsed() < 4 * QUICK.silence);
}

#[test]
fn pictures_that_stay_broken_are_an_error_and_pass_when_they_are_good_again() {
    let (mut camera, scene) = made_up(Lock::Locked);
    scene.broken.store(true, Ordering::SeqCst);
    assert!(matches!(camera.capture(), Err(DeviceError::Lost(_))));
    scene.broken.store(false, Ordering::SeqCst);
    camera.capture().unwrap();
}

#[test]
fn what_cannot_be_locked_is_told_and_is_not_an_error() {
    let (camera, _scene) = made_up(Lock::NotOffered);
    assert!(camera.warning().unwrap().contains("focus"));
}

/// Run by hand only, where the webcams may take pictures:
/// `cargo test -p webcam -- --ignored`.
#[test]
#[ignore = "opens the real webcams of this computer"]
fn real_webcams_pass_the_shared_checks() {
    for mut camera in crate::open("").expect("a webcam") {
        device::conformance::check_camera(camera.as_mut(), thread::sleep);
    }
}

#[test]
fn a_camera_that_cannot_be_opened_says_why() {
    let failed = Webcam::start("made up".into(), Instant::now(), QUICK, || {
        Err("permission refused".into())
    });
    let error = failed.err().unwrap().to_string();
    assert!(error.contains("made up: permission refused"), "{error}");
}
