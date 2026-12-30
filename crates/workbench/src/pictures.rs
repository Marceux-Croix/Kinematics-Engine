//! Takes pictures from every camera and packs them for the window.

use bytes::{BufMut, Bytes, BytesMut};
use device::{Camera, CameraInfo, DeviceError, Frame};
use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicUsize, Ordering},
    },
    thread,
    time::{Duration, Instant},
};
use tokio::sync::watch;

/// Time between two pictures for the window.
const CYCLE: Duration = Duration::from_millis(100);

/// The cameras, as the window and the learning share them.
#[derive(Clone)]
pub struct Pictures {
    pub cameras: Vec<CameraInfo>,
    /// For each camera, the newest packed picture.
    pub newest: Vec<watch::Receiver<Bytes>>,
    pub shared: Vec<SharedCamera>,
    watching: Arc<AtomicUsize>,
}

/// One camera that the window and the learning use in turn.
#[derive(Clone)]
pub struct SharedCamera {
    camera: Arc<Mutex<Box<dyn Camera>>>,
    newest: Arc<Mutex<Option<(Instant, Frame)>>>,
}

impl SharedCamera {
    /// Wraps a camera for shared use.
    fn new(camera: Box<dyn Camera>) -> Self {
        Self {
            camera: Arc::new(Mutex::new(camera)),
            newest: Arc::default(),
        }
    }

    /// A picture that is good enough to show. While the learning takes pictures,
    /// its newest one is used, so that the window does not slow it down.
    fn newest_or_capture(&mut self) -> Result<Frame, DeviceError> {
        let newest = self.newest.lock().expect("no panic while locked").clone();
        match newest {
            Some((taken, frame)) if taken.elapsed() < FRESH => Ok(frame),
            _ => self.camera.lock().expect("no panic while locked").capture(),
        }
    }
}

/// A picture younger than this is shown again, without a new capture.
const FRESH: Duration = Duration::from_millis(1500);

impl Camera for SharedCamera {
    fn info(&self) -> CameraInfo {
        self.camera.lock().expect("no panic while locked").info()
    }

    fn capture(&mut self) -> Result<Frame, DeviceError> {
        let frame = self
            .camera
            .lock()
            .expect("no panic while locked")
            .capture()?;
        let mut newest = self.newest.lock().expect("no panic while locked");
        *newest = Some((Instant::now(), frame.clone()));
        Ok(frame)
    }
}

/// Pictures are taken only while at least one of these exists.
pub struct Viewer(Arc<AtomicUsize>);

impl Pictures {
    /// Counts one more window that looks. The count drops with the `Viewer`.
    pub fn watch(&self) -> Viewer {
        self.watching.fetch_add(1, Ordering::SeqCst);
        Viewer(self.watching.clone())
    }
}

impl Drop for Viewer {
    fn drop(&mut self) {
        self.0.fetch_sub(1, Ordering::SeqCst);
    }
}

/// Starts one thread per camera that packs pictures while a window looks.
pub fn start(cameras: Vec<Box<dyn Camera>>) -> Pictures {
    let watching = Arc::new(AtomicUsize::new(0));
    let infos = cameras.iter().map(|camera| camera.info()).collect();
    let shared: Vec<SharedCamera> = cameras.into_iter().map(SharedCamera::new).collect();
    let newest = shared
        .clone()
        .into_iter()
        .enumerate()
        .map(|(index, mut camera)| {
            let (publish, newest) = watch::channel(Bytes::new());
            let watching = watching.clone();
            thread::spawn(move || {
                loop {
                    let start = Instant::now();
                    if watching.load(Ordering::SeqCst) > 0
                        && let Ok(frame) = camera.newest_or_capture()
                    {
                        publish.send_replace(pack(index as u16, &frame));
                    }
                    if publish.is_closed() {
                        return;
                    }
                    thread::sleep(CYCLE.saturating_sub(start.elapsed()));
                }
            });
            newest
        })
        .collect();
    Pictures {
        cameras: infos,
        newest,
        shared,
        watching,
    }
}

/// Camera number, width and height as big-endian 16-bit numbers, then the pixels.
/// Every second pixel is enough to look at.
fn pack(camera: u16, frame: &Frame) -> Bytes {
    let (width, height) = (frame.width / 2, frame.height / 2);
    let mut packed = BytesMut::with_capacity(6 + frame.rgb.len() / 4);
    packed.put_u16(camera);
    packed.put_u16(width as u16);
    packed.put_u16(height as u16);
    let row_bytes = frame.width as usize * 3;
    for row in frame
        .rgb
        .chunks_exact(row_bytes)
        .step_by(2)
        .take(height as usize)
    {
        for pixel in row
            .as_chunks::<3>()
            .0
            .iter()
            .step_by(2)
            .take(width as usize)
        {
            packed.put_slice(pixel);
        }
    }
    packed.freeze()
}
