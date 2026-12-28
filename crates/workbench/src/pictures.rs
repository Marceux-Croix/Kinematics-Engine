//! Takes pictures from every camera and packs them for the window.

use bytes::{BufMut, Bytes, BytesMut};
use device::{Camera, CameraInfo, Frame};
use std::{
    sync::{
        Arc,
        atomic::{AtomicUsize, Ordering},
    },
    thread,
    time::{Duration, Instant},
};
use tokio::sync::watch;

const CYCLE: Duration = Duration::from_millis(100);

#[derive(Clone)]
pub struct Pictures {
    pub cameras: Vec<CameraInfo>,
    pub newest: Vec<watch::Receiver<Bytes>>,
    watching: Arc<AtomicUsize>,
}

/// Pictures are taken only while at least one of these exists.
pub struct Viewer(Arc<AtomicUsize>);

impl Pictures {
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

pub fn start(cameras: Vec<Box<dyn Camera>>) -> Pictures {
    let watching = Arc::new(AtomicUsize::new(0));
    let infos = cameras.iter().map(|camera| camera.info()).collect();
    let newest = cameras
        .into_iter()
        .enumerate()
        .map(|(index, mut camera)| {
            let (publish, newest) = watch::channel(Bytes::new());
            let watching = watching.clone();
            thread::spawn(move || {
                loop {
                    let start = Instant::now();
                    if watching.load(Ordering::SeqCst) > 0
                        && let Ok(frame) = camera.capture()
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
        watching,
    }
}

/// Camera number, width and height as big-endian 16-bit numbers, then the pixels.
fn pack(camera: u16, frame: &Frame) -> Bytes {
    let mut packed = BytesMut::with_capacity(6 + frame.rgb.len());
    packed.put_u16(camera);
    packed.put_u16(frame.width as u16);
    packed.put_u16(frame.height as u16);
    packed.put_slice(&frame.rgb);
    packed.freeze()
}
