//! A simulated device behind a pseudo-terminal, which other programs can open like a serial port.

use super::Device;
use rustix::pty::{OpenptFlags, grantpt, openpt, ptsname, unlockpt};
use std::{
    fs::File,
    io::{self, Read, Write},
    os::fd::OwnedFd,
    path::{Path, PathBuf},
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

/// A device that runs in real time. A pseudo-terminal has no line speed, so the device must answer
/// at every speed.
pub struct Terminal {
    path: PathBuf,
    device: Arc<Mutex<Box<dyn Device>>>,
    ended: Arc<AtomicBool>,
}

impl Terminal {
    /// Makes a new pseudo-terminal and starts the device behind it.
    pub fn new(device: impl Device + 'static) -> io::Result<Self> {
        let own: OwnedFd = openpt(OpenptFlags::RDWR | OpenptFlags::NOCTTY)?;
        grantpt(&own)?;
        unlockpt(&own)?;
        let name = ptsname(&own, vec![])?;
        let path = PathBuf::from(name.to_string_lossy().into_owned());
        let device: Arc<Mutex<Box<dyn Device>>> = Arc::new(Mutex::new(Box::new(device)));
        let ended = Arc::new(AtomicBool::new(false));

        let (motor, end) = (device.clone(), ended.clone());
        thread::spawn(move || {
            let mut last = Instant::now();
            while !end.load(Ordering::Relaxed) {
                thread::sleep(Duration::from_millis(1));
                let now = Instant::now();
                motor.lock().expect("no panic").step(now - last);
                last = now;
            }
        });
        let (talker, end) = (device.clone(), ended.clone());
        let mut own = File::from(own);
        thread::spawn(move || {
            let mut buffer = [0; 1024];
            while !end.load(Ordering::Relaxed) {
                // It fails or gives nothing while nobody has the other end open.
                match own.read(&mut buffer) {
                    Ok(count) if count > 0 => {
                        let answer = talker.lock().expect("no panic").take(&buffer[..count], 0);
                        let _ = own.write_all(&answer);
                    }
                    _ => thread::sleep(Duration::from_millis(1)),
                }
            }
        });
        Ok(Self {
            path,
            device,
            ended,
        })
    }

    /// The name under which a program can open it.
    pub fn path(&self) -> &Path {
        &self.path
    }

    /// Changes or reads the truth of one motor.
    pub fn shaft<T>(&self, index: usize, look: impl FnOnce(&mut super::Shaft) -> T) -> T {
        look(self.device.lock().expect("no panic").shafts()[index])
    }

    pub fn permanent_writes(&self) -> usize {
        self.device.lock().expect("no panic").permanent_writes()
    }
}

impl Drop for Terminal {
    fn drop(&mut self) {
        self.ended.store(true, Ordering::Relaxed);
    }
}
