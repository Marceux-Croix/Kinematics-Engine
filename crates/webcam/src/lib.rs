//! Real webcams behind the camera interface of the `device` crate.
//!
//! `list` names the webcams of this computer and takes no picture. `open` starts them.

mod camera;
mod capture;
mod convert;
mod jpeg;
mod listing;
mod locks;
mod mode;
mod os;
mod source;

pub use listing::Listed;

use device::{Camera, DeviceError};
use std::time::Instant;

/// The webcams of this computer, in a stable order. No camera takes a picture.
pub fn list() -> Result<Vec<Listed>, DeviceError> {
    os::list()
        .map(listing::arrange)
        .map_err(|why| lost(format!("cannot list the webcams: {why}")))
}

/// Starts webcams. `which` is empty for all of them, or a number that `list` shows, or a part of
/// one name.
///
/// Each camera first runs for a short time, so that it can set its focus and exposure. They are
/// then locked, where the camera allows it. A sentence for the user is printed when it does not.
pub fn open(which: &str) -> Result<Vec<Box<dyn Camera>>, DeviceError> {
    let all = list()?;
    let chosen = listing::select(&all, which).map_err(lost)?;
    // All pictures of one start are timed from the same moment.
    let began = Instant::now();
    chosen
        .into_iter()
        .map(|listed| {
            let (name, id) = (listed.name.clone(), listed.id.clone());
            let camera =
                camera::Webcam::start(name, began, capture::Timing::default(), move || {
                    os::open(&id)
                })?;
            if let Some(warning) = camera.warning() {
                eprintln!("{warning}");
            }
            Ok(Box::new(camera) as Box<dyn Camera>)
        })
        .collect()
}

fn lost(why: String) -> DeviceError {
    DeviceError::Lost(why)
}
