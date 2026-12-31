//! One look at the start position, beside the control loop.

use crate::pictures::SharedCamera;
use device::Camera;
use learner::{Finding, StartLook};
use std::{
    sync::{Arc, mpsc},
    thread,
};
use vision::average;

/// Pictures averaged for one look, as many as in the learning.
const PICTURES: usize = 4;
/// Pictures thrown away before that. A webcam can give an old one first, from before the machine came
/// to rest, and in the average it would look like lost steps.
const OLD: usize = 2;

/// Takes pictures with each camera and tells where the motors stand. `false` leaves out a camera
/// that is known to have moved. The machine must rest.
pub fn start(start: Arc<StartLook>, cameras: Vec<(SharedCamera, bool)>) -> mpsc::Receiver<Finding> {
    let (tell, answer) = mpsc::channel();
    thread::spawn(move || {
        let looks = cameras.into_iter().map(|(mut camera, is_usable)| {
            let frames = (0..OLD + PICTURES).map(|_| camera.capture());
            let frames: Result<Vec<_>, _> = frames.collect();
            let frames = frames.ok().filter(|_| is_usable)?;
            Some(average(&frames[OLD..]))
        });
        let _ = tell.send(start.judge(&looks.collect::<Vec<_>>()));
    });
    answer
}
