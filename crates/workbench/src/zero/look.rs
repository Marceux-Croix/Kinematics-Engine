//! One look at the start position, beside the control loop.

use crate::{pictures::SharedCamera, resting::resting_picture};
use learner::{Finding, StartLook};
use std::{
    sync::{Arc, mpsc},
    thread,
};

/// Pictures averaged for one look, as many as in the learning.
const PICTURES: usize = 4;

/// Takes pictures with each camera and tells where the motors stand. `false` leaves out a camera
/// that is known to have moved. The machine must rest.
pub fn start(start: Arc<StartLook>, cameras: Vec<(SharedCamera, bool)>) -> mpsc::Receiver<Finding> {
    let (tell, answer) = mpsc::channel();
    thread::spawn(move || {
        let looks = cameras.into_iter().map(|(mut camera, is_usable)| {
            let picture = resting_picture(&mut camera, PICTURES).ok();
            picture.filter(|_| is_usable)
        });
        let _ = tell.send(start.judge(&looks.collect::<Vec<_>>()));
    });
    answer
}
