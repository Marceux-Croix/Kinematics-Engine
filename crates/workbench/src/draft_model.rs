//! Turns the learner's answers into mechanisms.

use estimator::{Fit, Observations, to_mechanism};
use mechanism::{CameraModel, Mechanism, MotorAddress};

/// The mechanism of an early answer, with the cameras where they stand now.
pub fn model_of(
    fit: &Fit,
    seen: &Observations,
    views: &[usize],
    motors: &[MotorAddress],
) -> Mechanism {
    let mut model = to_mechanism(fit, seen, motors);
    model.cameras = present(&model.cameras, views).unwrap_or_default();
    model
}

/// The answer holds one camera for each place where a camera ever stood. This gives the
/// present place of each camera, or `None` when the answer does not have them all yet.
pub fn present(cameras: &[CameraModel], views: &[usize]) -> Option<Vec<CameraModel>> {
    views
        .iter()
        .map(|view| cameras.get(*view).cloned())
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn camera(name: &str) -> CameraModel {
        let eye = [1.0, 0.0, 0.0].into();
        sim::webcam(name, eye, [0.0; 3].into(), 60.0, [640, 480])
    }

    #[test]
    fn only_the_present_place_of_each_camera_counts() {
        let cameras = [
            camera("front, before the bump"),
            camera("side"),
            camera("front"),
        ];
        let now = present(&cameras, &[2, 1]).unwrap();
        let names: Vec<_> = now.iter().map(|camera| camera.name.as_str()).collect();
        assert_eq!(names, ["front", "side"]);
        assert!(present(&cameras, &[3]).is_none());
    }
}
