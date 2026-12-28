//! Places the learned links in each camera's picture.

use device::CameraInfo;
use mechanism::{Mechanism, link_poses};

/// One list of lines per camera, in fractions of the picture. A line behind the
/// camera is left out.
pub fn skeletons(
    model: &Mechanism,
    positions: &[f64],
    cameras: &[CameraInfo],
) -> Vec<Vec<[[f64; 2]; 2]>> {
    let Ok(poses) = link_poses(model, positions) else {
        return vec![];
    };
    let lines = model.links.iter().zip(&poses);
    let lines: Vec<_> = lines
        .flat_map(|(link, pose)| link.shape.iter().map(move |(a, b, _)| [pose * a, pose * b]))
        .collect();
    model
        .cameras
        .iter()
        .zip(cameras)
        .map(|(camera, info)| {
            let size = [f64::from(info.width), f64::from(info.height)];
            let place = |point| {
                let pixel = camera.project(point)?;
                Some([pixel.x / size[0], pixel.y / size[1]])
            };
            let seen = lines
                .iter()
                .filter_map(|[a, b]| Some([place(a)?, place(b)?]));
            seen.collect()
        })
        .collect()
}
