//! Places the links of a model in each camera's picture.

use device::CameraInfo;
use mechanism::{LinkId, Mechanism, link_poses};
use protocol::DraftLine;

/// The two ends of a line in a picture.
type Line = [[f64; 2]; 2];

/// One list of lines per camera, in fractions of the picture. A line behind the
/// camera is left out.
pub fn skeletons(model: &Mechanism, positions: &[f64], cameras: &[CameraInfo]) -> Vec<Vec<Line>> {
    let placed = by_link(model, positions, cameras).into_iter();
    placed
        .map(|lines| lines.into_iter().map(|(_, line)| line).collect())
        .collect()
}

/// The same for a draft, with whether the joint of each line's link is known.
pub fn draft_skeletons(
    model: &Mechanism,
    positions: &[f64],
    cameras: &[CameraInfo],
) -> Vec<Vec<DraftLine>> {
    let is_known = |link: usize| {
        let mut joints = model.joints.iter();
        !joints.any(|joint| joint.child == LinkId(link) && !joint.axis.is_known())
    };
    let placed = by_link(model, positions, cameras).into_iter();
    placed
        .map(|lines| {
            let lines = lines.into_iter().map(|(link, ends)| DraftLine {
                ends,
                known: is_known(link),
            });
            lines.collect()
        })
        .collect()
}

/// The lines of each camera, each with the link that it belongs to.
fn by_link(
    model: &Mechanism,
    positions: &[f64],
    cameras: &[CameraInfo],
) -> Vec<Vec<(usize, Line)>> {
    let Ok(poses) = link_poses(model, positions) else {
        return vec![];
    };
    let lines = model.links.iter().zip(&poses).enumerate();
    let lines: Vec<_> = lines
        .flat_map(|(index, (link, pose))| {
            let shape = link.shape.iter();
            shape.map(move |(a, b, _)| (index, [pose * a, pose * b]))
        })
        .collect();
    model
        .cameras
        .iter()
        .zip(cameras)
        .map(|(camera, info)| {
            let size = [f64::from(info.width), f64::from(info.height)];
            let place = |point| {
                // A camera that saw too little has no place.
                let camera = Some(camera).filter(|camera| camera.pose.is_known())?;
                let pixel = camera.project(point)?;
                Some([pixel.x / size[0], pixel.y / size[1]])
            };
            let seen = lines
                .iter()
                .filter_map(|(link, [a, b])| Some((*link, [place(a)?, place(b)?])));
            seen.collect()
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_draft_line_says_whether_its_joint_is_known() {
        let design = sim::design_by_name("desktop").unwrap();
        let mut model = design.mechanism.clone();
        let camera = sim::webcam(
            "front",
            [0.9, -0.5, 0.6].into(),
            [0.0, 0.0, 0.25].into(),
            60.0,
            [640, 480],
        );
        model.cameras = vec![camera];
        let last = model.joints.len() - 1;
        let unsure = model.joints[last].child;
        model.joints[last].axis =
            mechanism::Learned::unknown(model.joints[last].axis.value, "not seen");
        let info = CameraInfo {
            name: "front".into(),
            width: 640,
            height: 480,
        };
        let positions = vec![0.0; model.joints.len()];
        let lines = draft_skeletons(&model, &positions, std::slice::from_ref(&info));
        let plain = skeletons(&model, &positions, &[info]);
        assert_eq!(lines[0].len(), plain[0].len());
        let guessed = lines[0].iter().filter(|line| !line.known).count();
        assert_eq!(guessed, model.links[unsure.0].shape.len());
    }
}
