//! An explorer: it chooses the next pose while the machine learns.

use plugins::{Answer, Call, serve};

fn main() -> std::io::Result<()> {
    serve(|call| match call {
        // The first pose is the start. Each motor must stay within `reach` of it.
        // Here the motors take turns, each to half of the reach.
        Call::NextPose { poses, reach, .. } => Answer::Pose(poses.first().and_then(|start| {
            let motor = (poses.len() - 1) % start.len().max(1);
            let mut pose = start.clone();
            *pose.get_mut(motor)? += reach / 2.0;
            Some(pose)
        })),
        _ => Answer::Failed("this is an explorer".into()),
    })
}
