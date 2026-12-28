//! Turns start options into device backends. This is the only place that names a
//! backend. To add a real one, add its name to a `match` here.

use anyhow::{Context, bail};
use device::{Camera, MotorBus};
use mechanism::Mechanism;
use nalgebra::Point3;
use sim::{ArmDesign, Clock, SimCamera, SimMotorBus, SimWorld, desktop_arm, random_arm, webcam};

pub struct Devices {
    pub motors: Box<dyn MotorBus>,
    pub cameras: Vec<Box<dyn Camera>>,
    /// A model to display before anything is learned. Only a simulator has one.
    pub known_model: Option<Mechanism>,
}

pub fn open(motors: &str, cameras: &[String]) -> anyhow::Result<Devices> {
    let (backend, detail) = motors.split_once(':').unwrap_or((motors, ""));
    let (motors, known_model, world): (Box<dyn MotorBus>, _, _) = match backend {
        "sim" => {
            let world = SimWorld::new(sim_design(detail)?, Clock::real());
            let model = world.design().mechanism.clone();
            (
                Box::new(SimMotorBus::new(world.clone())),
                Some(model),
                Some(world),
            )
        }
        other => bail!("there is no motor backend named {other:?}; try \"sim:desktop\""),
    };
    let cameras = cameras
        .iter()
        .map(|name| open_camera(name, world.as_ref()))
        .collect::<anyhow::Result<_>>()?;
    Ok(Devices {
        motors,
        cameras,
        known_model,
    })
}

fn sim_design(detail: &str) -> anyhow::Result<ArmDesign> {
    let parts: Vec<&str> = detail.split(':').collect();
    match parts[..] {
        ["" | "desktop"] => Ok(desktop_arm()),
        ["random", seed, joints] => {
            let joints = joints.parse().context("the joint count is not a number")?;
            if !(1..=12).contains(&joints) {
                bail!("a random arm has 1 to 12 joints, not {joints}");
            }
            let seed = seed.parse().context("the seed is not a number")?;
            Ok(random_arm(seed, joints))
        }
        _ => bail!("there is no simulated arm named {detail:?}"),
    }
}

fn open_camera(name: &str, world: Option<&SimWorld>) -> anyhow::Result<Box<dyn Camera>> {
    let (backend, detail) = name.split_once(':').unwrap_or((name, ""));
    match backend {
        "sim" => {
            let world = world.context("a simulated camera needs simulated motors")?;
            let eye = match detail {
                "" | "front" => Point3::new(0.75, -0.45, 0.45),
                "side" => Point3::new(-0.25, -0.85, 0.40),
                other => bail!("there is no simulated camera named {other:?}"),
            };
            let size = [480, 270];
            let model = webcam(detail, eye, Point3::new(0.0, 0.0, 0.2), 55.0, size);
            Ok(Box::new(SimCamera::new(world.clone(), model, size)))
        }
        other => bail!("there is no camera backend named {other:?}; try \"sim:front\""),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn motors_and_cameras_are_chosen_independently() {
        let cameras =
            |names: &[&str]| -> Vec<String> { names.iter().map(|name| name.to_string()).collect() };
        let devices = open("sim:random:3:5", &cameras(&["sim:side"])).unwrap();
        assert_eq!(devices.cameras.len(), 1);
        assert_eq!(devices.known_model.unwrap().joints.len(), 5);
        assert!(open("sim", &[]).unwrap().cameras.is_empty());
    }

    #[test]
    fn an_unknown_backend_is_named_in_the_error() {
        let error = open("quantum:1", &[]).err().unwrap().to_string();
        assert!(error.contains("quantum"));
        let camera = [String::from("telescope")];
        let error = open("sim", &camera).err().unwrap().to_string();
        assert!(error.contains("telescope"));
    }
}
