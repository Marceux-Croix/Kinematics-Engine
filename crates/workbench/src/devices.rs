//! Turns start options into devices. Motors, outputs and inputs are opened by the
//! safety process and cameras here. To add a kind of camera, add its name to the `match` here.

use anyhow::{Context, bail};
use device::Camera;
use nalgebra::Point3;
use safety::GuardedBus;
use sim::{SimCamera, SimWorld, WebcamFaults, design_by_name, webcam_around};
use std::{net::UdpSocket, path::Path, process::Command};

/// The devices that the start options name, ready to use.
pub struct Devices {
    pub motors: GuardedBus,
    pub cameras: Vec<Box<dyn Camera>>,
    /// Pulls the joints of a simulated arm as a person would.
    pub hand: Option<Hand>,
}

/// Takes the place that each joint is pulled toward.
pub type Hand = Box<dyn Fn(&[Option<f64>]) + Send>;

/// The start options that name devices.
pub struct Choice<'a> {
    pub motors: &'a str,
    /// Steps for one turn of open-loop steppers on USB. The safety process checks the number.
    pub steps_per_turn: Option<u32>,
    pub cameras: &'a [String],
    pub plugins: &'a Path,
    /// Plugins that the user approved.
    pub allowed: &'a [String],
    /// The arm that a driver plugin simulates, so that simulated cameras can see it.
    pub sim_shape: Option<&'a str>,
    /// Puts a simulated arm on a hard table, so that it can touch it.
    pub sim_table: bool,
    /// What the motors of a simulated arm report about their effort. `None` is the load.
    pub sim_readings: Option<&'a str>,
}

/// Starts the safety process, which opens the motors, and opens the cameras.
pub fn open(choice: Choice) -> anyhow::Result<Devices> {
    let motors = choice.motors;
    let mut safety = Command::new(safety_program()?);
    safety.args(["--motors", motors]);
    if let Some(steps) = choice.steps_per_turn {
        safety.args(["--steps-per-turn", &steps.to_string()]);
    }
    safety.arg("--plugins").arg(choice.plugins);
    for name in choice.allowed {
        safety.args(["--allow-program", name]);
    }
    let shown = match motors.split_once(':').unwrap_or((motors, "")) {
        ("sim", detail) => Some(detail),
        _ => choice.sim_shape,
    };
    let world = match shown {
        Some(shape) => {
            let viewer = UdpSocket::bind("127.0.0.1:0")?;
            let address = viewer.local_addr()?.to_string();
            // The simulator of the safety process takes the option, and one in a
            // driver plugin takes the variable.
            if motors.starts_with("sim") {
                safety.args(["--sim-view", &address]);
                if choice.sim_table {
                    safety.arg("--sim-table");
                }
                if let Some(readings) = choice.sim_readings {
                    safety.args(["--sim-readings", readings]);
                }
            } else {
                safety.env(sim::VIEW_VARIABLE, &address);
            }
            Some(SimWorld::shown_on(design_by_name(shape)?, viewer)?)
        }
        None => None,
    };
    let cameras = choice.cameras;
    // One option can name several cameras.
    let cameras = cameras
        .iter()
        .map(|name| open_camera(name, world.as_ref()))
        .collect::<anyhow::Result<Vec<_>>>()?
        .into_iter()
        .flatten()
        .collect();
    Ok(Devices {
        motors: GuardedBus::start(safety)?,
        cameras,
        hand: world.map(|world| Box::new(move |pulls: &[Option<f64>]| world.hold(pulls)) as Hand),
    })
}

/// The safety process lies in the same folder as this program.
fn safety_program() -> anyhow::Result<std::path::PathBuf> {
    // A test lies elsewhere, and `cargo test -p workbench` alone does not build it.
    #[cfg(test)]
    return safety_build::program();
    #[cfg(not(test))]
    beside_this_program()
}

/// Path of the safety process in the folder of this program. Fails when it is not built.
#[cfg(not(test))]
fn beside_this_program() -> anyhow::Result<std::path::PathBuf> {
    let mut path = std::env::current_exe()?;
    path.set_file_name(format!("safety-process{}", std::env::consts::EXE_SUFFIX));
    if !path.exists() {
        bail!(
            "{} is missing; run `cargo build --workspace`",
            path.display()
        );
    }
    Ok(path)
}

#[cfg(test)]
mod safety_build;

/// Width and height of the pictures of a simulated camera.
pub(crate) const PICTURE: [u32; 2] = [1920, 1080];
/// How many times smaller its pixels are than those of the camera that the faults belong to.
pub(crate) const SMALLER_PIXELS: f64 = 1.5;

/// Opens what one start option names: a simulated camera ("sim:front-poor"), one webcam
/// ("usb:2" or a part of its name) or every webcam ("usb").
pub(crate) fn open_camera(
    name: &str,
    world: Option<&SimWorld>,
) -> anyhow::Result<Vec<Box<dyn Camera>>> {
    let (backend, detail) = name.split_once(':').unwrap_or((name, ""));
    match backend {
        "usb" => Ok(webcam::open(detail)?),
        "sim" => {
            let world =
                world.context("a simulated camera needs simulated motors, or --sim-shape")?;
            let (place, poor) = match detail.strip_suffix("-poor") {
                Some(place) => (place, true),
                None => (detail, false),
            };
            let size = PICTURE;
            let small = |eye| sim::webcam(place, eye, Point3::new(0.0, 0.0, 0.24), 58.0, size);
            let around = |place| webcam_around(world, place, 55.0, size);
            // An arm with its true shape can have any size.
            let real = world.design().mesh.is_some();
            let mut model = match place {
                "front" if real => around([20.0, 25.0, 2.0]),
                "side" if real => around([80.0, 25.0, 2.0]),
                "front" => small(Point3::new(0.62, -0.42, 0.45)),
                "side" => small(Point3::new(-0.20, -0.75, 0.38)),
                other => match three_numbers(other) {
                    Some(place) => around(place),
                    None => bail!("there is no simulated camera named {other:?}"),
                },
            };
            model.name = place.into();
            let camera = SimCamera::new(world.clone(), model, size);
            Ok(vec![Box::new(if poor {
                camera.with_faults(
                    WebcamFaults::poor(place.len() as u64).with_smaller_pixels(SMALLER_PIXELS),
                )
            } else {
                camera
            })])
        }
        other => bail!("there is no camera backend named {other:?}; try \"sim:front\" or \"usb\""),
    }
}

/// Reads "20:25:2": direction and height in degrees about the middle of the arm, and the
/// distance in lengths of the arm.
fn three_numbers(place: &str) -> Option<[f64; 3]> {
    let numbers: Option<Vec<f64>> = place.split(':').map(|n| n.parse().ok()).collect();
    numbers?.try_into().ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_camera_can_stand_anywhere_around_an_arm() {
        let world = SimWorld::new(design_by_name("so101").unwrap(), sim::Clock::manual());
        let camera = open_camera("sim:110:50:1.5-poor", Some(&world)).unwrap();
        assert_eq!(camera[0].info().name, "110:50:1.5");
        assert!(open_camera("sim:110:50", Some(&world)).is_err());
    }

    #[test]
    fn an_unknown_camera_is_named_in_the_error() {
        for name in ["telescope", "sim:roof"] {
            let world = SimWorld::new(design_by_name("desktop").unwrap(), sim::Clock::manual());
            let error = open_camera(name, Some(&world)).err().unwrap().to_string();
            assert!(error.contains(name.trim_start_matches("sim:")), "{error}");
        }
    }
}
