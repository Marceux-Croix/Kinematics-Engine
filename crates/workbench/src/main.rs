//! The workbench: starts the safety process, opens the cameras and serves the
//! window that shows, teaches and moves the arm.

mod api;
mod arm;
mod bumps;
mod control;
mod desk;
mod devices;
mod knowledge;
mod learning;
mod overlay;
mod pictures;
mod planning;
mod record;
mod server;

use arm::{Arm, Parts};
use clap::Parser;
use desk::Desk;
use knowledge::Knowledge;
use std::{net::SocketAddr, path::PathBuf};

/// Shows the arm, learns it and moves it.
#[derive(Parser)]
struct Options {
    /// Where the motors are: "sim:desktop", "sim:bare", "sim:stickered" or
    /// "sim:random:<seed>:<joints>".
    #[arg(long, default_value = "sim:desktop")]
    motors: String,

    /// Where a picture comes from: "sim:front" or "sim:side", with "-poor" at the
    /// end for a poor webcam. Repeat for more cameras.
    #[arg(long, default_values_t = [String::from("sim:front-poor"), String::from("sim:side-poor")])]
    camera: Vec<String>,

    /// Port on this computer. The workbench is never reachable from another one.
    #[arg(long, default_value_t = 8740)]
    port: u16,

    /// Folder with the built window.
    #[arg(long, default_value = "ui/dist")]
    ui: PathBuf,

    /// Folder for the session records.
    #[arg(long, default_value = "sessions")]
    sessions: PathBuf,

    /// Folder for the motion sequences.
    #[arg(long, default_value = "sequences")]
    sequences: PathBuf,
}

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let options = Options::parse();
    let devices = devices::open(&options.motors, &options.camera)?;
    let pictures = pictures::start(devices.cameras);
    let recorder = record::Recorder::start(&options.sessions, &pictures.cameras, &devices.motors)?;
    let arm = Arm::new(Parts {
        bus: devices.motors,
        cameras: pictures.shared.clone(),
        knowledge: Knowledge {
            model: devices.known_model,
            floor: devices.known_floor,
            ..Knowledge::default()
        },
        recorder,
        desk: Desk::new(options.sequences),
        hand: devices.hand,
    })?;
    let control = control::start(arm)?;
    let address = SocketAddr::from(([127, 0, 0, 1], options.port));
    println!("Open http://localhost:{} in a browser.", options.port);
    server::run(address, options.ui, control, pictures).await
}
