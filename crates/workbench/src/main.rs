//! The workbench: opens the chosen devices and serves the window that shows and
//! moves the arm.

mod control;
mod devices;
mod pictures;
mod protocol;
mod server;

use clap::Parser;
use std::{net::SocketAddr, path::PathBuf};

/// Shows the arm and moves its joints.
#[derive(Parser)]
struct Options {
    /// Where the motors are: "sim:desktop" or "sim:random:<seed>:<joints>".
    #[arg(long, default_value = "sim:desktop")]
    motors: String,

    /// Where a picture comes from: "sim:front" or "sim:side". Repeat for more.
    #[arg(long, default_values_t = [String::from("sim:front"), String::from("sim:side")])]
    camera: Vec<String>,

    /// Port on this computer. The workbench is never reachable from another one.
    #[arg(long, default_value_t = 8740)]
    port: u16,

    /// Folder with the built window.
    #[arg(long, default_value = "ui/dist")]
    ui: PathBuf,
}

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let options = Options::parse();
    let devices = devices::open(&options.motors, &options.camera)?;
    let pictures = pictures::start(devices.cameras);
    let control = control::start(devices.motors, devices.known_model)?;
    let address = SocketAddr::from(([127, 0, 0, 1], options.port));
    println!("Open http://localhost:{} in a browser.", options.port);
    server::run(address, options.ui, control, pictures).await
}
