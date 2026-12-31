//! The workbench: starts the safety process, opens the cameras and serves the
//! window that shows, teaches and moves the arm.

mod api;
mod archive;
mod arm;
mod bumps;
mod control;
mod correcting;
mod desk;
mod devices;
mod draft_model;
mod drafts;
mod drive_bus;
mod early_drafts;
mod following;
mod helps;
mod knowledge;
#[cfg(test)]
mod learned_like;
mod learning;
mod limits;
mod looking;
mod overlay;
mod own_limits;
mod part_shapes;
mod pictures;
mod planning;
mod plugin_desk;
mod record;
mod recorded_camera;
mod resting;
mod server;
mod tip_look;
mod uncounted;
mod weighing;
mod zero;

use arm::{Arm, Parts};
use clap::Parser;
use desk::Desk;
use following::Following;
use knowledge::Knowledge;
use plugin_desk::PluginDesk;
use std::{net::SocketAddr, path::PathBuf};

/// Shows the arm, learns it and moves it.
#[derive(Parser)]
struct Options {
    /// Where the motors are: "sim:desktop", "sim:bare", "sim:stickered",
    /// "sim:gripper", "sim:so101", "sim:cr10+gripper", "sim:tm12+gripper" or "sim:random:<seed>:<joints>", or
    /// "plugin:<name>" for a driver plugin, which also needs --allow-program <name>. "usb" or
    /// "usb:<port>" finds real motors.
    #[arg(long, default_value = "sim:desktop")]
    motors: String,

    /// For open-loop steppers on USB: the full steps of the motor for one turn (usually 200) times
    /// the microsteps that are set on its driver, for example 3200.
    #[arg(long)]
    steps_per_turn: Option<u32>,

    /// Where a picture comes from: "sim:front", "sim:side" or "sim:110:50:1.5" (direction,
    /// height and distance about the arm), with "-poor" at the
    /// end for a poor webcam. "usb" is every webcam of this computer, and "usb:2" or
    /// "usb:<part of the name>" is one of them; `arm cameras` lists them. Repeat for more
    /// cameras.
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

    /// Folder for the plugins.
    #[arg(long, default_value = "plugins")]
    plugins: PathBuf,

    /// Folder with the files of the neural tracker.
    #[arg(long, default_value = "models/locotrack")]
    tracker_files: PathBuf,

    /// Lets the named plugin run as a program with all your rights, and approves a
    /// driver. Repeat for more.
    #[arg(long)]
    allow_program: Vec<String>,

    /// For a driver plugin that simulates an arm: the arm that simulated cameras see,
    /// for example "cr10".
    #[arg(long)]
    sim_shape: Option<String>,

    /// Puts a simulated arm on a hard table, which it can then touch.
    #[arg(long)]
    sim_table: bool,

    /// What the motors of a simulated arm report about their effort: "load" (the usual),
    /// "cheap-load", "servo-power", "stepper-power" or "none".
    #[arg(long)]
    sim_readings: Option<String>,

    /// Keeps the pictures of each learning run in the session record. They need
    /// about 1.3 GB for each camera and run.
    #[arg(long)]
    record_pictures: bool,

    /// Keeps the learned model in this file, so that a restart has it. Without it, the
    /// program learns again after each start.
    #[arg(long)]
    keep: Option<PathBuf>,
}

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let options = Options::parse();
    let devices = devices::open(devices::Choice {
        motors: &options.motors,
        steps_per_turn: options.steps_per_turn,
        cameras: &options.camera,
        plugins: &options.plugins,
        allowed: &options.allow_program,
        sim_shape: options.sim_shape.as_deref(),
        sim_table: options.sim_table,
        sim_readings: options.sim_readings.as_deref(),
    })?;
    let pictures = pictures::start(devices.cameras);
    let recorder = record::Recorder::start(&options.sessions, &pictures.cameras, &devices.motors)?;
    let plugins = PluginDesk::new(
        &options.plugins,
        options.sessions.clone(),
        options.allow_program,
    );
    let mut arm = Arm::new(Parts {
        bus: devices.motors,
        cameras: pictures.shared.clone(),
        // The program knows nothing about a machine before it has learned it.
        knowledge: Knowledge::default(),
        recorder,
        desk: Desk::new(options.sequences),
        plugins: plugins.clone(),
        following: Following::new(options.tracker_files),
        record_pictures: options.record_pictures,
        hand: devices.hand,
    })?;
    if let Some(path) = options.keep {
        arm.keep_in(path);
    }
    let control = control::start(arm)?;
    let address = SocketAddr::from(([127, 0, 0, 1], options.port));
    println!("Open http://localhost:{} in a browser.", options.port);
    server::run(address, options.ui, control, pictures, plugins).await
}
