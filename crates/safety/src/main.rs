//! The safety process: opens the motors, outputs and inputs, obeys checked requests from its
//! standard input and reports every cycle on its standard output. It stops and holds the arm when
//! the core closes either of them.

use anyhow::{Context, bail};
use clap::Parser;
use device::{InputBus, MotorBus, OutputBus};
use plugins::{DriverBus, Shelf};
use safety::{
    Guard, Limits,
    messages::{Report, Request},
};
use sim::{
    Clock, Gears, HardTable, Readings, SimChannels, SimMotorBus, SimWorld, Stepping, SteppingBus,
    design_by_name,
};
use std::{
    io::{self, BufRead, Write},
    net::SocketAddr,
    path::PathBuf,
    sync::mpsc::{self, TryRecvError},
    thread,
    time::{Duration, Instant},
};
use usb_motors::StepsPerTurn;

/// Time of one control cycle.
const CYCLE: Duration = Duration::from_millis(20);

/// Owns the motors and outputs. The main program starts it; do not start it by hand.
#[derive(Parser)]
struct Options {
    /// Where the motors are, for example "sim:desktop", "plugin:<name>", "usb" for the only USB port, or
    /// "usb:<port>", also with several ports and commas between them.
    #[arg(long)]
    motors: String,

    /// Steps for one turn of open-loop steppers on USB: the full steps of the motor for one turn
    /// (usually 200) times the microsteps of its driver.
    #[arg(long)]
    steps_per_turn: Option<StepsPerTurn>,

    /// Where simulated cameras listen for the true pose of a simulated arm.
    #[arg(long)]
    sim_view: Option<SocketAddr>,

    /// Puts a simulated arm on a hard table with gears that give way, so that it can touch it.
    #[arg(long)]
    sim_table: bool,

    /// What the simulated motors report about their effort: "load", "cheap-load",
    /// "servo-power", "stepper-power" or "none". "steps" makes them steppers that only count.
    #[arg(long, default_value = "load")]
    sim_readings: String,

    /// Folder with the plugins, for a driver plugin.
    #[arg(long, default_value = "plugins")]
    plugins: PathBuf,

    /// A driver plugin that the user approved. Repeat for more.
    #[arg(long)]
    allow_program: Vec<String>,
}

/// The interfaces to the hardware. One backend can stand behind all of them.
struct Devices {
    motors: Box<dyn MotorBus>,
    /// The other outputs and the inputs, when the backend has any.
    channels: Option<(Box<dyn OutputBus>, Box<dyn InputBus>)>,
    limits: Limits,
}

fn main() -> anyhow::Result<()> {
    let options = Options::parse();
    let guard = open_devices(&options).and_then(|devices| {
        let guard = Guard::new(devices.motors, devices.limits)?;
        Ok(match devices.channels {
            Some((outputs, inputs)) => guard.with_channels(outputs, inputs)?,
            None => guard,
        })
    });
    match guard {
        Ok(guard) => run(guard),
        Err(error) => tell(&Report::Failed {
            reason: error.to_string(),
        }),
    }
}

/// Opens the backend that `--motors` names: `sim:<design>`, `plugin:<driver name>`, `usb` or
/// `usb:<port>`. This is the only place in the whole program that opens a motor or output backend.
fn open_devices(options: &Options) -> anyhow::Result<Devices> {
    let name = &options.motors;
    let (backend, detail) = name.split_once(':').unwrap_or((name, ""));
    match backend {
        "sim" => {
            let world = SimWorld::new(design_by_name(detail)?, Clock::real());
            if let Some(viewer) = options.sim_view {
                world.show_to(viewer)?;
            }
            if options.sim_table {
                world.put_on(HardTable::desk(), Gears::hobby());
            }
            let design = world.design().channels.clone();
            let channels = SimChannels::of(design, world.clock().clone());
            let name = &options.sim_readings;
            let motors: Box<dyn MotorBus> = match Stepping::by_name(name) {
                Some(stepping) => Box::new(SteppingBus::new(world, stepping)),
                None => {
                    let readings = Readings::by_name(name)
                        .with_context(|| format!("there are no readings {name:?}"))?;
                    Box::new(SimMotorBus::with_readings(world, readings))
                }
            };
            Ok(Devices {
                motors,
                channels: Some((Box::new(channels.clone()), Box::new(channels))),
                limits: Limits::default(),
            })
        }
        "plugin" => {
            let shelf = Shelf::new(&options.plugins);
            let (folder, manifest) = shelf
                .find(detail)
                .with_context(|| format!("there is no plugin named {detail:?}"))?;
            let allowed = options.allow_program.contains(&manifest.name);
            let driver = DriverBus::load(&folder, allowed)
                .with_context(|| format!("the driver {detail:?} cannot be used"))?;
            Ok(Devices {
                motors: Box::new(driver.clone()),
                channels: Some((Box::new(driver.clone()), Box::new(driver))),
                limits: Limits::default(),
            })
        }
        "usb" => Ok(Devices {
            motors: Box::new(usb_motors::open(detail, options.steps_per_turn)?),
            channels: None,
            limits: Limits::real_motors(),
        }),
        other => bail!(
            "there is no motor backend named {other:?}; try \"sim:desktop\", \"usb\" or \
             \"plugin:<name>\""
        ),
    }
}

/// Runs the control loop until the core is gone, then stops the arm. A thread reads the requests,
/// so that a silent core does not hold up the cycles.
fn run(mut guard: Guard) -> anyhow::Result<()> {
    let (forward, requests) = mpsc::channel::<Request>();
    thread::spawn(move || {
        for line in io::stdin().lock().lines().map_while(Result::ok) {
            // A line that is not a request counts for nothing, not even as a
            // sign of life.
            if let Ok(request) = serde_json::from_str(&line)
                && forward.send(request).is_err()
            {
                return;
            }
        }
    });
    tell(&Report::Channels {
        outputs: guard.outputs(),
        inputs: guard.inputs(),
    })?;
    tell(&Report::Motors {
        motors: guard.motors(),
    })?;
    let start = Instant::now();
    let mut next = start;
    loop {
        loop {
            match requests.try_recv() {
                Ok(request) => guard.obey(request, start.elapsed()),
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    guard.stop("The main program ended.");
                    return Ok(());
                }
            }
        }
        guard.cycle(start.elapsed());
        let report = Report::Cycle {
            mode: guard.mode(),
            reason: guard.reason().map(String::from),
            states: guard.states(),
            outputs: guard.output_values(),
            readings: guard.readings(),
        };
        if tell(&report).is_err() {
            guard.stop("The main program ended.");
            return Ok(());
        }
        next = (next + CYCLE).max(Instant::now());
        thread::sleep(next - Instant::now());
    }
}

/// Writes one report as a JSON line and flushes it. Fails when the core is gone.
fn tell(report: &Report) -> anyhow::Result<()> {
    let mut output = io::stdout().lock();
    serde_json::to_writer(&mut output, report)?;
    output.write_all(b"\n")?;
    Ok(output.flush()?)
}
