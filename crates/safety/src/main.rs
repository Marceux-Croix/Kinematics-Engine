//! The safety process: opens the motors, obeys checked requests from its input
//! and reports every cycle on its output. It holds the arm when the input ends.

use anyhow::bail;
use clap::Parser;
use device::MotorBus;
use safety::{
    Guard, Limits,
    messages::{Report, Request},
};
use sim::{Clock, SimMotorBus, SimWorld, design_by_name};
use std::{
    io::{self, BufRead, Write},
    net::SocketAddr,
    sync::mpsc::{self, TryRecvError},
    thread,
    time::{Duration, Instant},
};

const CYCLE: Duration = Duration::from_millis(20);

/// Owns the motors. The main program starts it; do not start it by hand.
#[derive(Parser)]
struct Options {
    /// Where the motors are, for example "sim:desktop".
    #[arg(long)]
    motors: String,

    /// Where simulated cameras listen for the true pose of a simulated arm.
    #[arg(long)]
    sim_view: Option<SocketAddr>,
}

fn main() -> anyhow::Result<()> {
    let options = Options::parse();
    match open_motors(&options).and_then(|bus| Ok(Guard::new(bus, Limits::default())?)) {
        Ok(guard) => run(guard),
        Err(error) => tell(&Report::Failed {
            reason: error.to_string(),
        }),
    }
}

/// The only place in the whole program that opens a motor backend.
fn open_motors(options: &Options) -> anyhow::Result<Box<dyn MotorBus>> {
    let name = &options.motors;
    let (backend, detail) = name.split_once(':').unwrap_or((name, ""));
    match backend {
        "sim" => {
            let world = SimWorld::new(design_by_name(detail)?, Clock::real());
            if let Some(viewer) = options.sim_view {
                world.show_to(viewer)?;
            }
            Ok(Box::new(SimMotorBus::new(world)))
        }
        other => bail!("there is no motor backend named {other:?}; try \"sim:desktop\""),
    }
}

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
        };
        if tell(&report).is_err() {
            guard.stop("The main program ended.");
            return Ok(());
        }
        next = (next + CYCLE).max(Instant::now());
        thread::sleep(next - Instant::now());
    }
}

fn tell(report: &Report) -> anyhow::Result<()> {
    let mut output = io::stdout().lock();
    serde_json::to_writer(&mut output, report)?;
    output.write_all(b"\n")?;
    Ok(output.flush()?)
}
