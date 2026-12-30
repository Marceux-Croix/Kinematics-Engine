//! The command `replay`: runs a recorded session through a plugin, to try a version without an arm.

use plugins::{Slot, replay};
use session_log::SessionReader;
use std::{env, path::PathBuf, process::ExitCode, time::Instant};

const USAGE: &str = "usage: replay <session folder> <plugin folder> [--allow-program]";

fn main() -> ExitCode {
    let arguments: Vec<String> = env::args().skip(1).collect();
    let allow = arguments.iter().any(|a| a == "--allow-program");
    let folders: Vec<PathBuf> = arguments
        .iter()
        .filter(|a| !a.starts_with("--"))
        .map(PathBuf::from)
        .collect();
    let [session, plugin] = &folders[..] else {
        eprintln!("{USAGE}");
        return ExitCode::from(2);
    };
    let run = || -> Result<usize, Box<dyn std::error::Error>> {
        let session = SessionReader::open(session)?;
        let mut slot = Slot::load(plugin, allow, &[])?;
        Ok(replay(&session, &mut slot)?.calls)
    };
    let begun = Instant::now();
    match run() {
        Ok(0) => println!("This session holds nothing for a plugin of this type."),
        Ok(calls) => println!("{calls} calls answered in {:.1?}.", begun.elapsed()),
        Err(error) => {
            eprintln!("The replay ended: {error}");
            return ExitCode::FAILURE;
        }
    }
    ExitCode::SUCCESS
}
