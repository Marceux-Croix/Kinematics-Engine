//! The command line for a running workbench. It sends the same commands as the
//! window.

mod cameras;
mod connection;
mod devices;
mod export;
mod joint_words;
mod template;
mod words;

use anyhow::bail;
use clap::{Parser, Subcommand};
use connection::Connection;
use protocol::Command;
use std::path::{Path, PathBuf};

/// Controls the arm of a running workbench.
#[derive(Parser)]
#[command(name = "arm")]
struct Options {
    /// Port of the workbench on this computer.
    #[arg(long, default_value_t = 8740)]
    port: u16,

    #[command(subcommand)]
    task: Task,
}

// What `arm` can be asked to do. A plain comment, because clap can show a doc comment
// as help text.
#[derive(Subcommand)]
enum Task {
    /// Shows what the arm does now.
    Status,
    /// Confirms that nobody is near the arm. Only a person may say this.
    AreaIsClear,
    /// Stops the arm at once, and puts every output at rest.
    Stop,
    /// Lists the outputs and inputs of the machine, and the motors that move
    /// nothing that the cameras can see.
    Devices,
    /// Sets an output, for example a pump or a heater.
    Output {
        /// The name of the output, as `devices` lists it.
        id: String,
        /// In the unit of the output.
        #[arg(allow_negative_numbers = true)]
        value: f64,
    },
    /// Lists the webcams of this computer, and takes no picture. No workbench is needed.
    Cameras,
    /// Learns the arm and its limits.
    Learn,
    /// Finds a camera again that was moved.
    LookAgain,
    /// For motors that only count their steps: looks whether the machine stands in its start
    /// position. When `status` says that it stands a little beside it, the machine goes there.
    CheckStart,
    /// Confirms that such a machine stands exactly where its learning began. Only a person may say
    /// this.
    StandsAtStart,
    /// Moves one joint. Joints are numbered from 1.
    Joint {
        joint: usize,
        /// Degrees. For a sliding joint millimeters, or the units of the model
        /// before it has a size.
        #[arg(allow_negative_numbers = true)]
        position: f64,
    },
    /// Moves the tip to a place, in the units of the model.
    #[command(allow_negative_numbers = true)]
    Tip {
        x: f64,
        y: f64,
        z: f64,
        /// Which tip, for a machine with several. `status` lists them, from 1.
        #[arg(long)]
        tip: Option<usize>,
    },
    /// Opens or closes the gripper.
    Gripper {
        #[arg(value_parser = ["open", "close"])]
        how: String,
    },
    /// Gives the arm its size: the distance between the axes of two joints.
    Length {
        /// The first joint, numbered from 1.
        first: usize,
        /// The joint next to it.
        second: usize,
        /// The distance between their axes.
        millimeters: f64,
    },
    /// Works with motion sequences.
    #[command(subcommand)]
    Sequence(SequenceTask),
    /// Writes the learned arm to a URDF file, or to a MuJoCo file (MJCF) when the
    /// name ends in ".xml" or ".mjcf" or the format says so. The solid shapes of a URDF
    /// file go into mesh files beside it.
    Export {
        file: PathBuf,
        #[arg(long, value_parser = ["urdf", "mjcf"])]
        format: Option<String>,
    },
    /// Sends any command as JSON, for example '{"type":"stop"}'.
    Send { json: String },
    /// Makes a new plugin from a template, builds it and runs its test. No
    /// workbench is needed.
    NewPlugin(template::NewPlugin),
}

// What `arm sequence` can be asked to do.
#[derive(Subcommand)]
enum SequenceTask {
    /// Lists the saved sequences.
    List,
    /// Opens a saved sequence.
    Open {
        /// A name that `sequence list` shows.
        name: String,
    },
    /// Adds the present position as a step.
    Add {
        /// Name of the step. Without one, the step gets a number.
        name: Option<String>,
    },
    /// Saves the open sequence under its name.
    Save,
    /// Checks every step, and moves nothing.
    Check,
    /// Runs the open sequence.
    Run {
        /// Confirms that nobody is near the arm.
        #[arg(long)]
        area_is_clear: bool,
    },
    /// Holds the running sequence.
    Pause,
    /// Lets a held sequence go on.
    Resume,
}

fn main() -> anyhow::Result<()> {
    let options = Options::parse();
    if let Task::NewPlugin(wanted) = &options.task {
        return template::make(wanted);
    }
    if let Task::Cameras = options.task {
        print!("{}", cameras::describe(&webcam::list()?));
        return Ok(());
    }
    let workbench = Connection::to(options.port);
    let index = |joint: usize| match joint.checked_sub(1) {
        Some(index) => Ok(index),
        None => bail!("joints are numbered from 1"),
    };
    let command = match options.task {
        Task::Status => {
            let model = workbench.hello()?.model;
            print!("{}", words::describe(model.as_ref(), &workbench.state()?));
            return Ok(());
        }
        Task::Devices => {
            let (hello, state) = (workbench.hello()?, workbench.state()?);
            print!("{}", devices::describe(&hello, &state));
            return Ok(());
        }
        Task::Output { id, value } => Command::SetOutput { output: id, value },
        Task::Export { file, format } => {
            let format = format.unwrap_or_else(|| format_of(&file).into());
            for written in export::export(&workbench, &file, &format)? {
                println!("Wrote {}.", written.display());
            }
            return Ok(());
        }
        Task::Sequence(SequenceTask::List) => {
            for name in workbench.hello()?.saved {
                println!("{name}");
            }
            return Ok(());
        }
        Task::NewPlugin(_) | Task::Cameras => unreachable!("answered before"),
        Task::AreaIsClear => Command::AreaIsClear,
        Task::Stop => Command::Stop,
        Task::Learn => Command::Learn,
        Task::LookAgain => Command::LookAgain,
        Task::CheckStart => Command::CheckStart,
        Task::StandsAtStart => Command::StandsAtStart {
            it_stands_there: true,
        },
        Task::Joint { joint, position } => {
            let joint = index(joint)?;
            let model = workbench.hello()?.model;
            Command::SetJoint {
                joint,
                position: joint_words::typed(model.as_ref(), joint, position),
            }
        }
        Task::Tip { x, y, z, tip } => Command::MoveTip {
            place: [x, y, z],
            tip: tip
                .map(|number| {
                    number
                        .checked_sub(1)
                        .ok_or_else(|| anyhow::anyhow!("tips are numbered from 1"))
                })
                .transpose()?,
        },
        Task::Gripper { how } => Command::Gripper {
            open: how == "open",
        },
        Task::Length {
            first,
            second,
            millimeters,
        } => Command::SetLength {
            joints: [index(first)?, index(second)?],
            millimeters,
        },
        Task::Sequence(task) => sequence_command(task),
        Task::Send { json } => serde_json::from_str(&json)?,
    };
    let waits = !matches!(
        command,
        Command::Stop
            | Command::Pause { .. }
            | Command::SetOutput { .. }
            // The job goes on, and the command that started it waits for its end.
            | Command::WeightIsFastened { .. }
    );
    let answer = workbench.ask(&command)?;
    if !answer.ok {
        bail!("{}", answer.reason.unwrap_or_default());
    }
    if waits {
        let end = workbench.wait_until_rest(|state| {
            if let Some(done) = state.learning {
                eprint!("\rLearning: {:.0}%  ", 100.0 * done);
            }
        })?;
        if let Some(notice) = &end.notice {
            println!("{notice}");
        }
        // A check of the start position that did not help says why here.
        let check = end
            .start_check
            .filter(|c| Some(&c.why) != end.notice.as_ref());
        if let Some(check) = check {
            println!("{}", check.why);
        }
    }
    Ok(())
}

/// The export format that the name of a file asks for: "mjcf" for ".xml" or ".mjcf",
/// else "urdf".
fn format_of(file: &Path) -> &'static str {
    let ends = |end: &str| {
        let extension = file.extension();
        extension.is_some_and(|e| e.eq_ignore_ascii_case(end))
    };
    if ends("xml") || ends("mjcf") {
        "mjcf"
    } else {
        "urdf"
    }
}

/// The command for a sequence task. `List` sends none and is handled before.
fn sequence_command(task: SequenceTask) -> Command {
    match task {
        SequenceTask::List => unreachable!("answered before"),
        SequenceTask::Open { name } => Command::OpenSequence { name },
        SequenceTask::Add { name } => Command::AddStep { name, tip: false },
        SequenceTask::Save => Command::SaveSequence,
        SequenceTask::Check => Command::CheckSequence,
        SequenceTask::Run { area_is_clear } => Command::RunSequence { area_is_clear },
        SequenceTask::Pause => Command::Pause { paused: true },
        SequenceTask::Resume => Command::Pause { paused: false },
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use clap::CommandFactory;

    #[test]
    fn the_options_are_consistent() {
        Options::command().debug_assert();
    }

    #[test]
    fn the_name_of_the_file_picks_the_format() {
        for (name, format) in [
            ("a.urdf", "urdf"),
            ("a", "urdf"),
            ("a.XML", "mjcf"),
            ("a.mjcf", "mjcf"),
        ] {
            assert_eq!(format_of(Path::new(name)), format, "{name}");
        }
    }

    #[test]
    fn negative_numbers_are_values_and_not_options() {
        let parsed = Options::try_parse_from(["arm", "joint", "2", "-30"]).unwrap();
        assert!(matches!(parsed.task, Task::Joint { joint: 2, position } if position == -30.0));
        let parsed = Options::try_parse_from(["arm", "tip", "0.1", "-0.2", "0.3"]).unwrap();
        assert!(matches!(parsed.task, Task::Tip { y, .. } if y == -0.2));
    }
}
