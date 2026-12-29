//! Runs a plugin as a program of its own. Calls and answers are JSON, one per line
//! of its input and output. Pictures lie in a file that both sides map into their
//! memory; its path is the last argument of the program.

use crate::{
    interface::{Answer, Call, Picture},
    runner::{Fault, Runner},
};
use memmap2::MmapMut;
use serde::Serialize;
use std::{
    io::{self, BufRead, BufReader, Write},
    path::Path,
    process::{Child, ChildStdin, Command, Stdio},
    sync::mpsc,
    thread,
    time::{Duration, Instant},
};
use tempfile::NamedTempFile;

pub struct ProcessRunner {
    child: Child,
    /// `None` once the program was told to end.
    input: Option<ChildStdin>,
    answers: mpsc::Receiver<String>,
    shared: NamedTempFile,
    memory: MmapMut,
    patience: Duration,
    /// Whether the program gets time to end by itself.
    drives: bool,
}

/// Time that a driver has to put its devices at rest and end.
const GRACE: Duration = Duration::from_millis(500);

/// Room for the pictures of the largest call.
pub const PICTURE_ROOM: u64 = 256 << 20;

/// A picture in the shared memory.
#[derive(Serialize)]
struct Placed {
    width: u32,
    height: u32,
    offset: usize,
}

/// `Call` with its pictures in shared memory. The other calls stay as they are.
#[derive(Serialize)]
#[serde(tag = "call", rename_all = "snake_case")]
enum Shown<'a> {
    Start {
        first: Placed,
        moving: Vec<Placed>,
        settings: &'a [crate::Setting],
    },
    Next {
        now: Placed,
    },
}

/// Linux refuses to start a program that is still open for writing, for example just
/// after it was copied into its folder. That passes in a moment.
fn spawn_when_free(command: &mut Command) -> io::Result<Child> {
    const TRIES: usize = 50;
    const PAUSE: Duration = Duration::from_millis(20);
    for _ in 1..TRIES {
        match command.spawn() {
            Err(error) if error.kind() == io::ErrorKind::ExecutableFileBusy => {
                thread::sleep(PAUSE);
            }
            result => return result,
        }
    }
    command.spawn()
}

impl ProcessRunner {
    /// `room` is the size of the shared memory in bytes.
    pub fn start(
        file: &Path,
        arguments: &[String],
        patience: Duration,
        room: u64,
    ) -> Result<Self, Fault> {
        let load = |error: std::io::Error| Fault::Load(error.to_string());
        let shared = NamedTempFile::new().map_err(load)?;
        shared.as_file().set_len(room).map_err(load)?;
        // The file is ours, and the plugin only reads it.
        let memory = unsafe { MmapMut::map_mut(shared.as_file()) }.map_err(load)?;
        let mut command = Command::new(file);
        command
            .args(arguments)
            .arg(shared.path())
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::null());
        let mut child = spawn_when_free(&mut command).map_err(load)?;
        let input = child.stdin.take().expect("input is piped");
        let output = BufReader::new(child.stdout.take().expect("output is piped"));
        let (tell, answers) = mpsc::channel();
        thread::spawn(move || {
            for line in output.lines().map_while(Result::ok) {
                if tell.send(line).is_err() {
                    return;
                }
            }
        });
        Ok(Self {
            child,
            input: Some(input),
            drives: false,
            answers,
            shared,
            memory,
            patience,
        })
    }

    /// Copies pictures into the shared memory, one after the other.
    fn place(&mut self, pictures: &[&Picture]) -> Result<Vec<Placed>, Fault> {
        let mut offset = 0;
        let mut placed = vec![];
        for picture in pictures {
            let end = offset + picture.pixels.len();
            let room = self.memory.get_mut(offset..end);
            let room = room.ok_or_else(|| Fault::Nonsense("the pictures are too large".into()))?;
            room.copy_from_slice(&picture.pixels);
            placed.push(Placed {
                width: picture.width,
                height: picture.height,
                offset,
            });
            offset = end;
        }
        Ok(placed)
    }

    fn message(&mut self, call: &Call) -> Result<String, Fault> {
        let text = match call {
            Call::Start {
                first,
                moving,
                settings,
            } => {
                let all: Vec<&Picture> = std::iter::once(first).chain(moving).collect();
                let mut placed = self.place(&all)?.into_iter();
                let first = placed.next().expect("the first picture was placed");
                serde_json::to_string(&Shown::Start {
                    first,
                    moving: placed.collect(),
                    settings,
                })
            }
            Call::Next { now } => {
                let now = self.place(&[now])?.remove(0);
                serde_json::to_string(&Shown::Next { now })
            }
            other => serde_json::to_string(other),
        };
        text.map_err(|error| Fault::Nonsense(error.to_string()))
    }
}

impl Runner for ProcessRunner {
    fn drive(&mut self, patience: Duration) {
        self.patience = patience;
        self.drives = true;
    }

    fn call(&mut self, call: &Call) -> Result<Answer, Fault> {
        let mut line = self.message(call)?;
        line.push('\n');
        let ended = || Fault::Crash("it ended".into());
        let input = self.input.as_mut().ok_or_else(ended)?;
        let sent = input
            .write_all(line.as_bytes())
            .and_then(|()| input.flush());
        sent.map_err(|_| Fault::Crash("it ended".into()))?;
        let answer = match self.answers.recv_timeout(self.patience) {
            Ok(answer) => answer,
            Err(mpsc::RecvTimeoutError::Timeout) => {
                // A late answer would be taken for the answer to the next call.
                if self.drives {
                    self.input = None;
                } else {
                    let _ = self.child.kill();
                }
                return Err(Fault::Slow);
            }
            Err(mpsc::RecvTimeoutError::Disconnected) => {
                return Err(Fault::Crash("it ended".into()));
            }
        };
        serde_json::from_str(&answer)
            .map_err(|error| Fault::Nonsense(format!("it does not speak the interface: {error}")))
    }
}

impl Drop for ProcessRunner {
    fn drop(&mut self) {
        self.input = None;
        if self.drives {
            let start = Instant::now();
            while start.elapsed() < GRACE && matches!(self.child.try_wait(), Ok(None)) {
                thread::sleep(Duration::from_millis(5));
            }
        }
        let _ = self.child.kill();
        let _ = self.child.wait();
        let _ = self.shared.as_file().set_len(0);
    }
}
