//! Runs the arm's cycle 50 times a second, and passes commands in and reports out.

use crate::arm::Arm;
use protocol::{Answer, ArmState, Command, Draft, Hello, Preview};
use std::{
    sync::mpsc,
    thread,
    time::{Duration, Instant},
};
use tokio::sync::{oneshot, watch};

/// Time of one step of the control loop, 50 steps a second.
pub const CYCLE: Duration = Duration::from_millis(20);

/// A command, and where its answer goes.
pub type Asked = (Command, oneshot::Sender<Answer>);

/// The handle of the control loop, through which the rest of the program commands it
/// and reads it.
#[derive(Clone)]
pub struct Control {
    pub hello: watch::Receiver<Hello>,
    pub state: watch::Receiver<ArmState>,
    pub preview: watch::Receiver<Preview>,
    /// The draft of a learning run, kept apart from the model in `hello`.
    pub draft: watch::Receiver<Draft>,
    commands: mpsc::Sender<Asked>,
}

impl Control {
    /// Passes a command on. `None` when the control loop has ended.
    pub async fn ask(&self, command: Command) -> Option<Answer> {
        let (answer, answered) = oneshot::channel();
        self.commands.send((command, answer)).ok()?;
        answered.await.ok()
    }
}

/// Starts the control loop on its own thread, which owns the arm from then on.
pub fn start(mut arm: Arm) -> anyhow::Result<Control> {
    let (tell_hello, hello) = watch::channel(arm.hello());
    let (tell_state, state) = watch::channel(arm.cycle());
    let (tell_preview, preview) = watch::channel(Preview::default());
    let (tell_draft, draft) = watch::channel(Draft::default());
    let (commands, received) = mpsc::channel::<Asked>();
    thread::Builder::new()
        .name("control".into())
        .spawn(move || {
            let mut next = Instant::now();
            loop {
                for (command, answer) in received.try_iter() {
                    let _ = answer.send(arm.obey(command).into());
                }
                let state = arm.cycle();
                if arm.take_changed() {
                    tell_hello.send_replace(arm.hello());
                }
                if let Some(draft) = arm.take_draft() {
                    tell_draft.send_replace(draft);
                }
                if let Some(preview) = arm.take_preview() {
                    tell_preview.send_replace(preview);
                }
                if tell_state.send(state).is_err() {
                    return;
                }
                next = (next + CYCLE).max(Instant::now());
                thread::sleep(next - Instant::now());
            }
        })?;
    Ok(Control {
        hello,
        state,
        preview,
        draft,
        commands,
    })
}
