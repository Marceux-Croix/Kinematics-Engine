//! One way to run plugins, whatever they are made of: a WebAssembly component or a program.

use crate::{
    interface::{Answer, Call, Kind},
    manifest::{Manifest, ManifestError, Run},
    process::{PICTURE_ROOM, ProcessRunner},
    wasm::WasmRunner,
};
use std::{path::Path, time::Duration};
use thiserror::Error;

/// Why a plugin gave no good answer. The words complete "The plugin failed: ".
#[derive(Debug, Error)]
pub enum Fault {
    /// The manifest was not taken.
    #[error(transparent)]
    Manifest(#[from] ManifestError),
    /// The file cannot be loaded or started. Holds the reason.
    #[error("it does not load: {0}")]
    Load(String),
    /// A program plugin that the user did not allow.
    #[error("it is a program with all your rights, and nobody allowed it")]
    NotAllowed,
    /// A driver that the user did not approve.
    #[error("it is a driver, which can move the machine, and nobody allowed it")]
    Unapproved,
    /// It ended or failed inside a call. Holds the reason.
    #[error("it crashed: {0}")]
    Crash(String),
    /// No answer within the time limit.
    #[error("it took too long")]
    Slow,
    /// An answer that does not fit the call, or a plugin of the wrong type. Holds the reason.
    #[error("{0}")]
    Nonsense(String),
}

/// Longest time for one answer.
pub const PATIENCE: Duration = Duration::from_millis(1500);

/// A loaded plugin that answers calls, one at a time.
///
/// An implementation must wait no longer than the time limit for an answer, also when the plugin
/// hangs, and report each failure as a `Fault`. It does not check that the answer fits the call:
/// the caller does that.
pub trait Runner: Send {
    /// Sends one call and returns the answer.
    ///
    /// Fails with `Fault::Slow` after the time limit, `Fault::Crash` when the plugin ends or fails,
    /// and `Fault::Nonsense` for an answer that cannot be read or a call of another plugin type.
    fn call(&mut self, call: &Call) -> Result<Answer, Fault>;

    /// Sets the longest time for one answer. From now on a slow program is told to end (its input
    /// closes) before it is made to, so that a driver can put its devices at rest.
    fn drive(&mut self, patience: Duration);
}

/// Loads the plugin in the way that its manifest names, with `PATIENCE` as time limit.
/// `allow_process` tells whether the user allowed this plugin to run as a program.
pub fn load(
    folder: &Path,
    manifest: &Manifest,
    allow_process: bool,
) -> Result<Box<dyn Runner>, Fault> {
    let file = folder.join(&manifest.file);
    Ok(match manifest.run {
        Run::Wasm => Box::new(WasmRunner::load(&file, manifest.kind, PATIENCE)?),
        Run::Process if allow_process => {
            // A driver gets no pictures, so it needs no room for them.
            let room = match manifest.kind {
                Kind::Driver => 1,
                _ => PICTURE_ROOM,
            };
            Box::new(ProcessRunner::start(
                &file,
                &manifest.arguments,
                PATIENCE,
                room,
            )?)
        }
        Run::Process => return Err(Fault::NotAllowed),
    })
}
