//! One way to run plugins, whatever they are made of.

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
    #[error(transparent)]
    Manifest(#[from] ManifestError),
    #[error("it does not load: {0}")]
    Load(String),
    #[error("it is a program with all your rights, and nobody allowed it")]
    NotAllowed,
    #[error("it is a driver, which can move the machine, and nobody allowed it")]
    Unapproved,
    #[error("it crashed: {0}")]
    Crash(String),
    #[error("it took too long")]
    Slow,
    #[error("{0}")]
    Nonsense(String),
}

/// Longest time for one answer.
pub const PATIENCE: Duration = Duration::from_millis(1500);

pub trait Runner: Send {
    fn call(&mut self, call: &Call) -> Result<Answer, Fault>;

    /// Changes the longest time for one answer. From now on a slow plugin is told to
    /// end before it is made to, so that a driver can put its devices at rest.
    fn drive(&mut self, patience: Duration);
}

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
