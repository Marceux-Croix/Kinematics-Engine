//! Webcams of macOS through AVFoundation.

mod delegate;
mod device;
mod permission;

pub(crate) use device::{list, open};
