//! Finds out what is on a port. Every request here only reads, so nothing can move before the
//! protocol and the motors are known.

use crate::{chain::Chain, dynamixel, feetech, grbl, link::Link, protocol::Protocol, servo42};

/// Looks for motors of every known protocol, takes them over and lets them hold their place.
/// Returns `None` when no motor answers. Fails with a reason for the user when there are motors
/// that cannot be used.
///
/// All motors on one port must have the same protocol and the same line speed.
pub fn identify(mut link: Box<dyn Link>) -> Result<Option<Chain>, String> {
    // The motion controller comes first. It takes single bytes above 7F as commands, and the frames
    // of the other protocols have such bytes.
    let protocol: Box<dyn Protocol> = if let Some(found) = grbl::find(&mut link)? {
        Box::new(found.open(link)?)
    } else if let Some(found) = feetech::find(&mut link)? {
        Box::new(found.open(link)?)
    } else if let Some(found) = servo42::find(&mut link)? {
        Box::new(found.open(link))
    } else if let Some(found) = dynamixel::find(&mut link)? {
        Box::new(found.open(link))
    } else {
        return Ok(None);
    };
    Chain::open(protocol).map(Some)
}

#[cfg(test)]
mod tests;
