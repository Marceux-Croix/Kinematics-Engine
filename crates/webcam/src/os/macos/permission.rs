//! The permission of macOS to use the camera.

use block2::RcBlock;
use objc2::runtime::Bool;
use objc2_av_foundation::{AVAuthorizationStatus, AVCaptureDevice, AVMediaTypeVideo};
use std::{sync::mpsc, time::Duration};

const REFUSED: &str = "macOS does not let this program use the camera. Allow the app that \
    started it (for example Terminal) in System Settings > Privacy & Security > Camera, then \
    start it again";

/// Asks the user when nobody has answered yet.
pub(super) fn ensure() -> Result<(), String> {
    // SAFETY: a constant of AVFoundation.
    let video = unsafe { AVMediaTypeVideo }.ok_or("this macOS has no video")?;
    // SAFETY: a plain query.
    let status = unsafe { AVCaptureDevice::authorizationStatusForMediaType(video) };
    if status == AVAuthorizationStatus::Authorized {
        return Ok(());
    }
    if status != AVAuthorizationStatus::NotDetermined {
        return Err(REFUSED.into());
    }
    let (answer, answered) = mpsc::channel();
    let handler = RcBlock::new(move |granted: Bool| {
        let _ = answer.send(granted.as_bool());
    });
    // SAFETY: the handler only sends through a channel, which works on any thread.
    unsafe { AVCaptureDevice::requestAccessForMediaType_completionHandler(video, &handler) };
    match answered.recv_timeout(Duration::from_secs(60)) {
        Ok(true) => Ok(()),
        _ => Err(REFUSED.into()),
    }
}
