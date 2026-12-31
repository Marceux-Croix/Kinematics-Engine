//! Focus, exposure and white balance of a Windows camera.

use crate::locks::{Lock, Locks};
use windows::{
    Win32::Media::{
        DirectShow::{IAMCameraControl, IAMVideoProcAmp},
        MediaFoundation::IMFMediaSource,
    },
    core::Interface,
};

// Numbers of the settings and of their two modes, as DirectShow defines them.
const EXPOSURE: i32 = 4;
const FOCUS: i32 = 6;
const WHITE_BALANCE: i32 = 7;
const AUTOMATIC: i32 = 1;
const MANUAL: i32 = 2;

/// Switches automatic focus, exposure and white balance on, or holds their present values.
pub(super) fn automatic(source: &IMFMediaSource, on: bool) -> Locks {
    let mode = if on { AUTOMATIC } else { MANUAL };
    let camera = source.cast::<IAMCameraControl>().ok();
    let picture = source.cast::<IAMVideoProcAmp>().ok();
    let of_camera = |property| {
        let Some(control) = &camera else {
            return Lock::NotOffered;
        };
        let (mut value, mut flags) = (0, 0);
        // SAFETY: plain calls with places for the answers.
        unsafe {
            if control.Get(property, &mut value, &mut flags).is_err() {
                return Lock::NotOffered;
            }
            held(control.Set(property, value, mode))
        }
    };
    let white_balance = match &picture {
        None => Lock::NotOffered,
        Some(control) => {
            let (mut value, mut flags) = (0, 0);
            // SAFETY: plain calls with places for the answers.
            unsafe {
                match control.Get(WHITE_BALANCE, &mut value, &mut flags) {
                    Ok(()) => held(control.Set(WHITE_BALANCE, value, mode)),
                    Err(_) => Lock::NotOffered,
                }
            }
        }
    };
    Locks {
        focus: of_camera(FOCUS),
        exposure: of_camera(EXPOSURE),
        white_balance,
    }
}

fn held(set: windows::core::Result<()>) -> Lock {
    match set {
        Ok(()) => Lock::Locked,
        Err(_) => Lock::Refused,
    }
}
