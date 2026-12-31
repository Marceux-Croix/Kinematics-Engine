//! Lists the cameras, and runs one in a capture session.

use super::{delegate::Delegate, permission};
use crate::{
    Listed,
    locks::{Lock, Locks},
    mode::{self, Mode, Packing},
    source::{Pixels, Source},
};
use objc2::{
    rc::Retained,
    runtime::{AnyObject, ProtocolObject},
};
use objc2_av_foundation::{
    AVCaptureDevice, AVCaptureDeviceFormat, AVCaptureDeviceInput, AVCaptureExposureMode,
    AVCaptureFocusMode, AVCaptureSession, AVCaptureVideoDataOutput, AVCaptureWhiteBalanceMode,
    AVFrameRateRange, AVMediaTypeVideo,
};
use objc2_core_media::CMVideoFormatDescriptionGetDimensions;
use objc2_core_video::{
    kCVPixelBufferPixelFormatTypeKey, kCVPixelFormatType_420YpCbCr8BiPlanarFullRange,
};
use objc2_foundation::{NSDictionary, NSNumber, NSString};
use std::{
    sync::mpsc::{self, Receiver, RecvTimeoutError},
    time::Duration,
};

fn devices() -> Vec<Retained<AVCaptureDevice>> {
    // SAFETY: a constant of AVFoundation.
    let Some(video) = (unsafe { AVMediaTypeVideo }) else {
        return vec![];
    };
    // Deprecated, but it also gives external cameras on every version of macOS. It turns no
    // camera on and needs no permission.
    #[allow(deprecated)]
    // SAFETY: a plain query.
    let found = unsafe { AVCaptureDevice::devicesWithMediaType(video) };
    found.iter().collect()
}

pub(crate) fn list() -> Result<Vec<Listed>, String> {
    Ok(devices()
        .iter()
        // SAFETY: plain properties.
        .map(|device| unsafe {
            Listed {
                name: device.localizedName().to_string(),
                id: device.uniqueID().to_string(),
            }
        })
        .collect())
}

pub(crate) fn open(id: &str) -> Result<Box<dyn Source>, String> {
    permission::ensure()?;
    // SAFETY: a plain query.
    let device = unsafe { AVCaptureDevice::deviceWithUniqueID(&NSString::from_str(id)) }
        .ok_or("the camera is no longer connected")?;
    let (format, rate, mode) = choose(&device).ok_or("the camera offers no picture format")?;

    // SAFETY: the calls follow the order that AVFoundation asks for: inputs and outputs are
    // added only when the session accepts them, and the format and the rate come from this
    // device. The configuration stays locked while the session starts, so that the session does
    // not replace the format.
    unsafe {
        let session = AVCaptureSession::new();
        let input = AVCaptureDeviceInput::deviceInputWithDevice_error(&device)
            .map_err(|why| format!("cannot open the camera: {}", why.localizedDescription()))?;
        let output = AVCaptureVideoDataOutput::new();
        if !session.canAddInput(&input) || !session.canAddOutput(&output) {
            return Err("the camera cannot be used; does another program use it?".into());
        }
        session.addInput(&input);
        session.addOutput(&output);

        let key: &NSString = &*std::ptr::from_ref(kCVPixelBufferPixelFormatTypeKey).cast();
        let value = NSNumber::new_u32(kCVPixelFormatType_420YpCbCr8BiPlanarFullRange);
        let value: &AnyObject = &value;
        output.setVideoSettings(Some(&NSDictionary::from_slices(&[key], &[value])));
        output.setAlwaysDiscardsLateVideoFrames(true);
        let (pictures, arrived) = mpsc::sync_channel(1);
        let delegate = Delegate::new(pictures);
        let queue = dispatch2::DispatchQueue::new("webcam", None);
        output.setSampleBufferDelegate_queue(
            Some(ProtocolObject::from_ref(&*delegate)),
            Some(&queue),
        );

        device
            .lockForConfiguration()
            .map_err(|why| format!("cannot set up the camera: {}", why.localizedDescription()))?;
        device.setActiveFormat(&format);
        if let Some(rate) = rate {
            device.setActiveVideoMinFrameDuration(rate.minFrameDuration());
        }
        automatic(&device, true);
        session.startRunning();
        device.unlockForConfiguration();

        Ok(Box::new(Av {
            device,
            session,
            arrived,
            size: [mode.width, mode.height],
            _delegate: delegate,
        }))
    }
}

type Choice = (
    Retained<AVCaptureDeviceFormat>,
    Option<Retained<AVFrameRateRange>>,
    Mode,
);

/// The best format. AVFoundation turns each into the pixels that are asked for.
fn choose(device: &AVCaptureDevice) -> Option<Choice> {
    let mut all: Vec<Choice> = vec![];
    // SAFETY: plain properties of this device.
    for format in unsafe { device.formats() } {
        let size = unsafe { CMVideoFormatDescriptionGetDimensions(&format.formatDescription()) };
        let ranges = unsafe { format.videoSupportedFrameRateRanges() };
        let rate = ranges
            .iter()
            .max_by(|a, b| unsafe { a.maxFrameRate().total_cmp(&b.maxFrameRate()) });
        let mode = Mode {
            width: size.width.try_into().ok()?,
            height: size.height.try_into().ok()?,
            rate: rate.as_ref().map_or(0.0, |r| unsafe { r.maxFrameRate() }),
            packing: Packing::Nv12,
        };
        all.push((format, rate, mode));
    }
    // NV12 needs even sides.
    all.retain(|(_, _, mode)| mode.width % 2 == 0 && mode.height % 2 == 0);
    let best = *mode::preferred(all.iter().map(|(_, _, mode)| *mode).collect()).first()?;
    all.into_iter().find(|(_, _, mode)| *mode == best)
}

/// Switches automatic focus, exposure and white balance on, or holds them. The configuration of
/// the device must be locked. Returns the result for each, in this order.
fn automatic(device: &AVCaptureDevice, on: bool) -> [Lock; 3] {
    let focus = match on {
        true => AVCaptureFocusMode::ContinuousAutoFocus,
        false => AVCaptureFocusMode::Locked,
    };
    let exposure = match on {
        true => AVCaptureExposureMode::ContinuousAutoExposure,
        false => AVCaptureExposureMode::Locked,
    };
    let white = match on {
        true => AVCaptureWhiteBalanceMode::ContinuousAutoWhiteBalance,
        false => AVCaptureWhiteBalanceMode::Locked,
    };
    // SAFETY: each mode is set only when the device supports it.
    unsafe {
        [
            device
                .isFocusModeSupported(focus)
                .then(|| device.setFocusMode(focus)),
            device
                .isExposureModeSupported(exposure)
                .then(|| device.setExposureMode(exposure)),
            device
                .isWhiteBalanceModeSupported(white)
                .then(|| device.setWhiteBalanceMode(white)),
        ]
        .map(|set| match set {
            Some(()) => Lock::Locked,
            None => Lock::NotOffered,
        })
    }
}

struct Av {
    device: Retained<AVCaptureDevice>,
    session: Retained<AVCaptureSession>,
    arrived: Receiver<Pixels>,
    size: [u32; 2],
    /// The output does not keep its delegate alive.
    _delegate: Retained<Delegate>,
}

impl Source for Av {
    fn size(&self) -> [u32; 2] {
        self.size
    }

    fn read(&mut self, limit: Duration) -> Result<Option<Pixels>, String> {
        // SAFETY: a plain property.
        if !unsafe { self.device.isConnected() } {
            return Err("the camera was unplugged".into());
        }
        match self.arrived.recv_timeout(limit) {
            Ok(pixels) => Ok(Some(pixels)),
            Err(RecvTimeoutError::Timeout) => Ok(None),
            Err(RecvTimeoutError::Disconnected) => Err("the camera stopped".into()),
        }
    }

    fn lock(&mut self) -> Locks {
        // SAFETY: unlocked again below.
        let [focus, exposure, white_balance] = match unsafe { self.device.lockForConfiguration() } {
            Ok(()) => {
                let locks = automatic(&self.device, false);
                // SAFETY: locked above.
                unsafe { self.device.unlockForConfiguration() };
                locks
            }
            Err(_) => [Lock::Refused; 3],
        };
        Locks {
            focus,
            exposure,
            white_balance,
        }
    }
}

impl Drop for Av {
    fn drop(&mut self) {
        // SAFETY: a running session of this device.
        unsafe {
            if self.device.lockForConfiguration().is_ok() {
                automatic(&self.device, true);
                self.device.unlockForConfiguration();
            }
            self.session.stopRunning();
        }
    }
}
