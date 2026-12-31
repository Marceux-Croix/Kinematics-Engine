//! Receives the pictures that AVFoundation gives, on its own queue, and copies them.

use crate::{convert::Range, source::Pixels};
use objc2::{
    AnyThread, DefinedClass, define_class, msg_send, rc::Retained, runtime::NSObjectProtocol,
};
use objc2_av_foundation::{
    AVCaptureConnection, AVCaptureOutput, AVCaptureVideoDataOutputSampleBufferDelegate,
};
use objc2_core_media::CMSampleBuffer;
use objc2_core_video::{
    CVPixelBuffer, CVPixelBufferGetBaseAddressOfPlane, CVPixelBufferGetBytesPerRowOfPlane,
    CVPixelBufferGetHeight, CVPixelBufferGetWidth, CVPixelBufferLockBaseAddress,
    CVPixelBufferLockFlags, CVPixelBufferUnlockBaseAddress,
};
use objc2_foundation::NSObject;
use std::sync::mpsc::SyncSender;

define_class!(
    // SAFETY: NSObject has no rules for subclasses, and this type has no `Drop`.
    #[unsafe(super(NSObject))]
    #[ivars = SyncSender<Pixels>]
    pub(super) struct Delegate;

    unsafe impl NSObjectProtocol for Delegate {}

    unsafe impl AVCaptureVideoDataOutputSampleBufferDelegate for Delegate {
        #[unsafe(method(captureOutput:didOutputSampleBuffer:fromConnection:))]
        fn arrived(
            &self,
            _output: &AVCaptureOutput,
            sample: &CMSampleBuffer,
            _connection: &AVCaptureConnection,
        ) {
            // SAFETY: the sample is valid during this call.
            let Some(buffer) = (unsafe { sample.image_buffer() }) else {
                return;
            };
            if let Some(pixels) = copy(&buffer) {
                // A full channel means that the reader is busy; the next picture follows.
                let _ = self.ivars().try_send(pixels);
            }
        }
    }
);

impl Delegate {
    pub(super) fn new(pictures: SyncSender<Pixels>) -> Retained<Self> {
        let this = Self::alloc().set_ivars(pictures);
        // SAFETY: the `init` of NSObject.
        unsafe { msg_send![super(this), init] }
    }
}

/// Copies a two-plane NV12 picture in full range, the format that the session's output is set to.
fn copy(buffer: &CVPixelBuffer) -> Option<Pixels> {
    let flags = CVPixelBufferLockFlags::ReadOnly;
    // SAFETY: unlocked below, on every path.
    if unsafe { CVPixelBufferLockBaseAddress(buffer, flags) } != 0 {
        return None;
    }
    let (width, height) = (
        CVPixelBufferGetWidth(buffer),
        CVPixelBufferGetHeight(buffer),
    );
    let stride = CVPixelBufferGetBytesPerRowOfPlane(buffer, 0);
    let color_stride = CVPixelBufferGetBytesPerRowOfPlane(buffer, 1);
    let bright = CVPixelBufferGetBaseAddressOfPlane(buffer, 0).cast::<u8>();
    let color = CVPixelBufferGetBaseAddressOfPlane(buffer, 1).cast::<u8>();
    let usable = !bright.is_null() && !color.is_null();
    let pixels = (usable && stride >= width && color_stride >= width && height >= 2).then(|| {
        let mut data = vec![0; stride * height + stride * (height / 2)];
        let (first, second) = data.split_at_mut(stride * height);
        // SAFETY: while locked, each plane has its stride times its rows bytes, and only the
        // bytes of pixels are read from the last row of the color plane.
        unsafe {
            std::ptr::copy_nonoverlapping(bright, first.as_mut_ptr(), first.len());
            for (row, out) in second.chunks_exact_mut(stride).enumerate() {
                let from = color.add(row * color_stride);
                std::ptr::copy_nonoverlapping(from, out.as_mut_ptr(), width);
            }
        }
        Pixels::Nv12 {
            data,
            stride,
            rows: height,
            range: Range::Full,
        }
    });
    // SAFETY: locked above with the same flags.
    unsafe { CVPixelBufferUnlockBaseAddress(buffer, flags) };
    pixels
}
