//! What the capture thread needs from a camera of one system. Tests use a made-up one.

use crate::{
    convert::{self, Range},
    jpeg,
    locks::Locks,
};
use std::time::Duration;

/// One picture as the camera gave it. It is decoded only when the program asks for a picture.
#[derive(Clone, Debug, PartialEq, Eq)]
#[allow(dead_code)] // Each system makes only some of these.
pub(crate) enum Pixels {
    Yuyv {
        data: Vec<u8>,
        stride: usize,
        range: Range,
    },
    Nv12 {
        data: Vec<u8>,
        stride: usize,
        /// Rows of the brightness plane, with padding.
        rows: usize,
        range: Range,
    },
    Mjpeg(Vec<u8>),
}

impl Pixels {
    /// Red, green and blue bytes of a picture of `size` pixels.
    pub(crate) fn to_rgb(&self, size: [u32; 2]) -> Result<Vec<u8>, String> {
        let size = size.map(|side| side as usize);
        let short = || format!("a picture with too few bytes for {size:?} pixels");
        match self {
            Self::Yuyv {
                data,
                stride,
                range,
            } => convert::yuyv_to_rgb(data, size, *stride, *range).ok_or_else(short),
            Self::Nv12 {
                data,
                stride,
                rows,
                range,
            } => convert::nv12_to_rgb(data, size, *stride, *rows, *range).ok_or_else(short),
            Self::Mjpeg(data) => jpeg::to_rgb(data, size),
        }
    }
}

/// An open camera. It stays on the thread that opened it.
pub(crate) trait Source {
    /// Width and height of its pictures.
    fn size(&self) -> [u32; 2];

    /// Waits at most `limit` for the next picture. `Ok(None)` when none came. An error means
    /// that the camera is gone.
    fn read(&mut self, limit: Duration) -> Result<Option<Pixels>, String>;

    /// Holds focus, exposure and white balance as they are now.
    fn lock(&mut self) -> Locks;
}
