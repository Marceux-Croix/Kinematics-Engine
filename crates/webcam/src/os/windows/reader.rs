//! Reads the pictures of one Windows camera with a source reader.

use super::{controls, devices};
use crate::{
    convert::Range,
    locks::Locks,
    mode::{self, Mode, Packing},
    source::{Pixels, Source},
};
use std::time::Duration;
use windows::Win32::Media::MediaFoundation::{
    IMFMediaSource, IMFMediaType, IMFSample, IMFSourceReader, MF_E_NO_MORE_TYPES, MF_MT_FRAME_RATE,
    MF_MT_FRAME_SIZE, MF_MT_SUBTYPE, MF_SOURCE_READER_FIRST_VIDEO_STREAM,
    MF_SOURCE_READERF_ENDOFSTREAM, MF_SOURCE_READERF_ERROR, MFCreateSourceReaderFromMediaSource,
    MFVideoFormat_MJPG, MFVideoFormat_NV12, MFVideoFormat_YUY2,
};

const VIDEO: u32 = MF_SOURCE_READER_FIRST_VIDEO_STREAM.0 as u32;

pub(crate) fn open(id: &str) -> Result<Box<dyn Source>, String> {
    let failed = |why: windows::core::Error| {
        format!(
            "cannot use the camera: {}. Does another program use it, or is camera access off in \
             Settings > Privacy & security > Camera?",
            why.message()
        )
    };
    let (_, activate) = devices::found()
        .map_err(failed)?
        .into_iter()
        .find(|(listed, _)| listed.id == id)
        .ok_or("the camera is no longer connected")?;
    // SAFETY: COM and Media Foundation are started by `found`, on this thread.
    unsafe {
        let source: IMFMediaSource = activate.ActivateObject().map_err(failed)?;
        let reader = MFCreateSourceReaderFromMediaSource(&source, None).map_err(failed)?;
        let types = native_types(&reader).map_err(failed)?;
        let order = mode::preferred(types.iter().map(|(mode, _)| *mode).collect());
        for wanted in order {
            let Some((_, kind)) = types.iter().find(|(mode, _)| *mode == wanted) else {
                continue;
            };
            if reader.SetCurrentMediaType(VIDEO, None, kind).is_ok() {
                let camera = Reader {
                    source,
                    reader,
                    mode: wanted,
                };
                // An earlier run can have left the camera locked.
                controls::automatic(&camera.source, true);
                return Ok(Box::new(camera));
            }
        }
    }
    Err("the camera offers no picture format that can be read".into())
}

/// The formats of the camera that can be decoded.
fn native_types(reader: &IMFSourceReader) -> windows::core::Result<Vec<(Mode, IMFMediaType)>> {
    let mut types = vec![];
    for place in 0.. {
        // SAFETY: plain queries.
        let kind = match unsafe { reader.GetNativeMediaType(VIDEO, place) } {
            Ok(kind) => kind,
            Err(why) if why.code() == MF_E_NO_MORE_TYPES => break,
            Err(why) => return Err(why),
        };
        let (subtype, size, rate) = unsafe {
            (
                kind.GetGUID(&MF_MT_SUBTYPE)?,
                kind.GetUINT64(&MF_MT_FRAME_SIZE)?,
                kind.GetUINT64(&MF_MT_FRAME_RATE).unwrap_or(0),
            )
        };
        let packing = match subtype {
            kind if kind == MFVideoFormat_NV12 => Packing::Nv12,
            kind if kind == MFVideoFormat_YUY2 => Packing::Yuyv,
            kind if kind == MFVideoFormat_MJPG => Packing::Mjpeg,
            _ => continue,
        };
        // Each pair of numbers is packed into one of 64 bits.
        let (top, bottom) = ((rate >> 32) as u32, rate as u32);
        let mode = Mode {
            width: (size >> 32) as u32,
            height: size as u32,
            rate: f64::from(top) / f64::from(bottom.max(1)),
            packing,
        };
        types.push((mode, kind));
    }
    Ok(types)
}

struct Reader {
    source: IMFMediaSource,
    reader: IMFSourceReader,
    mode: Mode,
}

impl Reader {
    /// The bytes of a sample, without padding between the rows.
    fn pixels(&self, sample: &IMFSample) -> windows::core::Result<Pixels> {
        // SAFETY: the bytes are copied while the buffer is locked.
        let data = unsafe {
            let buffer = sample.ConvertToContiguousBuffer()?;
            let (mut start, mut length) = (std::ptr::null_mut(), 0);
            buffer.Lock(&mut start, None, Some(&mut length))?;
            let data = std::slice::from_raw_parts(start, length as usize).to_vec();
            buffer.Unlock()?;
            data
        };
        let [width, height] = [self.mode.width as usize, self.mode.height as usize];
        let range = Range::Limited;
        Ok(match self.mode.packing {
            Packing::Yuyv => Pixels::Yuyv {
                data,
                stride: width * 2,
                range,
            },
            // Some cameras give more rows than the picture has, before the colors.
            Packing::Nv12 => {
                let rows = (data.len() * 2 / 3 / width.max(1)).max(height);
                Pixels::Nv12 {
                    data,
                    stride: width,
                    rows,
                    range,
                }
            }
            Packing::Mjpeg => Pixels::Mjpeg(data),
        })
    }
}

impl Source for Reader {
    fn size(&self) -> [u32; 2] {
        [self.mode.width, self.mode.height]
    }

    /// Waits for the next picture. The call of the system takes no limit. An unplugged camera
    /// makes it fail, and `Capture` does not wait for a call that hangs.
    fn read(&mut self, _limit: Duration) -> Result<Option<Pixels>, String> {
        let (mut flags, mut sample) = (0, None);
        // SAFETY: a blocking read with places for the answers.
        unsafe {
            self.reader
                .ReadSample(VIDEO, 0, None, Some(&mut flags), None, Some(&mut sample))
        }
        .map_err(|why| why.message())?;
        let ended = MF_SOURCE_READERF_ERROR.0 | MF_SOURCE_READERF_ENDOFSTREAM.0;
        if flags & ended as u32 != 0 {
            return Err("the camera stopped".into());
        }
        sample
            .map(|sample| self.pixels(&sample))
            .transpose()
            .map_err(|why| why.message())
    }

    fn lock(&mut self) -> Locks {
        controls::automatic(&self.source, false)
    }
}

impl Drop for Reader {
    fn drop(&mut self) {
        controls::automatic(&self.source, true);
        // SAFETY: the source is not used after this.
        let _ = unsafe { self.source.Shutdown() };
    }
}
