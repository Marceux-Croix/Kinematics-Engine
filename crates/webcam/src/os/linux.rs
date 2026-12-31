//! Webcams of Linux through V4L2.

use super::sysfs;
use crate::{
    Listed,
    convert::Range,
    locks::{Lock, Locks},
    mode::{self, Mode, Packing},
    source::{Pixels, Source},
};
use linuxvideo::{
    BufType, Device, Fract,
    controls::Cid,
    format::{FormatDesc, FrameIntervals, FrameSizes, PixFormat},
    stream::ReadStream,
};
use std::{
    io,
    path::Path,
    thread,
    time::{Duration, Instant},
};

pub(crate) fn list() -> Result<Vec<Listed>, String> {
    sysfs::list_in(Path::new("/sys/class/video4linux"))
}

/// Opens the camera whose identifier ends in its node.
pub(crate) fn open(id: &str) -> Result<Box<dyn Source>, String> {
    let node = id.rsplit('\t').next().unwrap_or(id);
    let failed = |why: io::Error| match why.kind() {
        io::ErrorKind::PermissionDenied => format!(
            "no permission to open {node}; add your user to the \"video\" group and log in again"
        ),
        _ => format!("cannot use {node}: {why}"),
    };
    let device = Device::open(node).map_err(failed)?;
    // `linuxvideo` does not let its pixel format type be named, so the descriptions are kept.
    let formats = device.formats(BufType::VIDEO_CAPTURE);
    let formats: Vec<FormatDesc> = formats.collect::<io::Result<_>>().map_err(failed)?;
    let modes = modes(&device, &formats).map_err(failed)?;
    if modes.is_empty() {
        return Err(format!("{node} offers no picture format that can be read"));
    }
    let mut last = String::new();
    for wanted in mode::preferred(modes.iter().map(|(mode, _)| *mode).collect()) {
        let Some(&(_, format)) = modes.iter().find(|(mode, _)| *mode == wanted) else {
            continue;
        };
        match start(node, wanted, &formats[format]) {
            Ok((stream, size, stride)) => {
                let mut camera = V4l2 {
                    controls: Device::open(node).map_err(failed)?,
                    stream,
                    packing: wanted.packing,
                    size,
                    stride,
                };
                // An earlier run can have left the camera locked.
                camera.automatic(true);
                return Ok(Box::new(camera));
            }
            Err(why) => last = failed(why),
        }
    }
    Err(last)
}

/// The modes that can be decoded, each with the place of its format in `formats`.
fn modes(device: &Device, formats: &[FormatDesc]) -> io::Result<Vec<(Mode, usize)>> {
    let mut modes = vec![];
    for (place, format) in formats.iter().enumerate() {
        let format = format.pixel_format();
        let packing = match format.to_string().as_str() {
            "NV12" => Packing::Nv12,
            "YUYV" => Packing::Yuyv,
            "MJPG" => Packing::Mjpeg,
            _ => continue,
        };
        let sizes = match device.frame_sizes(format)? {
            FrameSizes::Discrete(sizes) => sizes.iter().map(|s| [s.width(), s.height()]).collect(),
            FrameSizes::Stepwise(range) | FrameSizes::Continuous(range) => vec![[
                1920.clamp(range.min_width(), range.max_width()),
                1080.clamp(range.min_height(), range.max_height()),
            ]],
        };
        for [width, height] in sizes {
            let shortest = match device.frame_intervals(format, width, height) {
                Ok(FrameIntervals::Discrete(list)) => list.iter().map(|i| *i.fract()).min(),
                Ok(FrameIntervals::Stepwise(range) | FrameIntervals::Continuous(range)) => {
                    Some(*range.min())
                }
                Err(_) => None,
            };
            let rate = shortest
                .filter(|time| time.numerator() > 0)
                .map_or(0.0, |time| {
                    f64::from(time.denominator()) / f64::from(time.numerator())
                });
            let mode = Mode {
                width,
                height,
                rate,
                packing,
            };
            modes.push((mode, place));
        }
    }
    Ok(modes)
}

fn start(
    node: &str,
    wanted: Mode,
    format: &FormatDesc,
) -> io::Result<(ReadStream, [u32; 2], usize)> {
    let format = format.pixel_format();
    let device = Device::open(node)?;
    let capture = device.video_capture(PixFormat::new(wanted.width, wanted.height, format))?;
    let size = [capture.format().width(), capture.format().height()];
    if capture.format().pixel_format() != format {
        return Err(io::Error::other("the camera refused the picture format"));
    }
    let stride = capture.format().bytes_per_line() as usize;
    if wanted.rate > 0.0 {
        // Not every driver can set the rate; its own choice then holds.
        let _ = capture.set_frame_interval(Fract::new(1, wanted.rate.round().max(1.0) as u32));
    }
    Ok((capture.into_stream()?, size, stride))
}

struct V4l2 {
    /// A second handle, for the settings.
    controls: Device,
    stream: ReadStream,
    packing: Packing,
    size: [u32; 2],
    stride: usize,
}

impl V4l2 {
    /// Switches the automatic focus, exposure and white balance on or off. Returns the result for
    /// each, in this order.
    fn automatic(&mut self, on: bool) -> [Lock; 3] {
        // Exposure has a menu: 1 is manual, 3 is the automatic of most webcams.
        let settings = [
            (Cid::FOCUS_AUTO, i32::from(on), None),
            (
                Cid::EXPOSURE_AUTO,
                if on { 3 } else { 1 },
                Some(Cid::EXPOSURE_ABSOLUTE),
            ),
            (
                Cid::AUTO_WHITE_BALANCE,
                i32::from(on),
                Some(Cid::WHITE_BALANCE_TEMPERATURE),
            ),
        ];
        settings.map(|(automatic, wanted, value)| {
            if self.controls.read_control_raw(automatic).is_err() {
                return Lock::NotOffered;
            }
            // The present value is written back after the switch, so that it stays.
            let present = value.and_then(|cid| self.controls.read_control_raw(cid).ok());
            if self.controls.write_control_raw(automatic, wanted).is_err() {
                return Lock::Refused;
            }
            if let (false, Some(cid), Some(present)) = (on, value, present) {
                let _ = self.controls.write_control_raw(cid, present);
            }
            Lock::Locked
        })
    }
}

impl Source for V4l2 {
    fn size(&self) -> [u32; 2] {
        self.size
    }

    fn read(&mut self, limit: Duration) -> Result<Option<Pixels>, String> {
        let began = Instant::now();
        while self.stream.will_block().map_err(|why| why.to_string())? {
            if began.elapsed() >= limit {
                return Ok(None);
            }
            thread::sleep(Duration::from_millis(3));
        }
        let (packing, stride, rows) = (self.packing, self.stride, self.size[1] as usize);
        let pixels = self.stream.dequeue(|buffer| {
            if buffer.is_error() {
                return Ok(None);
            }
            let data = buffer.to_vec();
            let range = Range::Limited;
            Ok(Some(match packing {
                Packing::Yuyv => Pixels::Yuyv {
                    data,
                    stride,
                    range,
                },
                Packing::Nv12 => Pixels::Nv12 {
                    data,
                    stride,
                    rows,
                    range,
                },
                Packing::Mjpeg => Pixels::Mjpeg(data),
            }))
        });
        pixels.map_err(|why| why.to_string())
    }

    fn lock(&mut self) -> Locks {
        let [focus, exposure, white_balance] = self.automatic(false);
        Locks {
            focus,
            exposure,
            white_balance,
        }
    }
}

impl Drop for V4l2 {
    /// The camera keeps its settings, so they are given back.
    fn drop(&mut self) {
        self.automatic(true);
    }
}
