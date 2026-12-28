//! Adds entries to a new session. Nothing already written is ever changed.

use crate::entry::{Entry, Event, LogError, VERSION};
use device::{CameraInfo, Frame, MotorInfo};
use std::{
    fs::{self, File, OpenOptions},
    io::{BufWriter, Write},
    path::Path,
    time::Duration,
};

pub struct SessionWriter {
    entries: BufWriter<File>,
    pictures: BufWriter<File>,
    picture_bytes: u64,
}

impl SessionWriter {
    /// Makes a new session folder. Fails when the folder already has a session.
    pub fn create(
        folder: &Path,
        motors: Vec<MotorInfo>,
        cameras: Vec<CameraInfo>,
    ) -> Result<Self, LogError> {
        fs::create_dir_all(folder)?;
        let new = |name: &str| {
            let file = OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(folder.join(name));
            file.map(BufWriter::new)
        };
        let mut writer = Self {
            entries: new("entries.jsonl")?,
            pictures: new("pictures.rgb")?,
            picture_bytes: 0,
        };
        writer.add(
            Duration::ZERO,
            Event::Started {
                version: VERSION,
                motors,
                cameras,
            },
        )?;
        writer.flush()?;
        Ok(writer)
    }

    pub fn add(&mut self, time: Duration, event: Event) -> Result<(), LogError> {
        let mut line = serde_json::to_vec(&Entry { time, event }).map_err(std::io::Error::from)?;
        line.push(b'\n');
        Ok(self.entries.write_all(&line)?)
    }

    pub fn add_picture(
        &mut self,
        time: Duration,
        camera: usize,
        frame: &Frame,
    ) -> Result<(), LogError> {
        // Pixels go first, so that an entry never points at missing pixels.
        self.pictures.write_all(&frame.rgb)?;
        self.pictures.flush()?;
        let (offset, bytes) = (self.picture_bytes, frame.rgb.len() as u64);
        self.picture_bytes += bytes;
        self.add(
            time,
            Event::Picture {
                camera,
                width: frame.width,
                height: frame.height,
                offset,
                bytes,
            },
        )
    }

    pub fn flush(&mut self) -> Result<(), LogError> {
        self.pictures.flush()?;
        Ok(self.entries.flush()?)
    }
}
