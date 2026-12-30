//! Reads a recorded session back in order.

use crate::entry::{Entry, Event, LogError, VERSION};
use device::Frame;
use std::{
    fs::File,
    io::{BufRead, BufReader, ErrorKind, Read, Seek, SeekFrom},
    path::Path,
    time::Duration,
};

/// A recorded session: all entries in memory, pictures read when asked.
#[derive(Debug)]
pub struct SessionReader {
    entries: Vec<Entry>,
    pictures: File,
}

impl SessionReader {
    /// Reads the session in `folder`. A last line that was cut off, for example by a power loss, is
    /// left out. Fails for a missing file, a damaged line, a missing start entry or another format
    /// version.
    pub fn open(folder: &Path) -> Result<Self, LogError> {
        let mut file = BufReader::new(File::open(folder.join("entries.jsonl"))?);
        let mut entries: Vec<Entry> = vec![];
        let mut line = String::new();
        while file.read_line(&mut line)? > 0 {
            match serde_json::from_str(&line) {
                Ok(entry) => entries.push(entry),
                Err(_) if !line.ends_with('\n') => break,
                Err(source) => {
                    let line = entries.len() + 1;
                    return Err(LogError::Damaged { line, source });
                }
            }
            line.clear();
        }
        match entries.first().map(|entry| &entry.event) {
            Some(Event::Started { version, .. }) if *version == VERSION => {}
            Some(Event::Started { version, .. }) => return Err(LogError::Version(*version)),
            _ => return Err(LogError::NoStart),
        }
        let pictures = File::open(folder.join("pictures.rgb"))?;
        Ok(Self { entries, pictures })
    }

    /// Returns all entries, in the order in which they were written.
    pub fn entries(&self) -> &[Entry] {
        &self.entries
    }

    /// Returns the pixels that a picture entry points at. Fails with `LogError::MissingPicture` for
    /// another entry or missing pixels.
    pub fn picture(&self, entry: &Entry) -> Result<Frame, LogError> {
        let Event::Picture {
            width,
            height,
            offset,
            bytes,
            ..
        } = entry.event
        else {
            return Err(LogError::MissingPicture);
        };
        let size = self.pictures.metadata()?.len();
        let whole = u64::from(width) * u64::from(height) * 3 == bytes;
        if !whole || offset.checked_add(bytes).is_none_or(|end| end > size) {
            return Err(LogError::MissingPicture);
        }
        let mut rgb = vec![0; bytes as usize];
        let mut file = &self.pictures;
        file.seek(SeekFrom::Start(offset))?;
        file.read_exact(&mut rgb)
            .map_err(|error| match error.kind() {
                ErrorKind::UnexpectedEof => LogError::MissingPicture,
                _ => error.into(),
            })?;
        Ok(Frame {
            width,
            height,
            time: entry.time,
            rgb,
        })
    }

    /// Returns the entries up to and including `time`, as a program would have seen them then. It
    /// expects the entries to be in time order.
    pub fn until(&self, time: Duration) -> &[Entry] {
        let end = self.entries.partition_point(|entry| entry.time <= time);
        &self.entries[..end]
    }
}
