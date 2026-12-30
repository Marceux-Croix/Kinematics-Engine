//! The plugin side of an exporter, explorer or tracker that runs as a program: it reads the calls
//! from standard input, takes the pictures from shared memory and writes the answers. Plugin
//! authors in Rust call `serve`.

use crate::interface::{Answer, Call, Picture};
use memmap2::Mmap;
use serde::{Deserialize, de::Error as _};
use serde_json::Value;
use std::{
    env,
    fs::File,
    io::{self, BufRead, Write},
};

/// Serves on the input and output of this program until the input ends. The program
/// that started it names the picture file as the last argument.
pub fn serve(plugin: impl FnMut(Call) -> Answer) -> io::Result<()> {
    let path = env::args_os().next_back().unwrap_or_default();
    let file = File::open(path)?;
    // The program that started this one writes the file only between two calls.
    let pictures = unsafe { Mmap::map(&file) }?;
    serve_on(plugin, &pictures, io::stdin().lock(), io::stdout().lock())
}

/// Answers each line of `input` with one line on `output`, with pictures taken from `pictures`.
fn serve_on(
    mut plugin: impl FnMut(Call) -> Answer,
    pictures: &[u8],
    input: impl BufRead,
    mut output: impl Write,
) -> io::Result<()> {
    for line in input.lines() {
        let answer = plugin(read(&line?, pictures)?);
        serde_json::to_writer(&mut output, &answer)?;
        output.write_all(b"\n")?;
        output.flush()?;
    }
    Ok(())
}

/// Where a picture lies in the shared memory: `width * height` bytes from `offset`.
#[derive(Deserialize)]
struct Placed {
    width: u32,
    height: u32,
    offset: usize,
}

/// Parses one call line and puts the pixels in place of each `Placed` picture. Fails when a picture
/// does not fit in the memory.
fn read(line: &str, pictures: &[u8]) -> serde_json::Result<Call> {
    let mut call: Value = serde_json::from_str(line)?;
    let picture = |placed: &Value| {
        let placed = Placed::deserialize(placed)?;
        let size = placed.width as usize * placed.height as usize;
        let end = placed.offset.checked_add(size);
        let pixels = end.and_then(|end| pictures.get(placed.offset..end));
        let pixels = pixels.ok_or_else(|| serde_json::Error::custom("no such picture"))?;
        serde_json::to_value(Picture {
            width: placed.width,
            height: placed.height,
            pixels: pixels.to_vec(),
        })
    };
    match call["call"].as_str() {
        Some("start") => {
            call["first"] = picture(&call["first"])?;
            for moving in call["moving"].as_array_mut().into_iter().flatten() {
                *moving = picture(moving)?;
            }
        }
        Some("next") => call["now"] = picture(&call["now"])?,
        _ => {}
    }
    serde_json::from_value(call)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_picture_is_taken_from_the_shared_memory() {
        let line = r#"{"call":"next","now":{"width":2,"height":1,"offset":1}}"#;
        let mut seen = vec![];
        let plugin = |call| {
            seen.push(call);
            Answer::Done
        };
        let mut said = vec![];
        serve_on(plugin, &[9, 7, 8], line.as_bytes(), &mut said).unwrap();
        assert!(matches!(&seen[..], [Call::Next { now }] if now.pixels == [7, 8]));
        assert_eq!(said, b"{\"answer\":\"done\"}\n");
        assert!(read(line, &[9]).is_err());
    }

    /// The Rust helper of today reads every call that version 1 of the program sent.
    #[test]
    fn the_recorded_calls_of_version_1_are_still_read() {
        let records = [
            include_str!("../tests/v1/exporter.jsonl"),
            include_str!("../tests/v1/explorer.jsonl"),
            include_str!("../tests/v1/tracker.jsonl"),
            include_str!("../tests/v1/driver.jsonl"),
        ];
        let memory: Vec<u8> = (1..=16).collect();
        for line in records.iter().flat_map(|record| record.lines()) {
            let line: Value = serde_json::from_str(line).unwrap();
            if let Some(call) = line.get("program") {
                read(&call.to_string(), &memory).unwrap();
            }
        }
    }
}
