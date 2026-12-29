//! A program plugin that only knows a recorded conversation: it was "built" for the
//! interface version of the recording. It answers each call as recorded, and answers
//! nonsense when a call no longer has what the recording has. Calls may gain fields.

use serde_json::Value;
use std::{
    env, fs,
    io::{BufRead, Write, stdin, stdout},
};

fn main() {
    let arguments: Vec<String> = env::args().collect();
    let record = fs::read_to_string(&arguments[1]).expect("the recording");
    let lines: Vec<Value> = record
        .lines()
        .map(|line| serde_json::from_str(line).expect("a recorded line is JSON"))
        .collect();
    let pictures = &arguments[arguments.len() - 1];
    let mut turns = lines.chunks(2);
    for line in stdin().lock().lines().map_while(Result::ok) {
        let call: Value = serde_json::from_str(&line).expect("a call is JSON");
        let turn = turns.next().expect("more calls than were recorded");
        let shared = fs::read(pictures).unwrap_or_default();
        let answer = if holds(&call, &turn[0]["program"], &shared) {
            turn[1]["plugin"].to_string()
        } else {
            format!("this is not the recorded call: {line}")
        };
        let mut output = stdout().lock();
        writeln!(output, "{answer}")
            .and_then(|()| output.flush())
            .expect("somebody listens");
    }
}

/// Whether the call has all that the recording has. A picture's recorded pixels must
/// lie in the shared memory where the call says.
fn holds(call: &Value, recorded: &Value, shared: &[u8]) -> bool {
    match recorded {
        Value::Object(fields) => fields.iter().all(|(name, value)| {
            if name != "pixels" {
                return holds(&call[name], value, shared);
            }
            let offset = call["offset"].as_u64().unwrap_or(u64::MAX) as usize;
            let pixels = value.as_array().expect("pixels are a list");
            let there = shared.get(offset..offset.saturating_add(pixels.len()));
            there.is_some_and(|there| {
                let pairs = there.iter().zip(pixels);
                pairs
                    .into_iter()
                    .all(|(a, b)| b.as_u64() == Some(u64::from(*a)))
            })
        }),
        Value::Array(items) => call.as_array().is_some_and(|list| {
            list.len() == items.len() && list.iter().zip(items).all(|(a, b)| holds(a, b, shared))
        }),
        _ => call == recorded,
    }
}
