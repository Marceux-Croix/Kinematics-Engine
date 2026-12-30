//! A tracker plugin that runs as a program: it follows the brightest pixel. The
//! first argument can make it misbehave, which the tests use.

use memmap2::Mmap;
use serde_json::{Value, json};
use std::{
    env,
    fs::File,
    io::{BufRead, Write, stdin, stdout},
    thread,
    time::Duration,
};

fn main() {
    let arguments: Vec<String> = env::args().collect();
    let habit = arguments[1].as_str();
    let file = File::open(&arguments[arguments.len() - 1]).expect("the picture file");
    // The program that started this one writes the file only between two calls.
    let memory = unsafe { Mmap::map(&file) }.expect("the picture file can be mapped");
    if habit == "deaf" {
        thread::sleep(Duration::from_secs(60));
    }
    for line in stdin().lock().lines().map_while(Result::ok) {
        let call: Value = serde_json::from_str(&line).expect("a call is JSON");
        let answer = match call["call"].as_str() {
            Some("start") => {
                json!({"answer": "points", "value": [brightest(&memory, &call["first"])]})
            }
            Some("next") => {
                match habit {
                    "crash" => return,
                    "hang" => thread::sleep(Duration::from_secs(60)),
                    "babble" => {
                        println!("hello");
                        continue;
                    }
                    _ => {}
                }
                json!({"answer": "seen", "value": [brightest(&memory, &call["now"])]})
            }
            _ => json!({"answer": "done"}),
        };
        let mut output = stdout().lock();
        writeln!(output, "{answer}")
            .and_then(|()| output.flush())
            .expect("somebody listens");
    }
}

fn brightest(memory: &[u8], picture: &Value) -> Value {
    let number = |name: &str| picture[name].as_u64().expect("a number") as usize;
    let (width, height, offset) = (number("width"), number("height"), number("offset"));
    let pixels = &memory[offset..offset + width * height];
    let best = (0..pixels.len())
        .max_by_key(|&index| pixels[index])
        .unwrap_or(0);
    json!({"x": (best % width) as f64 + 0.5, "y": (best / width) as f64 + 0.5})
}
