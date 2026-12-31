//! A simulated GRBL controller with three axes.

use super::{Device, Shaft};
use std::{collections::VecDeque, f64::consts::TAU, time::Duration};

/// The controller. Its shafts turn by the scale of 3200 steps for each turn, and `Shaft::position`
/// is what the controller counts, not where a blocked motor stands.
pub struct GrblBoard {
    pub state: &'static str,
    /// Steps for each millimeter, the same for all axes.
    pub steps: f64,
    /// Settings that differ from the usual ones, as (number, value).
    pub settings: Vec<(u16, f64)>,
    /// Reports work positions, with this offset in each fifth report.
    pub work_offset: Option<f64>,
    shafts: Vec<Shaft>,
    /// Jogs that wait: the end in millimeters and the speed of each axis in radians per second.
    jogs: VecDeque<[Option<(f64, f64)>; 3]>,
    text: String,
    reports: usize,
    permanent_writes: usize,
}

impl GrblBoard {
    pub fn new() -> Self {
        let shaft = || {
            let mut shaft = Shaft::at(0.0);
            shaft.on = true;
            shaft
        };
        Self {
            state: "Idle",
            steps: 80.0,
            settings: vec![],
            work_offset: None,
            shafts: vec![shaft(), shaft(), shaft()],
            jogs: VecDeque::new(),
            text: String::new(),
            reports: 0,
            permanent_writes: 0,
        }
    }

    /// Radians for each millimeter.
    fn scale(&self) -> f64 {
        self.steps * TAU / 3200.0
    }

    fn report(&mut self) -> String {
        self.reports += 1;
        let list = |values: [f64; 3]| values.map(|value| format!("{value:.3}")).join(",");
        let place: [f64; 3] = std::array::from_fn(|n| self.shafts[n].position / self.scale());
        let state = if self.jogs.is_empty() {
            self.state
        } else {
            "Jog"
        };
        match self.work_offset {
            None => format!("<{state}|MPos:{}|FS:0,0>\r\n", list(place)),
            Some(offset) => {
                let work = list(place.map(|value| value - offset));
                let tail = if self.reports.is_multiple_of(5) {
                    format!("|WCO:{}", list([offset; 3]))
                } else {
                    String::new()
                };
                format!("<{state}|WPos:{work}|FS:0,0{tail}>\r\n")
            }
        }
    }

    fn list(&self) -> String {
        let usual = [
            (1, 255.0),
            (13, 0.0),
            (20, 0.0),
            (100, self.steps),
            (101, self.steps),
            (102, self.steps),
            (110, 3000.0),
            (111, 3000.0),
            (112, 3000.0),
            (130, 200.0),
            (131, 200.0),
            (132, 200.0),
        ];
        let lines = usual.iter().map(|(number, value)| {
            let own = self.settings.iter().find(|own| own.0 == *number);
            format!("${number}={:.3}\r\n", own.map_or(*value, |own| own.1))
        });
        lines.collect::<String>() + "ok\r\n"
    }

    fn jog(&mut self, words: &str) -> &'static str {
        if self.state != "Idle" {
            return "error:9\r\n";
        }
        let word = |letter: char| -> Option<f64> {
            let rest = &words[words.find(letter)? + 1..];
            let end = rest.find(|c: char| c.is_ascii_alphabetic());
            rest[..end.unwrap_or(rest.len())].parse().ok()
        };
        // What the jogs before this one lead to.
        let ends: [f64; 3] = std::array::from_fn(|axis| {
            let last = self.jogs.iter().rev().find_map(|jog| jog[axis]);
            last.map_or(self.shafts[axis].position / self.scale(), |jog| jog.0)
        });
        let goals = ['X', 'Y', 'Z'].map(word);
        let ways: [f64; 3] = std::array::from_fn(|n| goals[n].map_or(0.0, |goal| goal - ends[n]));
        let length = ways.iter().map(|way| way * way).sum::<f64>().sqrt();
        let Some(feed) = word('F') else {
            return "error:22\r\n";
        };
        let seconds = length / (feed / 60.0);
        let scale = self.scale();
        self.jogs.push_back(std::array::from_fn(|n| {
            Some((goals[n]?, (ways[n] * scale).abs() / seconds.max(1e-9)))
        }));
        "ok\r\n"
    }
}

impl Default for GrblBoard {
    fn default() -> Self {
        Self::new()
    }
}

impl Device for GrblBoard {
    fn take(&mut self, bytes: &[u8], baud: u32) -> Vec<u8> {
        let mut answers = String::new();
        if baud != 115_200 {
            return vec![];
        }
        for &byte in bytes {
            match byte {
                b'?' => answers += &self.report(),
                0x85 => {
                    self.jogs.clear();
                    for shaft in &mut self.shafts {
                        shaft.goal = shaft.position;
                    }
                }
                b'\n' => {
                    let line = std::mem::take(&mut self.text);
                    if line == "$$" {
                        answers += &self.list();
                    } else if let Some(words) = line.strip_prefix("$J=G53G21") {
                        answers += self.jog(words);
                    } else {
                        self.permanent_writes += usize::from(line.contains('='));
                        answers += "error:3\r\n";
                    }
                }
                other => self.text.push(other.into()),
            }
        }
        answers.into_bytes()
    }

    fn step(&mut self, time: Duration) {
        let scale = self.scale();
        if let Some(jog) = self.jogs.front() {
            for (shaft, part) in self.shafts.iter_mut().zip(jog) {
                if let Some((goal, speed)) = part {
                    shaft.goal = goal * scale;
                    shaft.speed = *speed;
                }
                shaft.step(time);
            }
            let is_there = |shaft: &Shaft| (shaft.goal - shaft.position).abs() < 1e-6;
            let mut parts = self.shafts.iter().zip(jog);
            if parts.all(|(shaft, part)| part.is_none() || is_there(shaft)) {
                self.jogs.pop_front();
            }
        }
    }

    fn shafts(&mut self) -> Vec<&mut Shaft> {
        self.shafts.iter_mut().collect()
    }

    fn permanent_writes(&self) -> usize {
        self.permanent_writes
    }
}
