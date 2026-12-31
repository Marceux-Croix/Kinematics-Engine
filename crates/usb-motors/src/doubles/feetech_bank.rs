//! Simulated Feetech STS servos on one line.

use super::{Device, Shaft};
use std::{f64::consts::TAU, time::Duration};

const STEP: f64 = TAU / 4096.0;

/// The servos. They answer only at 1000000 bits per second, unless that is changed.
pub struct FeetechBank {
    pub servos: Vec<Servo>,
    /// `None` answers at every line speed, for a pseudo-terminal, which has none.
    pub baud: Option<u32>,
    pub knows_sync_read: bool,
    permanent_writes: usize,
}

/// One servo with its registers.
pub struct Servo {
    pub registers: [u8; 71],
    pub shaft: Shaft,
}

impl FeetechBank {
    /// Servos with the ids 1, 2, 3 and so on, at these positions in radians, without torque.
    pub fn new(positions: &[f64]) -> Self {
        let servos = positions.iter().zip(1..).map(|(&position, id)| {
            let mut registers = [0; 71];
            registers[..9].copy_from_slice(&[3, 7, 0, 9, 3, id, 0, 0, 1]);
            registers[11..13].copy_from_slice(&4095u16.to_le_bytes());
            registers[18] = 12;
            registers[30] = 1;
            // The torque limit after the power comes on.
            registers[48..50].copy_from_slice(&1000u16.to_le_bytes());
            registers[62] = 74;
            registers[63] = 30;
            Servo {
                registers,
                shaft: Shaft::at(position),
            }
        });
        Self {
            servos: servos.collect(),
            baud: Some(1_000_000),
            knows_sync_read: true,
            permanent_writes: 0,
        }
    }

    /// Carries out one instruction and returns the answers.
    fn obey(&mut self, id: u8, kind: u8, data: &[u8]) -> Vec<u8> {
        let mut answers = vec![];
        for servo in &mut self.servos {
            if let Some(on) = servo.shaft.dip.take() {
                servo.registers[41..48].fill(0);
                servo.registers[48..50].copy_from_slice(&1000u16.to_le_bytes());
                (servo.shaft.on, servo.shaft.speed) = (on, 3400.0 * STEP);
                servo.registers[40] = on.into();
            }
            let own = servo.registers[5];
            if servo.shaft.gone || (id != 0xFE && id != own) {
                continue;
            }
            match kind {
                1 => answers.extend(reply(own, servo.error(), &[])),
                2 => answers.extend(servo.read(data[0], data[1])),
                3 => {
                    self.permanent_writes += servo.write(data[0], &data[1..]);
                    if id == own {
                        answers.extend(reply(own, servo.error(), &[]));
                    }
                }
                0x82 if self.knows_sync_read && data[2..].contains(&own) => {
                    answers.extend(servo.read(data[0], data[1]));
                }
                0x83 => {
                    let length = usize::from(data[1]);
                    let mine = data[2..].chunks(length + 1).find(|part| part[0] == own);
                    if let Some(part) = mine {
                        self.permanent_writes += servo.write(data[0], &part[1..]);
                    }
                }
                _ => {}
            }
        }
        answers
    }
}

impl Servo {
    fn error(&self) -> u8 {
        self.registers[65]
    }

    fn read(&mut self, address: u8, length: u8) -> Vec<u8> {
        let steps = (self.shaft.position / STEP).round();
        let sign = if steps < 0.0 { 1 << 15 } else { 0 };
        let position = (steps.abs() as u16 | sign).to_le_bytes();
        self.registers[56..58].copy_from_slice(&position);
        self.registers[40] = self.shaft.on.into();
        let from = usize::from(address);
        let data = &self.registers[from..from + usize::from(length)];
        reply(self.registers[5], self.error(), data)
    }

    /// Returns 1 when permanent memory was written.
    fn write(&mut self, address: u8, data: &[u8]) -> usize {
        let from = usize::from(address);
        self.registers[from..from + data.len()].copy_from_slice(data);
        let word = |at: usize| u16::from_le_bytes([self.registers[at], self.registers[at + 1]]);
        let goal = word(42);
        let size = f64::from(goal & 0x7FFF) * STEP;
        self.shaft.goal = if goal >> 15 == 1 { -size } else { size };
        // A speed of 0 is no limit.
        let speed = if word(46) == 0 { 3400 } else { word(46) };
        self.shaft.speed = f64::from(speed) * STEP;
        let torque = f64::from(word(48)) / 1000.0;
        self.shaft.switch(self.registers[40] == 1, torque);
        usize::from(from < 40 || from == 55)
    }
}

fn reply(id: u8, error: u8, data: &[u8]) -> Vec<u8> {
    let mut frame = vec![0xFF, 0xFF, id, data.len() as u8 + 2, error];
    frame.extend_from_slice(data);
    let sum: u32 = frame[2..].iter().map(|byte| u32::from(*byte)).sum();
    frame.push(!(sum as u8));
    frame
}

impl Device for FeetechBank {
    fn take(&mut self, bytes: &[u8], baud: u32) -> Vec<u8> {
        let mut answers = vec![];
        if self.baud.is_some_and(|own| own != baud) {
            return answers;
        }
        let mut rest = bytes;
        while let [0xFF, 0xFF, id, length, kind, ..] = *rest {
            let size = usize::from(length) + 4;
            if id == 0xFF || length < 2 || rest.len() < size {
                break;
            }
            let sum: u32 = rest[2..size].iter().map(|byte| u32::from(*byte)).sum();
            if sum as u8 == 0xFF {
                answers.extend(self.obey(id, kind, &rest[5..size - 1]));
            }
            rest = &rest[size..];
        }
        answers
    }

    fn step(&mut self, time: Duration) {
        self.servos
            .iter_mut()
            .for_each(|servo| servo.shaft.step(time));
    }

    fn shafts(&mut self) -> Vec<&mut Shaft> {
        self.servos
            .iter_mut()
            .map(|servo| &mut servo.shaft)
            .collect()
    }

    fn permanent_writes(&self) -> usize {
        self.permanent_writes
    }
}
