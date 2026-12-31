//! Simulated Dynamixel servos of the X series on one line.

use super::{Device, Shaft};
use crate::dynamixel::crc;
use std::{f64::consts::TAU, time::Duration};

const STEP: f64 = TAU / 4096.0;
const SPEED: f64 = 0.229 * TAU / 60.0;

/// The servos. They answer only at 1000000 bits per second, unless that is changed.
pub struct DynamixelBank {
    pub servos: Vec<Servo>,
    pub baud: Option<u32>,
    permanent_writes: usize,
}

/// One servo with its registers.
pub struct Servo {
    pub registers: [u8; 147],
    pub shaft: Shaft,
}

impl DynamixelBank {
    /// XL330-M288 servos with the ids 1, 2, 3 and so on, at these positions in radians, without
    /// torque. `mode` is the operating mode.
    pub fn new(positions: &[f64], mode: u8) -> Self {
        let servos = positions.iter().zip(1..).map(|(&position, id)| {
            let mut registers = [0; 147];
            registers[..2].copy_from_slice(&1200u16.to_le_bytes());
            registers[7] = id;
            registers[11] = mode;
            // No second id.
            registers[12] = 255;
            registers[36..38].copy_from_slice(&885u16.to_le_bytes());
            registers[38..40].copy_from_slice(&1750u16.to_le_bytes());
            registers[44..48].copy_from_slice(&445u32.to_le_bytes());
            registers[48..52].copy_from_slice(&4095u32.to_le_bytes());
            registers[68] = 2;
            registers[100..102].copy_from_slice(&885u16.to_le_bytes());
            registers[102..104].copy_from_slice(&1750u16.to_le_bytes());
            registers[146] = 31;
            Servo {
                registers,
                shaft: Shaft::at(position),
            }
        });
        Self {
            servos: servos.collect(),
            baud: Some(1_000_000),
            permanent_writes: 0,
        }
    }

    fn obey(&mut self, id: u8, kind: u8, data: &[u8]) -> Vec<u8> {
        let half = |at: usize| usize::from(u16::from_le_bytes([data[at], data[at + 1]]));
        let mut answers = vec![];
        for servo in &mut self.servos {
            if let Some(on) = servo.shaft.dip.take() {
                servo.registers[100..102].copy_from_slice(&885u16.to_le_bytes());
                servo.registers[102..104].copy_from_slice(&1750u16.to_le_bytes());
                servo.registers[108..116].fill(0);
                (servo.shaft.on, servo.shaft.speed) = (on, 445.0 * SPEED);
                servo.registers[64] = on.into();
            }
            let own = servo.registers[7];
            if servo.shaft.gone || (id != 0xFE && id != own) {
                continue;
            }
            match kind {
                1 => answers.extend(status(own, servo.alert(), &servo.registers[..3])),
                2 => answers.extend(servo.read(half(0), half(2))),
                0x82 if data[4..].contains(&own) => answers.extend(servo.read(half(0), half(2))),
                0x83 => {
                    let mine = data[4..].chunks(half(2) + 1).find(|part| part[0] == own);
                    if let Some(part) = mine {
                        self.permanent_writes += servo.write(half(0), &part[1..]);
                    }
                }
                _ => {}
            }
        }
        answers
    }
}

impl Servo {
    fn alert(&self) -> u8 {
        if self.registers[70] == 0 { 0 } else { 0x80 }
    }

    fn read(&mut self, from: usize, length: usize) -> Vec<u8> {
        let steps = (self.shaft.position / STEP).round() as i32;
        self.registers[132..136].copy_from_slice(&steps.to_le_bytes());
        self.registers[64] = self.shaft.on.into();
        let id = self.registers[7];
        status(id, self.alert(), &self.registers[from..from + length])
    }

    /// Returns 1 when permanent memory was written.
    fn write(&mut self, from: usize, data: &[u8]) -> usize {
        self.registers[from..from + data.len()].copy_from_slice(data);
        let whole = |at: usize| {
            let bytes = &self.registers[at..at + 4];
            i32::from_le_bytes(bytes.try_into().expect("4 bytes"))
        };
        self.shaft.goal = f64::from(whole(116)) * STEP;
        // The profile does nothing in the current-based mode.
        let by_current = self.registers[11] == 5;
        let profile = if by_current { 0 } else { whole(112) };
        let speed = if profile == 0 { 445 } else { profile };
        self.shaft.speed = f64::from(speed) * SPEED;
        let (at, full) = if by_current {
            (102, 1750.0)
        } else {
            (100, 885.0)
        };
        let torque = u16::from_le_bytes([self.registers[at], self.registers[at + 1]]);
        self.shaft
            .switch(self.registers[64] == 1, f64::from(torque) / full);
        usize::from(from < 64)
    }
}

fn status(id: u8, error: u8, data: &[u8]) -> Vec<u8> {
    let mut packet = vec![0xFF, 0xFF, 0xFD, 0, id];
    packet.extend((data.len() as u16 + 4).to_le_bytes());
    packet.extend([0x55, error]);
    packet.extend_from_slice(data);
    packet.extend(crc(&packet).to_le_bytes());
    packet
}

impl Device for DynamixelBank {
    fn take(&mut self, bytes: &[u8], baud: u32) -> Vec<u8> {
        let mut answers = vec![];
        if self.baud.is_some_and(|own| own != baud) {
            return answers;
        }
        let mut rest = bytes;
        while let [0xFF, 0xFF, 0xFD, 0, id, low, high, kind, ..] = *rest {
            let size = usize::from(u16::from_le_bytes([low, high])) + 7;
            if size < 10 || rest.len() < size {
                break;
            }
            let (content, sum) = rest[..size].split_at(size - 2);
            if crc(content).to_le_bytes() == sum {
                answers.extend(self.obey(id, kind, &content[8..]));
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
