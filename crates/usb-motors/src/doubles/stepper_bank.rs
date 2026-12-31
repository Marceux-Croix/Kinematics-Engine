//! Simulated MKS closed-loop steppers on one line.

use super::{Device, Shaft};
use std::{f64::consts::TAU, time::Duration};

const STEP: f64 = TAU / 16_384.0;

/// The steppers. They answer only at 38400 bits per second, unless that is changed.
pub struct StepperBank {
    pub steppers: Vec<Stepper>,
    pub baud: Option<u32>,
    permanent_writes: usize,
}

/// One stepper.
pub struct Stepper {
    pub address: u8,
    pub firmware: [u8; 3],
    pub mode: u8,
    /// In milliamperes.
    pub current: u16,
    pub microsteps: u8,
    pub shaft: Shaft,
}

impl StepperBank {
    /// SERVO42D motors with the addresses 1, 2, 3 and so on, at these positions in radians, without
    /// torque.
    pub fn new(positions: &[f64]) -> Self {
        let steppers = positions
            .iter()
            .zip(1..)
            .map(|(&position, address)| Stepper {
                address,
                firmware: [1, 0, 9],
                mode: 5,
                current: 1600,
                microsteps: 16,
                shaft: Shaft::at(position),
            });
        Self {
            steppers: steppers.collect(),
            baud: Some(38_400),
            permanent_writes: 0,
        }
    }
}

impl Stepper {
    /// Returns the data of the answer, and whether permanent memory was written.
    fn obey(&mut self, code: u8, data: &[u8]) -> (Vec<u8>, bool) {
        let answer = match (code, data) {
            (0x31, []) => {
                let steps = (self.shaft.position / STEP).round() as i64;
                steps.to_be_bytes()[2..].to_vec()
            }
            (0x3A, []) => vec![self.shaft.on.into()],
            (0x40, []) => vec![
                0x11,
                self.firmware[0],
                self.firmware[1],
                self.firmware[2],
                0x10,
            ],
            (0x47, []) => {
                let mut settings = vec![0; 34];
                settings[0] = self.mode;
                settings[1..3].copy_from_slice(&self.current.to_be_bytes());
                settings[4] = self.microsteps;
                settings
            }
            (0x83, [high, low, 0]) => {
                self.current = u16::from_be_bytes([*high, *low]);
                vec![2]
            }
            (0xF3, [on]) => {
                // The shaft stays where it is.
                self.shaft.goal = self.shaft.position;
                self.shaft
                    .switch(*on == 1, f64::from(self.current) / 1600.0);
                vec![1]
            }
            (0xF5, [high, low, _, goal @ ..]) if self.shaft.on => {
                let speed = f64::from(u16::from_be_bytes([*high, *low]));
                let steps = i32::from_be_bytes(goal.try_into().expect("4 bytes"));
                let factor = match self.microsteps {
                    16 | 32 | 64 => 1.0,
                    other => 16.0 / f64::from(other),
                };
                self.shaft.speed = speed * factor * TAU / 60.0;
                self.shaft.goal = f64::from(steps) * STEP;
                vec![1]
            }
            (0xF5, _) => vec![0],
            _ => return (vec![], true),
        };
        (answer, false)
    }
}

impl Device for StepperBank {
    fn take(&mut self, bytes: &[u8], baud: u32) -> Vec<u8> {
        let mut answers = vec![];
        if self.baud.is_some_and(|own| own != baud) {
            return answers;
        }
        let [0xFA, address, code, data @ .., sum] = bytes else {
            return answers;
        };
        let total: u32 = bytes[..bytes.len() - 1].iter().map(|b| u32::from(*b)).sum();
        if total as u8 != *sum {
            return answers;
        }
        for stepper in &mut self.steppers {
            if stepper.address != *address || stepper.shaft.gone {
                continue;
            }
            let (data, permanent) = stepper.obey(*code, data);
            self.permanent_writes += usize::from(permanent);
            let mut frame = vec![0xFB, *address, *code];
            frame.extend(data);
            frame.push(frame.iter().map(|b| u32::from(*b)).sum::<u32>() as u8);
            answers.extend(frame);
        }
        answers
    }

    fn step(&mut self, time: Duration) {
        self.steppers
            .iter_mut()
            .for_each(|motor| motor.shaft.step(time));
    }

    fn shafts(&mut self) -> Vec<&mut Shaft> {
        self.steppers
            .iter_mut()
            .map(|motor| &mut motor.shaft)
            .collect()
    }

    fn permanent_writes(&self) -> usize {
        self.permanent_writes
    }
}
