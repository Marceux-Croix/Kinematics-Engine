//! The turning part of a simulated motor.

use std::time::Duration;

/// A shaft that goes to its goal at a steady speed. Angles are in radians.
#[derive(Clone, Debug)]
pub struct Shaft {
    pub position: f64,
    pub goal: f64,
    /// Highest speed in radians per second.
    pub speed: f64,
    /// Whether the motor has torque.
    pub on: bool,
    /// Something blocks it.
    pub held: bool,
    /// Its cable is pulled.
    pub gone: bool,
    /// A load holds it this far (radians) below its goal.
    pub sag: f64,
    /// Its power is off for a moment before the next message, so that it forgets its caps. The value
    /// says whether the torque is on after that.
    pub dip: Option<bool>,
    /// The farthest that it has moved from where it was first.
    pub traveled: f64,
    /// Share of the rated torque that it was limited to when its torque came on.
    pub torque_at_start: Option<f64>,
    began: f64,
}

impl Shaft {
    /// A shaft without torque. Its goal and speed are those that jump when the torque comes on.
    pub fn at(position: f64) -> Self {
        Self {
            position,
            goal: 0.0,
            speed: 5.0,
            on: false,
            held: false,
            gone: false,
            sag: 0.0,
            dip: None,
            traveled: 0.0,
            torque_at_start: None,
            began: position,
        }
    }

    pub fn step(&mut self, time: Duration) {
        if self.on && !self.held {
            let most = self.speed * time.as_secs_f64();
            self.position += (self.goal - self.sag - self.position).clamp(-most, most);
        }
        self.traveled = self.traveled.max((self.position - self.began).abs());
    }

    /// Turns the torque on or off, with this torque limit.
    pub fn switch(&mut self, on: bool, torque: f64) {
        if on && !self.on {
            self.torque_at_start.get_or_insert(torque);
        }
        self.on = on;
    }
}
