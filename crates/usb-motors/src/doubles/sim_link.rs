//! A simulated line with the timing of a real one.

use super::Device;
use crate::link::{Link, LinkError, wire_time};
use std::{
    collections::VecDeque,
    sync::{Arc, Mutex},
    time::Duration,
};

/// What can go wrong on a line.
#[derive(Clone, Debug, Default)]
pub struct Trouble {
    /// The adapter returns all that is sent, as one that joins the two directions on one wire does.
    pub echo: bool,
    /// The next answers in which one bit is turned over.
    pub damage: u32,
    /// The next answers that end one byte early.
    pub shorten: u32,
    /// Bytes that come before each answer.
    pub noise: Vec<u8>,
    /// The plug is pulled.
    pub unplugged: bool,
}

/// One line with a device. Clones share the line, so a test can keep one.
#[derive(Clone)]
pub struct SimLink(Arc<Mutex<Line>>);

struct Line {
    device: Box<dyn Device>,
    now: Duration,
    baud: u32,
    /// When the wire is free again.
    free: Duration,
    /// Bytes on their way to the program, and when they arrive.
    coming: VecDeque<(Duration, Vec<u8>)>,
    /// Time that the adapter holds each answer back.
    latency: Duration,
    trouble: Trouble,
    /// Number of times that something was sent.
    messages: usize,
}

impl SimLink {
    /// A line whose adapter holds each answer back for 1 ms, the time of one USB frame.
    pub fn new(device: impl Device + 'static) -> Self {
        Self(Arc::new(Mutex::new(Line {
            device: Box::new(device),
            now: Duration::ZERO,
            baud: 115_200,
            free: Duration::ZERO,
            coming: VecDeque::new(),
            latency: Duration::from_millis(1),
            trouble: Trouble::default(),
            messages: 0,
        })))
    }

    /// Lets time pass, for the line and the device.
    pub fn wait(&self, time: Duration) {
        self.line().pass(time);
    }

    /// Sets what goes wrong from now on.
    pub fn trouble(&self, trouble: Trouble) {
        self.line().trouble = trouble;
    }

    pub fn set_latency(&self, latency: Duration) {
        self.line().latency = latency;
    }

    /// Changes or reads the truth of one motor.
    pub fn shaft<T>(&self, index: usize, look: impl FnOnce(&mut super::Shaft) -> T) -> T {
        look(self.line().device.shafts()[index])
    }

    pub fn permanent_writes(&self) -> usize {
        self.line().device.permanent_writes()
    }

    pub fn messages(&self) -> usize {
        self.line().messages
    }

    fn line(&self) -> std::sync::MutexGuard<'_, Line> {
        self.0
            .lock()
            .expect("no test panics while it holds the line")
    }
}

impl Line {
    fn pass(&mut self, time: Duration) {
        const STEP: Duration = Duration::from_millis(1);
        let mut left = time;
        while !left.is_zero() {
            let step = left.min(STEP);
            self.device.step(step);
            left -= step;
        }
        self.now += time;
    }

    fn check(&self) -> Result<(), LinkError> {
        if self.trouble.unplugged {
            return Err(LinkError("the port was closed".into()));
        }
        Ok(())
    }
}

impl Link for SimLink {
    fn send(&mut self, bytes: &[u8]) -> Result<(), LinkError> {
        let mut line = self.line();
        line.check()?;
        line.messages += 1;
        let baud = line.baud;
        let sent = line.free.max(line.now) + wire_time(baud, bytes.len());
        if line.trouble.echo {
            let arrives = sent + line.latency;
            line.coming.push_back((arrives, bytes.to_vec()));
        }
        let mut answer = line.device.take(bytes, baud);
        line.free = sent;
        if answer.is_empty() {
            return Ok(());
        }
        if line.trouble.damage > 0 {
            line.trouble.damage -= 1;
            let middle = answer.len() / 2;
            answer[middle] ^= 0x04;
        }
        if line.trouble.shorten > 0 {
            line.trouble.shorten -= 1;
            answer.pop();
        }
        let mut all = line.trouble.noise.clone();
        all.extend(answer);
        line.free = sent + wire_time(baud, all.len());
        let arrives = line.free + line.latency;
        line.coming.push_back((arrives, all));
        Ok(())
    }

    fn receive(&mut self, inbox: &mut Vec<u8>, wait: Duration) -> Result<(), LinkError> {
        let mut line = self.line();
        line.check()?;
        let end = line.now + wait;
        let next = line.coming.front().map(|(arrives, _)| *arrives);
        let Some(arrives) = next.filter(|arrives| *arrives <= end) else {
            line.pass(wait);
            return Ok(());
        };
        let pause = arrives.saturating_sub(line.now);
        line.pass(pause);
        let (_, bytes) = line.coming.pop_front().expect("it was just seen");
        inbox.extend(bytes);
        Ok(())
    }

    fn discard(&mut self) -> Result<(), LinkError> {
        let mut line = self.line();
        let now = line.now;
        line.coming.retain(|(arrives, _)| *arrives > now);
        line.check()
    }

    fn set_baud(&mut self, baud: u32) -> Result<(), LinkError> {
        self.line().baud = baud;
        Ok(())
    }

    fn baud(&self) -> u32 {
        self.line().baud
    }

    fn now(&self) -> Duration {
        self.line().now
    }
}
