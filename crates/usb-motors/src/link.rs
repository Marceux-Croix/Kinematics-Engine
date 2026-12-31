//! A two-way line of bytes to the devices on one port. The real one is a serial port. The tests put
//! simulated devices behind it.

use std::{fmt, time::Duration};

/// The line is gone, for example because the plug was pulled. Holds the reason for the user.
#[derive(Clone, Debug, PartialEq)]
pub struct LinkError(pub String);

impl fmt::Display for LinkError {
    fn fmt(&self, formatter: &mut fmt::Formatter) -> fmt::Result {
        formatter.write_str(&self.0)
    }
}

/// One serial line. Eight data bits, no parity, one stop bit.
pub trait Link: Send {
    /// Sends all the bytes.
    fn send(&mut self, bytes: &[u8]) -> Result<(), LinkError>;

    /// Adds the bytes that arrive to `inbox`. Returns as soon as some arrived, or after `wait`.
    fn receive(&mut self, inbox: &mut Vec<u8>, wait: Duration) -> Result<(), LinkError>;

    /// Throws away what arrived and was not read.
    fn discard(&mut self) -> Result<(), LinkError>;

    /// Sets the speed of the line in bits per second. Fails when the port cannot do that speed; the
    /// line can still be used.
    fn set_baud(&mut self, baud: u32) -> Result<(), LinkError>;

    /// The present speed of the line in bits per second.
    fn baud(&self) -> u32;

    /// Time since the line was opened.
    fn now(&self) -> Duration;
}

/// Longest time that an adapter keeps an answer back before it passes it on. The common FTDI chips
/// hold a short answer for 16 ms unless the computer is set up otherwise.
const ADAPTER: Duration = Duration::from_millis(18);

/// Longest wait for `bytes` bytes, sent and received, at the speed of the line.
pub fn answer_time(link: &dyn Link, bytes: usize) -> Duration {
    ADAPTER + wire_time(link.baud(), bytes)
}

/// Time that this many bytes take on the wire: ten bits each, with the start and the stop bit.
pub fn wire_time(baud: u32, bytes: usize) -> Duration {
    Duration::from_secs_f64(bytes as f64 * 10.0 / f64::from(baud))
}

/// Reads until `take` returns a value or `wait` has passed. `take` gets all bytes that arrived so
/// far, and may remove those that it has used.
pub fn receive_until<T>(
    link: &mut dyn Link,
    wait: Duration,
    mut take: impl FnMut(&mut Vec<u8>) -> Option<T>,
) -> Result<Option<T>, LinkError> {
    let end = link.now() + wait;
    let mut inbox = vec![];
    loop {
        let left = end.saturating_sub(link.now());
        if left.is_zero() {
            return Ok(None);
        }
        let before = inbox.len();
        link.receive(&mut inbox, left)?;
        if inbox.len() > before
            && let Some(found) = take(&mut inbox)
        {
            return Ok(Some(found));
        }
    }
}
