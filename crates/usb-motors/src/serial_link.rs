//! A serial port of the computer as a `Link`.

use crate::link::{Link, LinkError};
use serial2::SerialPort;
use std::{
    io,
    path::Path,
    time::{Duration, Instant},
};

/// One open serial port.
pub struct SerialLink {
    port: SerialPort,
    baud: u32,
    opened: Instant,
}

impl SerialLink {
    /// Opens the port. Many boards of the Arduino kind restart when this happens.
    ///
    /// Fails when another copy of this program has the port, because goals from two programs would
    /// make the motors jump. Windows does that by itself.
    pub fn open(path: &Path) -> Result<Self, LinkError> {
        let baud = 115_200;
        let mut port = SerialPort::open(path, baud).map_err(lost)?;
        #[cfg(unix)]
        {
            use rustix::{
                fs::{FlockOperation, flock},
                termios::ioctl_tiocexcl,
            };
            let used = |_| LinkError("another program uses the port".into());
            flock(&port, FlockOperation::NonBlockingLockExclusive).map_err(used)?;
            // For the programs that look at no lock. Some systems do not do this for a
            // pseudo-terminal.
            ioctl_tiocexcl(&port).map_err(|error| lost(error.into()))?;
        }
        // A write that takes this long means that the port no longer works.
        port.set_write_timeout(Duration::from_millis(200))
            .map_err(lost)?;
        Ok(Self {
            port,
            baud,
            opened: Instant::now(),
        })
    }
}

impl Link for SerialLink {
    fn send(&mut self, bytes: &[u8]) -> Result<(), LinkError> {
        self.port.write_all(bytes).map_err(lost)
    }

    fn receive(&mut self, inbox: &mut Vec<u8>, wait: Duration) -> Result<(), LinkError> {
        // Some systems take a timeout of zero as "wait forever".
        let wait = wait.max(Duration::from_millis(1));
        self.port.set_read_timeout(wait).map_err(lost)?;
        let mut buffer = [0; 1024];
        match self.port.read(&mut buffer) {
            Ok(0) => Err(LinkError("the port was closed".into())),
            Ok(count) => {
                inbox.extend_from_slice(&buffer[..count]);
                Ok(())
            }
            Err(error)
                if matches!(
                    error.kind(),
                    io::ErrorKind::TimedOut
                        | io::ErrorKind::WouldBlock
                        | io::ErrorKind::Interrupted
                ) =>
            {
                Ok(())
            }
            Err(error) => Err(lost(error)),
        }
    }

    fn discard(&mut self) -> Result<(), LinkError> {
        self.port.discard_input_buffer().map_err(lost)
    }

    fn set_baud(&mut self, baud: u32) -> Result<(), LinkError> {
        let mut settings = self.port.get_configuration().map_err(lost)?;
        settings.set_baud_rate(baud).map_err(lost)?;
        self.port.set_configuration(&settings).map_err(lost)?;
        self.baud = baud;
        Ok(())
    }

    fn baud(&self) -> u32 {
        self.baud
    }

    fn now(&self) -> Duration {
        self.opened.elapsed()
    }
}

fn lost(error: io::Error) -> LinkError {
    LinkError(error.to_string())
}
