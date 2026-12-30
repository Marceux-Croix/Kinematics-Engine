//! Exchanges lines with a running program over its standard input and output. Two threads write and
//! read, so a program that stops reading or answering never holds up the caller.

use crate::runner::Fault;
use std::{
    io::{BufRead, BufReader, Read, Write},
    sync::mpsc::{self, Receiver, RecvTimeoutError, Sender},
    thread,
    time::Duration,
};

/// The two pipes of one program.
pub(crate) struct Lines {
    /// Lines for the thread that writes. `None` once the input of the program was closed.
    questions: Option<Sender<String>>,
    /// Lines of the program. `None` tells that it takes or gives no more.
    answers: Receiver<Option<String>>,
}

impl Lines {
    /// Starts the threads on the standard input (`input`) and standard output (`output`) of a
    /// program. They end when the program ends.
    pub fn new(mut input: impl Write + Send + 'static, output: impl Read + Send + 'static) -> Self {
        let (questions, to_write) = mpsc::channel::<String>();
        let (tell, answers) = mpsc::channel();
        let written = tell.clone();
        thread::spawn(move || {
            for line in to_write {
                let sent = input
                    .write_all(line.as_bytes())
                    .and_then(|()| input.flush());
                if sent.is_err() {
                    let _ = written.send(None);
                    return;
                }
            }
        });
        thread::spawn(move || {
            for line in BufReader::new(output).lines().map_while(Result::ok) {
                if tell.send(Some(line)).is_err() {
                    return;
                }
            }
            let _ = tell.send(None);
        });
        Self {
            questions: Some(questions),
            answers,
        }
    }

    /// Sends one line, given without its line end, and returns the line that comes back. `patience`
    /// is the longest time for both together.
    ///
    /// Fails with `Fault::Slow` after that time and closes the input, because a late answer would
    /// be taken for the answer to the next line. Fails with `Fault::Crash` when the program ended or
    /// its input is closed.
    pub fn exchange(&mut self, mut line: String, patience: Duration) -> Result<String, Fault> {
        let ended = || Fault::Crash("it ended".into());
        line.push('\n');
        let questions = self.questions.as_ref().ok_or_else(ended)?;
        questions.send(line).map_err(|_| ended())?;
        match self.answers.recv_timeout(patience) {
            Ok(answer) => answer.ok_or_else(ended),
            Err(RecvTimeoutError::Disconnected) => Err(ended()),
            Err(RecvTimeoutError::Timeout) => {
                self.close();
                Err(Fault::Slow)
            }
        }
    }

    /// Closes the input of the program, which tells it to end. A line that is still being written
    /// is finished first.
    pub fn close(&mut self) {
        self.questions = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{
        io::{self, empty, pipe},
        time::Instant,
    };

    const SHORT: Duration = Duration::from_millis(200);

    #[test]
    fn a_line_gets_the_line_that_comes_back() {
        let (from, to) = pipe().unwrap();
        // Whatever is written comes back.
        let mut lines = Lines::new(to, from);
        for text in ["one", "two"] {
            let answer = lines.exchange(text.into(), Duration::from_secs(5));
            assert_eq!(answer.unwrap(), text);
        }
    }

    #[test]
    fn a_program_that_does_not_read_costs_no_more_than_the_time_limit() {
        let (_unread, to) = pipe().unwrap();
        let (from, _silent) = pipe().unwrap();
        let mut lines = Lines::new(to, from);
        let begun = Instant::now();
        // Far more than a pipe holds.
        let fault = lines.exchange("x".repeat(4 << 20), SHORT).unwrap_err();
        assert!(matches!(fault, Fault::Slow), "{fault}");
        assert!(begun.elapsed() < 5 * SHORT);
        let fault = lines.exchange("more".into(), SHORT).unwrap_err();
        assert!(matches!(fault, Fault::Crash(_)), "{fault}");
    }

    #[test]
    fn a_program_that_ended_is_noticed_at_once() {
        let begun = Instant::now();
        let mut lines = Lines::new(io::sink(), empty());
        let fault = lines.exchange("x".into(), Duration::from_secs(60));
        assert!(matches!(fault, Err(Fault::Crash(_))));
        assert!(begun.elapsed() < Duration::from_secs(10));
    }
}
