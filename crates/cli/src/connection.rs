//! Talks to the workbench on this computer.

use anyhow::{Context, bail};
use protocol::{Answer, ArmState, Command, Hello};
use std::{thread, time::Duration};
use ureq::Agent;

/// A link to the HTTP interface of a workbench on this computer.
pub struct Connection {
    agent: Agent,
    address: String,
}

const EVERY: Duration = Duration::from_millis(200);
/// Looks in a row that must show a resting arm. A motion begins a little after its
/// command.
const RESTING: u32 = 3;

impl Connection {
    /// Makes a link to the workbench on this port. It does not connect yet. A request
    /// that takes more than 10 seconds fails.
    pub fn to(port: u16) -> Self {
        let config = Agent::config_builder()
            .timeout_global(Some(Duration::from_secs(10)))
            .http_status_as_error(false)
            .build();
        Self {
            agent: config.into(),
            address: format!("http://localhost:{port}/api"),
        }
    }

    /// Sends a command and returns whether the workbench accepted it. A motion that
    /// the command starts goes on after this returns.
    pub fn ask(&self, command: &Command) -> anyhow::Result<Answer> {
        let request = self.agent.post(format!("{}/command", self.address));
        let mut response = request.send_json(command).context(NOT_THERE)?;
        Ok(response.body_mut().read_json()?)
    }

    /// Reads what the arm does now.
    pub fn state(&self) -> anyhow::Result<ArmState> {
        Ok(self.get("state")?.body_mut().read_json()?)
    }

    /// Reads what changes seldom: the model, the sequence and the plugins.
    pub fn hello(&self) -> anyhow::Result<Hello> {
        Ok(self.get("hello")?.body_mut().read_json()?)
    }

    /// The learned model as a file of this format, "urdf" or "mjcf".
    pub fn model(&self, format: &str) -> anyhow::Result<String> {
        let mut response = self.get(&format!("model.{format}"))?;
        let text = response.body_mut().read_to_string()?;
        if !response.status().is_success() {
            bail!("{text}");
        }
        Ok(text)
    }

    /// Waits for the end of whatever the arm does, and returns its last state.
    pub fn wait_until_rest(&self, mut look: impl FnMut(&ArmState)) -> anyhow::Result<ArmState> {
        let mut resting = 0;
        loop {
            thread::sleep(EVERY);
            let state = self.state()?;
            look(&state);
            resting = if state.busy || state.learning.is_some() {
                0
            } else {
                resting + 1
            };
            if resting == RESTING {
                return Ok(state);
            }
        }
    }

    /// Fetches `/api/<what>`. An HTTP error status is not an error here.
    fn get(&self, what: &str) -> anyhow::Result<ureq::http::Response<ureq::Body>> {
        let request = self.agent.get(format!("{}/{what}", self.address));
        request.call().context(NOT_THERE)
    }
}

const NOT_THERE: &str = "the workbench does not answer; start it first";
