//! What the window needs to know to list plugins and draw their controls.

use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PluginKind {
    Exporter,
    Explorer,
    Tracker,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PluginInfo {
    pub name: String,
    pub version: String,
    /// `None` when the plugin's own description has a mistake.
    pub kind: Option<PluginKind>,
    pub active: bool,
    pub controls: Vec<ControlInfo>,
    /// Why it cannot be used, or what went wrong with it.
    pub problem: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ControlInfo {
    pub name: String,
    pub label: String,
    #[serde(flatten)]
    pub shape: ControlShape,
    /// A switch is 0 or 1.
    pub value: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "shape", rename_all = "snake_case")]
pub enum ControlShape {
    Slider { min: f64, max: f64 },
    Switch,
}
