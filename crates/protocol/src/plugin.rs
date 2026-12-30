//! What the window needs to know to list plugins and draw their controls.

use serde::{Deserialize, Serialize};

/// The built-in part that a plugin can take the place of.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PluginKind {
    /// Writes the learned model as a file.
    Exporter,
    /// Chooses the poses to look at while the machine is learned.
    Explorer,
    /// Follows points on the machine from picture to picture.
    Tracker,
}

/// One plugin in the plugins folder.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PluginInfo {
    /// Name from the plugin's description, or of its folder when that has a mistake.
    pub name: String,
    /// Version of the plugin in use, else of the one in the folder. Empty when the
    /// description has a mistake.
    pub version: String,
    /// `None` when the plugin's own description has a mistake.
    pub kind: Option<PluginKind>,
    /// Whether it is in use now.
    pub active: bool,
    /// The settings that the plugin declares, for the window to draw.
    pub controls: Vec<ControlInfo>,
    /// Why it cannot be used, or what went wrong with it.
    pub problem: Option<String>,
}

/// One setting of a plugin, with its present value.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ControlInfo {
    /// The name that `Command::SetControl` takes.
    pub name: String,
    /// The words shown next to it.
    pub label: String,
    /// How it is drawn. Its fields appear directly in the JSON object of the control.
    #[serde(flatten)]
    pub shape: ControlShape,
    /// A switch is 0 or 1.
    pub value: f64,
}

/// How a setting of a plugin is drawn. In JSON the field `shape` names the variant.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "shape", rename_all = "snake_case")]
pub enum ControlShape {
    /// A number between `min` and `max`.
    Slider { min: f64, max: f64 },
    /// On or off.
    Switch,
}
