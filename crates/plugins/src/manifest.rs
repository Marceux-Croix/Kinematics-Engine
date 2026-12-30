//! The manifest: the file `plugin.toml` that describes a plugin.

use crate::interface::{API_VERSION, Kind, Setting};
use serde::{Deserialize, Serialize};
use std::{collections::BTreeMap, fs, path::Path};
use thiserror::Error;

/// The content of `plugin.toml`. An unknown key is a mistake.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Manifest {
    /// Name by which the user chooses and allows the plugin: ASCII letters, numbers, `-` and `_`.
    pub name: String,
    /// Version of the plugin itself, in the words of its author.
    pub version: String,
    /// What the plugin does (the key `type`).
    #[serde(rename = "type")]
    pub kind: Kind,
    /// Major version of the interface that the plugin was written for.
    pub api: String,
    /// How the plugin runs.
    pub run: Run,
    /// The WebAssembly component or the program, as a path inside the folder of the plugin.
    pub file: String,
    /// Command line arguments, for a program only.
    #[serde(default)]
    pub arguments: Vec<String>,
    /// Must hold the permission that the type needs.
    #[serde(default)]
    pub permissions: Vec<Permission>,
    /// Settings that the user can change, by name.
    #[serde(default)]
    pub controls: BTreeMap<String, Control>,
}

/// How a plugin runs.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Run {
    /// In a sandbox without any access.
    Wasm,
    /// As a program with all the rights of the user, so the user must allow it.
    Process,
}

/// A kind of data or access that a plugin asks for. It gets nothing else.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Permission {
    /// Camera pictures.
    Frames,
    /// The learned model.
    Model,
    /// Motor positions.
    Motors,
    /// The motors, outputs and inputs themselves, which only a driver gets.
    Devices,
}

/// A control that the program draws in its own style.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Control {
    /// A number from `min` to `max`.
    Slider {
        min: f64,
        max: f64,
        default: f64,
        #[serde(default)]
        label: Option<String>,
    },
    /// Off or on. The plugin gets 0 or 1.
    Switch {
        default: bool,
        #[serde(default)]
        label: Option<String>,
    },
}

/// Why a manifest was not taken. The text is shown to the user after the words about the plugin.
#[derive(Debug, Error)]
pub enum ManifestError {
    /// The file cannot be read.
    #[error("its file plugin.toml cannot be read: {0}")]
    File(#[from] std::io::Error),
    /// Not valid TOML, a missing or unknown key, or a wrong kind of value.
    #[error("its file plugin.toml has a mistake: {0}")]
    Toml(#[from] toml::de::Error),
    /// Written for another interface version. Holds that version.
    #[error("it needs interface version {0}; this program has version {API_VERSION}")]
    Version(String),
    /// The values are readable but not allowed. Holds the reason.
    #[error("{0}")]
    Wrong(String),
}

impl Manifest {
    /// Reads and checks `plugin.toml` in a plugin folder.
    pub fn read(folder: &Path) -> Result<Self, ManifestError> {
        Self::parse(&fs::read_to_string(folder.join("plugin.toml"))?)
    }

    /// Parses the text of a manifest and checks its version, permission, name, file path and slider
    /// limits.
    pub fn parse(text: &str) -> Result<Self, ManifestError> {
        // The version comes first: a plugin for a newer one may have keys that this
        // program does not know, and the user should hear about the version.
        let table: toml::Table = toml::from_str(text)?;
        let api = table.get("api").and_then(toml::Value::as_str);
        if let Some(api) = api.filter(|api| *api != API_VERSION) {
            return Err(ManifestError::Version(api.into()));
        }
        let manifest: Self = toml::from_str(text)?;
        let wrong = |words: &str| Err(ManifestError::Wrong(words.into()));
        let needed = match manifest.kind {
            Kind::Exporter => Permission::Model,
            Kind::Explorer => Permission::Motors,
            Kind::Tracker => Permission::Frames,
            Kind::Driver => Permission::Devices,
        };
        if !manifest.permissions.contains(&needed) {
            return wrong(&format!(
                "it does not list the permission {needed:?} that it needs"
            ));
        }
        let plain = |c: char| c.is_ascii_alphanumeric() || "-_".contains(c);
        if manifest.name.is_empty() || !manifest.name.chars().all(plain) {
            return wrong("its name may have only letters, numbers and dashes");
        }
        let inside = Path::new(&manifest.file);
        let normal = |part| matches!(part, std::path::Component::Normal(_));
        if manifest.file.is_empty() || !inside.components().all(normal) {
            return wrong("its file must lie in its own folder");
        }
        for (name, control) in &manifest.controls {
            if let Control::Slider {
                min, max, default, ..
            } = control
                && !(min < max && (min..=max).contains(&default))
            {
                return wrong(&format!("the slider {name} has impossible limits"));
            }
        }
        Ok(manifest)
    }

    /// Every control at its default.
    pub fn defaults(&self) -> Vec<Setting> {
        let controls = self.controls.iter();
        controls
            .map(|(name, control)| Setting {
                name: name.clone(),
                value: match control {
                    Control::Slider { default, .. } => *default,
                    Control::Switch { default, .. } => f64::from(u8::from(*default)),
                },
            })
            .collect()
    }
}

impl Control {
    /// The nearest value that the control can have.
    pub fn fit(&self, value: f64) -> Option<f64> {
        if !value.is_finite() {
            return None;
        }
        Some(match self {
            Self::Slider { min, max, .. } => value.clamp(*min, *max),
            Self::Switch { .. } => f64::from(u8::from(value >= 0.5)),
        })
    }
}
