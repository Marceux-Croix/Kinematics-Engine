//! The file `plugin.toml` that describes a plugin.

use crate::interface::{API_VERSION, Kind, Setting};
use serde::{Deserialize, Serialize};
use std::{collections::BTreeMap, fs, path::Path};
use thiserror::Error;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Manifest {
    pub name: String,
    pub version: String,
    #[serde(rename = "type")]
    pub kind: Kind,
    /// Major version of the interface that the plugin was written for.
    pub api: String,
    pub run: Run,
    /// The WebAssembly component or the program, in the folder of the plugin.
    pub file: String,
    /// For a program only.
    #[serde(default)]
    pub arguments: Vec<String>,
    #[serde(default)]
    pub permissions: Vec<Permission>,
    #[serde(default)]
    pub controls: BTreeMap<String, Control>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Run {
    /// In a sandbox without any access.
    Wasm,
    /// As a program with all the rights of the user, so the user must allow it.
    Process,
}

/// The data that a plugin asks for. It gets nothing else.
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
    Slider {
        min: f64,
        max: f64,
        default: f64,
        #[serde(default)]
        label: Option<String>,
    },
    Switch {
        default: bool,
        #[serde(default)]
        label: Option<String>,
    },
}

#[derive(Debug, Error)]
pub enum ManifestError {
    #[error("its file plugin.toml cannot be read: {0}")]
    File(#[from] std::io::Error),
    #[error("its file plugin.toml has a mistake: {0}")]
    Toml(#[from] toml::de::Error),
    #[error("it needs interface version {0}; this program has version {API_VERSION}")]
    Version(String),
    #[error("{0}")]
    Wrong(String),
}

impl Manifest {
    pub fn read(folder: &Path) -> Result<Self, ManifestError> {
        Self::parse(&fs::read_to_string(folder.join("plugin.toml"))?)
    }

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
