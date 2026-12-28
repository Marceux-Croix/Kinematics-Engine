//! The plugins in one folder: each has a folder of its own with a `plugin.toml`.

use crate::manifest::{Manifest, ManifestError};
use std::{
    fs,
    path::{Path, PathBuf},
};

pub struct Shelf {
    folder: PathBuf,
}

/// A plugin that was found, or a folder with a mistake in it.
pub struct Listed {
    pub folder: PathBuf,
    pub manifest: Result<Manifest, ManifestError>,
}

impl Shelf {
    pub fn new(folder: &Path) -> Self {
        Self {
            folder: folder.into(),
        }
    }

    /// Every plugin, in the order of the folder names.
    pub fn list(&self) -> Vec<Listed> {
        let entries = fs::read_dir(&self.folder).into_iter().flatten().flatten();
        let mut folders: Vec<PathBuf> = entries
            .map(|entry| entry.path())
            .filter(|path| path.join("plugin.toml").is_file())
            .collect();
        folders.sort();
        let read = |folder: PathBuf| Listed {
            manifest: Manifest::read(&folder),
            folder,
        };
        folders.into_iter().map(read).collect()
    }

    pub fn find(&self, name: &str) -> Option<(PathBuf, Manifest)> {
        self.list().into_iter().find_map(|listed| {
            let manifest = listed.manifest.ok()?;
            (manifest.name == name).then_some((listed.folder, manifest))
        })
    }
}
