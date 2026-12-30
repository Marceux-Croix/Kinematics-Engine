//! Finds the files that the network needs: the runtime library and the two model files.

use crate::engine::Engine;
use std::path::{Path, PathBuf};

/// The three files that the neural tracker loads.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TrackerFiles {
    /// The ONNX Runtime library, which runs the model files. A build with the feature
    /// `rten` does not use it, and the file need not be there.
    pub library: PathBuf,
    /// Turns one picture into features.
    pub features: PathBuf,
    /// Finds points in the features of several pictures.
    pub head: PathBuf,
}

impl TrackerFiles {
    /// The files in one folder, or `None` when one that this build needs is missing.
    pub fn in_folder(folder: &Path) -> Option<Self> {
        let library = format!(
            "{}onnxruntime{}",
            std::env::consts::DLL_PREFIX,
            std::env::consts::DLL_SUFFIX
        );
        let file = |name: &str| Some(folder.join(name)).filter(|path| path.is_file());
        let library = if Engine::CHOSEN.needs_library() {
            file(&library)?
        } else {
            folder.join(&library)
        };
        Some(Self {
            library,
            features: file("features.onnx")?,
            head: file("head.onnx")?,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_folder_without_the_files_gives_nothing() {
        assert_eq!(TrackerFiles::in_folder(Path::new("src")), None);
    }
}
