//! Finds the files that the network needs: the two model files, and the runtime library if it
//! is there.

use std::path::{Path, PathBuf};

/// The files that the neural tracker loads.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TrackerFiles {
    /// The ONNX Runtime library, which runs the model files faster. Without it, the engine that
    /// is built in runs them.
    pub library: Option<PathBuf>,
    /// Turns one picture into features.
    pub features: PathBuf,
    /// Finds points in the features of several pictures.
    pub head: PathBuf,
}

impl TrackerFiles {
    /// The files in one folder, or `None` when a model file is missing.
    pub fn in_folder(folder: &Path) -> Option<Self> {
        let library = format!(
            "{}onnxruntime{}",
            std::env::consts::DLL_PREFIX,
            std::env::consts::DLL_SUFFIX
        );
        let file = |name: &str| Some(folder.join(name)).filter(|path| path.is_file());
        Some(Self {
            library: file(&library),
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
