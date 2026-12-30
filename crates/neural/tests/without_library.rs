//! The neural tracker works without the runtime library. In a file of its own: a program loads
//! the library only once, so no other test may load it before.

use neural::{Model, TrackerFiles};
use std::path::Path;

#[test]
fn a_library_that_is_missing_or_broken_does_not_take_the_tracker_away() {
    let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../models/locotrack");
    let files = TrackerFiles::in_folder(&folder).expect("the model files are in the repository");
    let broken = tempfile::NamedTempFile::new().unwrap();
    for library in [None, Some(broken.path().to_path_buf())] {
        let files = TrackerFiles {
            library,
            ..files.clone()
        };
        Model::load(&files).expect("the engine that is built in");
    }
}
