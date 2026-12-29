//! One command makes a plugin that builds, passes its test and loads (E3). The first
//! build of this test compiles the plugin interface and takes some minutes.

use std::{path::Path, process::Command};

#[test]
fn one_command_makes_a_running_plugin_of_each_type() {
    let into = tempfile::tempdir().unwrap();
    // Kept from one run to the next, so only the first one is slow.
    let target = Path::new(env!("CARGO_TARGET_TMPDIR")).join("new-plugins");
    for kind in ["exporter", "explorer", "tracker", "driver"] {
        let name = format!("my-{kind}");
        // The command builds the plugin and runs it on its sample data.
        let status = Command::new(env!("CARGO_BIN_EXE_arm"))
            .args(["new-plugin", kind, &name, "--into"])
            .arg(into.path())
            .arg("--target-dir")
            .arg(&target)
            .status()
            .unwrap();
        assert!(status.success(), "{kind}");
        let folder = into.path().join(&name);
        // It loads from the folder as it lies there.
        plugins::Slot::load(&folder, true, &[]).unwrap_or_else(|fault| panic!("{kind}: {fault}"));
    }
}

#[test]
fn a_wrong_name_and_a_taken_folder_are_refused() {
    let into = tempfile::tempdir().unwrap();
    std::fs::create_dir(into.path().join("taken")).unwrap();
    for name in ["../up", "Capital", "taken"] {
        let output = Command::new(env!("CARGO_BIN_EXE_arm"))
            .args(["new-plugin", "tracker", name, "--into"])
            .arg(into.path())
            .output()
            .unwrap();
        assert!(!output.status.success(), "{name}");
    }
}
