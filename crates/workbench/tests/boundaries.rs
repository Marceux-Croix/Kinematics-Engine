//! Rules about which code may know what. They read the source, so a change that
//! breaks a rule fails here and not on somebody's arm.

use std::{fs, path::Path};

/// Crates that must work with any arm, any device and any operating system.
const CORE: [&str; 8] = [
    "device",
    "mechanism",
    "estimator",
    "vision",
    "learner",
    "motion",
    "session-log",
    "safety/src/guard.rs",
];

fn sources(path: &Path) -> Vec<(String, String)> {
    if path.is_file() {
        let text = fs::read_to_string(path).unwrap();
        return vec![(path.display().to_string(), text)];
    }
    let entries = fs::read_dir(path).unwrap();
    let paths = entries.map(|entry| entry.unwrap().path());
    paths
        .filter(|path| path.is_dir() || path.extension().is_some_and(|kind| kind == "rs"))
        .flat_map(|path| sources(&path))
        .collect()
}

fn crates() -> std::path::PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .into()
}

#[test]
fn the_core_names_no_arm_device_or_system() {
    let forbidden = [
        "sim::",
        "so-101",
        "so101",
        "dynamixel",
        "feetech",
        "sts3215",
        "target_os",
        "cfg(windows)",
        "cfg(unix)",
        "desktop_arm",
    ];
    let mut checked = 0;
    for name in CORE {
        let path = crates().join(name);
        let path = if path.is_dir() {
            path.join("src")
        } else {
            path
        };
        for (file, text) in sources(&path) {
            let text = text.to_lowercase();
            for word in forbidden {
                assert!(!text.contains(word), "{file} contains {word:?}");
            }
            checked += 1;
        }
    }
    assert!(checked > 20, "only {checked} files were checked");
}

#[test]
fn only_the_safety_process_opens_motors() {
    let mut openers = vec![];
    for entry in fs::read_dir(crates()).unwrap() {
        let folder = entry.unwrap().path();
        if folder.ends_with("sim") {
            continue;
        }
        for (file, text) in sources(&folder.join("src")) {
            if text.contains("SimMotorBus") {
                openers.push(file);
            }
        }
    }
    assert_eq!(openers.len(), 1, "{openers:?}");
    assert!(
        openers[0]
            .replace('\\', "/")
            .ends_with("safety/src/main.rs")
    );
}
