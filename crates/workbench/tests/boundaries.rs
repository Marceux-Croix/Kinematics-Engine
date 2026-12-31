//! Rules about which code may know what. They read the source, so a change that
//! breaks a rule fails here and not on somebody's arm.

use std::{fs, path::Path};

/// Crates that must work with any arm, any device and any operating system.
const CORE: [&str; 17] = [
    "control",
    "sequence",
    "device",
    "mechanism",
    "estimator",
    "vision",
    "learner",
    "motion",
    "session-log",
    "weights",
    "body",
    "touch",
    "safety/src/guard.rs",
    "safety/src/outputs.rs",
    "safety/src/inputs.rs",
    "safety/src/pace.rs",
    "safety/src/stall.rs",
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

/// The code without its tests, which may use the simulated machines. They are not in the
/// program.
fn shipped(text: &str) -> &str {
    let tests =
        ["mod tests", "pub(crate) mod tests"].map(|name| format!("#[cfg(test)]\n{name} {{"));
    let starts = tests.iter().filter_map(|start| text.find(start));
    &text[..starts.min().unwrap_or(text.len())]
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
        "tm12",
        "techman",
        "dynamixel",
        "feetech",
        "sts3215",
        "target_os",
        "cfg(windows)",
        "cfg(unix)",
        "desktop_arm",
        "count_servo",
        "countservo",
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
            let text = shipped(&text).to_lowercase();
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
            let opens = ["SimMotorBus", "SteppingBus", "usb_motors::"];
            if opens.iter().any(|bus| shipped(&text).contains(bus)) {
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

#[test]
fn only_the_safety_process_starts_a_driver() {
    let mut starters = vec![];
    for entry in fs::read_dir(crates()).unwrap() {
        let folder = entry.unwrap().path();
        if folder.ends_with("plugins") {
            continue;
        }
        for (file, text) in sources(&folder.join("src")) {
            if text.contains("DriverBus::load") {
                starters.push(file.replace('\\', "/"));
            }
        }
    }
    assert_eq!(starters.len(), 1, "{starters:?}");
    assert!(starters[0].ends_with("safety/src/main.rs"));
}

/// P2: everything works without a network. The window and the programs name no other
/// computer.
#[test]
fn nothing_needs_a_network() {
    let root = crates().parent().unwrap().to_path_buf();
    let mut files: Vec<(String, String)> = sources(&crates().join("workbench/src"));
    files.extend(sources(&crates().join("cli/src")));
    let panels = ["ui/src", "ui/src/panels"].map(|folder| root.join(folder));
    for folder in panels {
        for entry in fs::read_dir(folder).unwrap() {
            let path = entry.unwrap().path();
            if path.is_file() {
                files.push((
                    path.display().to_string(),
                    fs::read_to_string(&path).unwrap(),
                ));
            }
        }
    }
    for page in ["ui/index.html", "ui/stickers.html"] {
        files.push((page.into(), fs::read_to_string(root.join(page)).unwrap()));
    }
    assert!(files.len() > 30, "only {} files were checked", files.len());
    // The name of the SVG format looks like an address, but nothing loads it.
    let known = ["http://www.w3.org/2000/svg", "https://example.com"];
    for (file, text) in files {
        for (place, _) in text.match_indices("://") {
            let start = text[..place].rfind(|c: char| !c.is_ascii_alphabetic());
            let link = &text[start.map_or(0, |at| at + 1)..];
            let local = [
                "http://localhost",
                "http://127.0.0.1",
                "http://{",
                "ws://${",
            ];
            let allowed = local
                .iter()
                .chain(&known)
                .any(|good| link.starts_with(good));
            let words: String = link.chars().take(40).collect();
            // Tests of the server name foreign pages to refuse them.
            let refused = file.contains("server.rs") || file.contains("api.rs");
            assert!(allowed || refused, "{file} names {words}");
        }
    }
}

/// P3: the calculations use the processor only, so they do not depend on the maker of the
/// graphics card. Only the browser draws with it.
#[test]
fn nothing_calculates_on_a_graphics_card() {
    let lock = fs::read_to_string(crates().parent().unwrap().join("Cargo.lock")).unwrap();
    for name in ["wgpu", "metal", "ash", "cust", "opencl", "ocl", "vulkano"] {
        assert!(
            !lock.contains(&format!("name = \"{name}\"")),
            "{name} needs a graphics card"
        );
    }
    let neural = fs::read_to_string(crates().join("neural/Cargo.toml")).unwrap();
    for choice in ["cuda", "coreml", "directml", "rocm", "openvino"] {
        assert!(
            !neural.contains(choice),
            "{choice} is for one maker's cards"
        );
    }
}
