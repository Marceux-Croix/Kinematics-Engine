//! Version 1 of the plugin interfaces is stable (docs/PLUGINS.md). The files in
//! `tests/v1` are frozen: they were made when the version was declared. When a test
//! here fails, the change breaks plugins that exist. Do not edit the frozen files to
//! make it pass.

mod common;

use device::{InputBus, MotorBus, MotorId, OutputBus};
use plugins::*;
use serde_json::Value;
use std::{env::consts::EXE_SUFFIX, fs, path::PathBuf};
use tempfile::TempDir;

fn frozen(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/v1")
        .join(name)
}

fn text(path: PathBuf) -> String {
    // Git may change line ends on Windows.
    fs::read_to_string(path).unwrap().replace("\r\n", "\n")
}

#[test]
fn the_wit_interface_is_the_one_of_version_1() {
    let now = text(PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("wit/plugin.wit"));
    assert!(
        now == text(frozen("plugin.wit")),
        "wit/plugin.wit is frozen; put a new interface in a new file (docs/PLUGINS.md)"
    );
    assert_eq!(API_VERSION, "1");
}

/// The manifest with every key of version 1 reads as before.
#[test]
fn a_manifest_of_version_1_is_still_read() {
    let manifest = Manifest::parse(&text(frozen("manifest.toml"))).unwrap();
    assert_eq!(manifest.kind, Kind::Tracker);
    assert_eq!(manifest.run, Run::Process);
    assert_eq!(manifest.arguments, ["--fast"]);
    use Permission::{Devices, Frames, Model, Motors};
    assert_eq!(manifest.permissions, [Frames, Model, Motors, Devices]);
    let defaults: Vec<_> = manifest.defaults().into_iter().map(|s| s.value).collect();
    assert_eq!(defaults, [1.0, 0.5]);
}

#[test]
fn a_newer_plugin_is_refused_with_its_version() {
    let newer = text(frozen("manifest.toml")).replace("api = \"1\"", "api = \"2\"");
    let newer = format!("a-key-of-version-2 = true\n{newer}");
    let error = Manifest::parse(&newer).unwrap_err();
    assert!(matches!(error, ManifestError::Version(_)), "{error}");
    assert_eq!(
        error.to_string(),
        "it needs interface version 2; this program has version 1"
    );
}

/// Every call and answer form of version 1 is read and written as it was. The match
/// has no catch-all, so that a new form cannot be added without a look at this file.
#[test]
fn the_calls_and_answers_of_version_1_keep_their_form() {
    let mut forms = std::collections::BTreeSet::new();
    for kind in ["exporter", "explorer", "tracker", "driver"] {
        for line in text(frozen(&format!("{kind}.jsonl"))).lines() {
            let line: Value = serde_json::from_str(line).unwrap();
            if let Some(answer) = line.get("plugin") {
                let read: Answer = serde_json::from_value(answer.clone()).unwrap();
                assert_eq!(&serde_json::to_value(&read).unwrap(), answer);
                forms.insert(match read {
                    Answer::Saved(_) => "saved",
                    Answer::Pose(_) => "pose",
                    Answer::Points(_) => "points",
                    Answer::Seen(_) => "seen",
                    Answer::Done => "done",
                    Answer::Inventory(_) => "inventory",
                    Answer::Motor(_) => "motor",
                    Answer::Input(_) => "input",
                    Answer::Failed(_) => "failed",
                });
            } else if !matches!(line["program"]["call"].as_str(), Some("start" | "next")) {
                // Calls with pictures are checked by the recorded plugin and by the
                // Rust helper's own test.
                let call = &line["program"];
                let read: Call = serde_json::from_value(call.clone()).unwrap();
                assert_eq!(&serde_json::to_value(&read).unwrap(), call);
                forms.insert(match read {
                    Call::Save { .. } => "save",
                    Call::NextPose { .. } => "next_pose",
                    Call::Start { .. } | Call::Next { .. } => unreachable!(),
                    Call::Restart => "restart",
                    Call::Scan => "scan",
                    Call::ReadMotor { .. } => "read_motor",
                    Call::SetGoal { .. } => "set_goal",
                    Call::SetCaps { .. } => "set_caps",
                    Call::SetTorque { .. } => "set_torque",
                    Call::SetOutput { .. } => "set_output",
                    Call::ReadInput { .. } => "read_input",
                });
            }
        }
    }
    assert_eq!(forms.len(), 19, "{forms:?}");
}

/// The WebAssembly components were built when version 1 was declared.
fn prebuilt(kind: &str) -> TempDir {
    let folder = common::folder();
    let code = fs::read(frozen(&format!("{kind}.wasm"))).unwrap();
    common::write(folder.path(), kind, "1", &code);
    folder
}

#[test]
fn the_components_of_version_1_still_run() {
    let folder = prebuilt("exporter");
    let mut slot = Slot::load(folder.path(), false, &[]).unwrap();
    let save = Call::Save {
        model: "{}".into(),
        settings: vec![],
    };
    let saved = slot.call(&save).unwrap();
    assert!(matches!(saved, Answer::Saved(Ok(document)) if document.text == "frozen"));

    let folder = prebuilt("explorer");
    let mut slot = Slot::load(folder.path(), false, &[]).unwrap();
    let next = Call::NextPose {
        poses: vec![vec![0.1, -0.2]],
        reach: 0.4,
        settings: vec![],
    };
    assert_eq!(
        slot.call(&next).unwrap(),
        Answer::Pose(Some(vec![0.1, -0.2]))
    );

    let folder = prebuilt("tracker");
    let mut slot = Slot::load(folder.path(), false, &[]).unwrap();
    let picture = Picture {
        width: 8,
        height: 8,
        pixels: vec![3; 64],
    };
    let start = Call::Start {
        first: picture.clone(),
        moving: vec![picture.clone()],
        settings: vec![],
    };
    slot.call(&start).unwrap();
    let seen = slot.call(&Call::Next { now: picture }).unwrap();
    let there = Place { x: 11.0, y: 20.0 };
    assert_eq!(seen, Answer::Seen(vec![Some(there)]));
    slot.call(&Call::Restart).unwrap();

    let folder = prebuilt("driver");
    let mut driver = DriverBus::load(folder.path(), true).unwrap();
    assert!(driver.scan().unwrap().is_empty());
    assert_eq!(driver.outputs().unwrap().len(), 1);
    driver.set_output("h", 1.0).unwrap();
    assert_eq!(driver.read_input("t").unwrap().value, Some(25.0));
}

/// A program plugin that knows only the recorded conversation of its type.
fn recorded(kind: &str) -> TempDir {
    let folder = common::folder();
    let test = std::env::current_exe().unwrap();
    let name = format!("recorded{EXE_SUFFIX}");
    // Where the test lies below the build folder differs between cargo's versions.
    let mut built = test
        .ancestors()
        .map(|folder| folder.join("examples").join(&name));
    let program = built.find(|program| program.exists()).unwrap();
    fs::copy(program, folder.path().join(&name)).unwrap();
    let permission = common::NEEDS.iter().find(|(k, _)| *k == kind).unwrap().1;
    let record = frozen(&format!("{kind}.jsonl"));
    let record = toml::Value::String(record.display().to_string());
    let manifest = format!(
        "name = \"recorded\"\nversion = \"1\"\ntype = \"{kind}\"\napi = \"1\"\n\
         run = \"process\"\nfile = \"{name}\"\narguments = [{record}]\n\
         permissions = [\"{permission}\"]\n\
         [controls.detail]\nkind = \"slider\"\nmin = 0\nmax = 10\ndefault = 5\n"
    );
    fs::write(folder.path().join("plugin.toml"), manifest).unwrap();
    folder
}

fn picture(first: u8) -> Picture {
    Picture {
        width: 2,
        height: 2,
        pixels: (first..first + 4).collect(),
    }
}

#[test]
fn the_recorded_programs_of_version_1_still_run() {
    let load = |kind: &str| {
        let folder = recorded(kind);
        let slot = Slot::load(folder.path(), true, &[]).unwrap();
        (folder, slot)
    };
    let (_folder, mut slot) = load("exporter");
    let settings = slot.settings().to_vec();
    for (model, good) in [("{}", true), ("[]", false)] {
        let call = Call::Save {
            model: model.into(),
            settings: settings.clone(),
        };
        let answer = slot.call(&call).unwrap();
        assert!(matches!(&answer, Answer::Saved(result) if result.is_ok() == good));
    }

    let (_folder, mut slot) = load("explorer");
    let mut poses = vec![vec![0.0, 0.5]];
    for wanted in [Some(vec![0.25, 0.5]), None] {
        let call = Call::NextPose {
            poses: poses.clone(),
            reach: 0.45,
            settings: settings.clone(),
        };
        assert_eq!(slot.call(&call).unwrap(), Answer::Pose(wanted));
        poses.push(vec![0.25, 0.5]);
    }

    let (_folder, mut slot) = load("tracker");
    let calls = [
        Call::Start {
            first: picture(1),
            moving: vec![picture(5)],
            settings,
        },
        Call::Next { now: picture(9) },
        Call::Next { now: picture(13) },
        Call::Restart,
    ];
    for call in calls {
        slot.call(&call).unwrap();
    }

    let folder = recorded("driver");
    let mut driver = DriverBus::load(folder.path(), true).unwrap();
    let motor = MotorId("1".into());
    assert_eq!(driver.scan().unwrap()[0].max_speed, 2.0);
    assert_eq!(driver.read(&motor).unwrap().position, Some(0.25));
    driver.set_goal(&motor, 0.5).unwrap();
    driver.set_caps(&motor, 1.0, 0.5).unwrap();
    driver.set_torque(&motor, false).unwrap();
    driver.set_output("out", 1.0).unwrap();
    assert_eq!(driver.read_input("in").unwrap().value, Some(25.0));
    let gone = driver.read(&motor).unwrap_err();
    assert!(gone.to_string().contains("the motor is gone"), "{gone}");
}

/// Writes the frozen components. Run once, when a version is declared stable, and
/// never again for that version.
#[test]
#[ignore = "writes the frozen files of a new interface version"]
fn freeze_the_components() {
    let components = [
        ("exporter", common::exporter("frozen")),
        ("explorer", common::explorer()),
        ("tracker", common::tracker(1.0, "")),
        ("driver", common::driver()),
    ];
    for (kind, code) in components {
        let file = frozen(&format!("{kind}.wasm"));
        assert!(!file.exists(), "{} is frozen already", file.display());
        fs::write(file, code).unwrap();
    }
}
