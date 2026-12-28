//! E5: a recorded session runs through every version of a plugin.

mod common;

use common::*;
use device::{CameraInfo, Frame};
use plugins::{Slot, replay};
use serde_json::json;
use session_log::{Event, SessionReader, SessionWriter};
use std::{path::Path, time::Duration};

fn session(folder: &Path) -> SessionReader {
    let camera = CameraInfo {
        name: "front".into(),
        width: 64,
        height: 48,
    };
    let mut writer = SessionWriter::create(folder, vec![], vec![camera]).unwrap();
    let mut second = 0;
    let mut time = || {
        second += 1;
        Duration::from_secs(second)
    };
    for shade in 0..5 {
        let frame = Frame {
            width: 64,
            height: 48,
            time: Duration::ZERO,
            rgb: vec![shade; 64 * 48 * 3],
        };
        writer.add_picture(time(), 0, &frame).unwrap();
    }
    let looks: Vec<[f64; 2]> = (0..25).map(|i| [0.01 * f64::from(i), 0.0]).collect();
    for (module, value) in [
        ("watched", json!({ "motors": looks })),
        ("estimator", json!({ "links": [] })),
        ("limits", json!({ "links": [] })),
        ("somebody else", json!(3)),
    ] {
        let module = module.into();
        writer.add(time(), Event::Result { module, value }).unwrap();
    }
    writer.flush().unwrap();
    SessionReader::open(folder).unwrap()
}

#[test]
fn a_session_replays_through_every_type_and_version() {
    let record = folder();
    let session = session(&record.path().join("one"));
    let versions = [
        ("exporter", "1", exporter("a"), 2),
        ("exporter", "2", exporter("b"), 2),
        ("explorer", "1", explorer(), 3),
        ("tracker", "1", tracker(1.0, ""), 4),
        ("tracker", "2", tracker(-2.0, ""), 4),
    ];
    for (kind, version, code, calls) in versions {
        let plugin = folder();
        write(plugin.path(), kind, version, &code);
        let mut slot = Slot::load(plugin.path(), false, &[]).unwrap();
        assert_eq!(replay(&session, &mut slot).unwrap().calls, calls, "{kind}");
    }
}

#[test]
fn a_replay_tells_where_a_version_fails() {
    let record = folder();
    let session = session(&record.path().join("one"));
    let plugin = folder();
    let later = "(if (i32.gt_u (global.get $calls) (i32.const 2)) (then (unreachable)))";
    write(plugin.path(), "tracker", "3", &tracker(1.0, later));
    let mut slot = Slot::load(plugin.path(), false, &[]).unwrap();
    let error = replay(&session, &mut slot).unwrap_err().to_string();
    assert!(error.starts_with("at call 4, it crashed"), "{error}");
}
