//! WebAssembly plugins, good and bad.

mod common;

use common::*;
use plugins::*;
use std::time::{Duration, Instant};

fn save() -> Call {
    Call::Save {
        model: "{}".into(),
        settings: vec![],
    }
}

fn picture(width: u32, height: u32) -> Picture {
    Picture {
        width,
        height,
        pixels: vec![7; (width * height) as usize],
    }
}

fn start(picture: &Picture) -> Call {
    Call::Start {
        first: picture.clone(),
        moving: vec![picture.clone()],
        settings: vec![],
    }
}

fn next() -> Call {
    Call::Next {
        now: picture(64, 48),
    }
}

fn text_of(slot: &mut Slot) -> String {
    match slot.call(&save()).unwrap() {
        Answer::Saved(Ok(document)) => document.text,
        other => panic!("{other:?}"),
    }
}

fn x_of(answer: &Answer) -> f64 {
    match answer {
        Answer::Seen(places) => places[0].unwrap().x,
        other => panic!("{other:?}"),
    }
}

#[test]
fn every_type_answers() {
    let folder = folder();
    write(folder.path(), "exporter", "1", &exporter("hello"));
    let mut slot = Slot::load(folder.path(), false, &[]).unwrap();
    assert_eq!(text_of(&mut slot), "hello");

    write(folder.path(), "explorer", "1", &explorer());
    let mut slot = Slot::load(folder.path(), false, &[]).unwrap();
    let call = Call::NextPose {
        poses: vec![vec![0.1, -0.2, 0.3], vec![0.0; 3]],
        reach: 0.4,
        settings: vec![],
    };
    let pose = Answer::Pose(Some(vec![0.1, -0.2, 0.3]));
    assert_eq!(slot.call(&call).unwrap(), pose);

    write(folder.path(), "tracker", "1", &tracker(1.5, ""));
    let mut slot = Slot::load(folder.path(), false, &[]).unwrap();
    slot.call(&start(&picture(64, 48))).unwrap();
    slot.call(&next()).unwrap();
    assert_eq!(x_of(&slot.call(&next()).unwrap()), 13.0);
    slot.call(&Call::Restart).unwrap();
    assert_eq!(x_of(&slot.call(&next()).unwrap()), 11.5);
}

/// E4: whatever a plugin does, the caller gets an answer soon and goes on.
#[test]
fn bad_plugins_are_contained() {
    let endless = "(loop (br 0)) (i32.const 0)";
    let crash = "(unreachable)";
    let wild = "(i32.load (i32.const -8))";
    let deep = "(call 1 (i32.const 0) (i32.const 0) (i32.const 0) (i32.const 0))";
    // Asks for memory until it gets none, and then crashes.
    let greedy = "(loop $more (br_if $more (i32.ne (memory.grow (i32.const 256)) (i32.const -1)))) (unreachable)";
    for (name, body) in [
        ("endless", endless),
        ("crash", crash),
        ("wild", wild),
        ("deep", deep),
        ("greedy", greedy),
    ] {
        let folder = folder();
        write(folder.path(), "exporter", "1", &exporter_that(body));
        let mut slot = Slot::load(folder.path(), false, &[]).unwrap();
        let begun = Instant::now();
        let fault = slot.call(&save()).unwrap_err();
        println!("{name}: {fault} after {:?}", begun.elapsed());
        assert!(begun.elapsed() < Duration::from_secs(2));
        if name == "endless" {
            assert!(matches!(fault, Fault::Slow));
        }
    }
}

#[test]
fn a_file_name_that_leads_elsewhere_is_refused() {
    for name in ["../../x", "/etc/x1", ".hidden", "a b c d"] {
        let length = name.len();
        let body = format!(
            r#"(i32.store (i32.const 4) (i32.const 100)) (i32.store (i32.const 8) (i32.const {length}))
            (i32.const 0)) (data (i32.const 100) "{name}""#
        );
        let folder = folder();
        write(folder.path(), "exporter", "1", &exporter_that(&body));
        let mut slot = Slot::load(folder.path(), false, &[]).unwrap();
        assert!(
            matches!(slot.call(&save()), Err(Fault::Nonsense(_))),
            "{name}"
        );
    }
}

/// E2: at most 2 seconds, with recorded pictures of full size, and nothing lost.
#[test]
fn a_swap_is_fast_and_keeps_the_state() {
    let folder = folder();
    write(folder.path(), "tracker", "1", &tracker(1.0, ""));
    let large = picture(1280, 720);
    let now = Call::Next { now: large.clone() };
    let sample = [start(&large), now.clone(), now.clone(), now];
    let mut slot = Slot::load(folder.path(), false, &sample).unwrap();
    assert!(slot.set("detail", 7.0));
    slot.call(&start(&large)).unwrap();
    for _ in 0..4 {
        slot.call(&next()).unwrap();
    }
    write(folder.path(), "tracker", "2", &tracker(2.0, ""));
    let begun = Instant::now();
    slot.swap(folder.path(), &sample).unwrap();
    println!("the swap took {:?}", begun.elapsed());
    assert!(begun.elapsed() < Duration::from_secs(2));
    assert_eq!(slot.manifest().version, "2");
    assert_eq!(slot.settings()[0].value, 7.0);
    // The new version has seen the four pictures too, at 2 pixels each.
    assert_eq!(x_of(&slot.call(&next()).unwrap()), 20.0);
}

#[test]
fn a_new_version_that_does_not_work_is_not_taken() {
    let folder = folder();
    write(folder.path(), "exporter", "1", &exporter("old"));
    let mut slot = Slot::load(folder.path(), false, &[save()]).unwrap();
    write(
        folder.path(),
        "exporter",
        "2",
        &exporter_that("(unreachable)"),
    );
    assert!(slot.swap(folder.path(), &[save()]).is_err());
    std::fs::write(folder.path().join("plugin.wasm"), b"not a component").unwrap();
    assert!(slot.swap(folder.path(), &[save()]).is_err());
    std::fs::write(folder.path().join("plugin.toml"), "name = 3").unwrap();
    assert!(slot.swap(folder.path(), &[save()]).is_err());
    assert_eq!(slot.manifest().version, "1");
    assert_eq!(text_of(&mut slot), "old");
}

/// The new version passes the recorded pictures and fails later.
#[test]
fn a_version_that_fails_later_gives_way_to_the_old_one() {
    let folder = folder();
    write(folder.path(), "tracker", "1", &tracker(1.0, ""));
    let small = picture(64, 48);
    let mut slot = Slot::load(folder.path(), false, &[]).unwrap();
    slot.call(&start(&small)).unwrap();
    slot.call(&next()).unwrap();
    let later = "(if (i32.gt_u (global.get $calls) (i32.const 3)) (then (unreachable)))";
    write(folder.path(), "tracker", "2", &tracker(1.0, later));
    slot.swap(folder.path(), &[start(&small), next()]).unwrap();
    assert_eq!(x_of(&slot.call(&next()).unwrap()), 12.0);
    assert_eq!(slot.manifest().version, "2");
    // The fourth call crashes. The old version catches up and answers.
    assert_eq!(x_of(&slot.call(&next()).unwrap()), 13.0);
    assert_eq!(slot.manifest().version, "1");
    assert!(slot.returned.as_deref().unwrap().contains("crashed"));
}

/// The old version fails once while it catches up, and works at the next call.
#[test]
fn an_old_version_that_fails_once_stays_in_reserve() {
    let folder = folder();
    let small = picture(64, 48);
    // A place that is not a number makes the answer to the third picture a bad one.
    let once = "(if (i32.eq (global.get $calls) (i32.const 3)) \
                (then (global.set $x (f64.const nan))))";
    write(folder.path(), "tracker", "1", &tracker(1.0, once));
    let mut slot = Slot::load(folder.path(), false, &[]).unwrap();
    slot.call(&start(&small)).unwrap();
    slot.call(&next()).unwrap();
    let later = "(if (i32.gt_u (global.get $calls) (i32.const 3)) (then (unreachable)))";
    write(folder.path(), "tracker", "2", &tracker(1.0, later));
    slot.swap(folder.path(), &[start(&small), next()]).unwrap();
    slot.call(&next()).unwrap();
    // Version 2 crashes, and version 1 gives its one bad answer.
    assert!(matches!(slot.call(&next()), Err(Fault::Nonsense(_))));
    assert_eq!(slot.manifest().version, "2");
    assert_eq!(x_of(&slot.call(&next()).unwrap()), 13.0);
    assert_eq!(slot.manifest().version, "1");
}

#[test]
fn controls_stay_inside_their_limits() {
    let folder = folder();
    write(folder.path(), "exporter", "1", &exporter("x"));
    let mut slot = Slot::load(folder.path(), false, &[]).unwrap();
    assert!(slot.set("detail", 99.0));
    assert_eq!(slot.settings()[0].value, 10.0);
    assert!(!slot.set("detail", f64::NAN) && !slot.set("other", 1.0));
}
