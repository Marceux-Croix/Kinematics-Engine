//! A plugin that runs as a program and reads pictures from shared memory.

use plugins::*;
use std::{fs, time::Instant};
use tempfile::TempDir;

/// Puts the example program into a plugin folder.
fn plugin(habit: &str) -> TempDir {
    let folder = tempfile::tempdir().unwrap();
    let test = std::env::current_exe().unwrap();
    let name = format!("brightest{}", std::env::consts::EXE_SUFFIX);
    // Where the test lies below the build folder differs between cargo's versions.
    let mut built = test
        .ancestors()
        .map(|folder| folder.join("examples").join(&name));
    let program = built.find(|program| program.exists()).unwrap();
    fs::copy(program, folder.path().join(&name)).unwrap();
    let manifest = format!(
        "name = \"brightest\"\nversion = \"1\"\ntype = \"tracker\"\napi = \"1\"\n\
         run = \"process\"\nfile = \"{name}\"\narguments = [\"{habit}\"]\npermissions = [\"frames\"]\n"
    );
    fs::write(folder.path().join("plugin.toml"), manifest).unwrap();
    folder
}

fn picture(bright: usize) -> Picture {
    let mut pixels = vec![9; 1280 * 720];
    pixels[bright] = 200;
    Picture {
        width: 1280,
        height: 720,
        pixels,
    }
}

fn start() -> Call {
    Call::Start {
        first: picture(5),
        moving: vec![picture(6), picture(7)],
        settings: vec![],
    }
}

#[test]
fn pictures_arrive_through_shared_memory() {
    let folder = plugin("good");
    let mut slot = Slot::load(folder.path(), true, &[]).unwrap();
    let first = slot.call(&start()).unwrap();
    assert_eq!(first, Answer::Points(vec![Place { x: 5.5, y: 0.5 }]));
    let begun = Instant::now();
    for bright in [1280 * 3 + 40, 1280 * 700 + 2] {
        let now = picture(bright);
        let seen = slot.call(&Call::Next { now }).unwrap();
        let place = Place {
            x: (bright % 1280) as f64 + 0.5,
            y: (bright / 1280) as f64 + 0.5,
        };
        assert_eq!(seen, Answer::Seen(vec![Some(place)]));
    }
    println!("two pictures took {:?}", begun.elapsed());
}

/// Only Linux refuses to start a program that is open for writing.
#[cfg(target_os = "linux")]
#[test]
fn a_program_that_is_still_being_copied_starts_a_moment_later() {
    let folder = plugin("good");
    let program = folder.path().join("brightest");
    let open = fs::OpenOptions::new().append(true).open(program).unwrap();
    let copy = std::thread::spawn(move || {
        std::thread::sleep(std::time::Duration::from_millis(150));
        drop(open);
    });
    let mut slot = Slot::load(folder.path(), true, &[]).unwrap();
    assert!(slot.call(&start()).is_ok());
    copy.join().unwrap();
}

#[test]
fn a_program_needs_the_permission_of_the_user() {
    let folder = plugin("good");
    let refused = Slot::load(folder.path(), false, &[]);
    assert!(matches!(refused, Err(Fault::NotAllowed)));
}

#[test]
fn bad_programs_are_contained() {
    for habit in ["crash", "hang", "babble"] {
        let folder = plugin(habit);
        let mut slot = Slot::load(folder.path(), true, &[]).unwrap();
        slot.call(&start()).unwrap();
        let begun = Instant::now();
        let fault = slot.call(&Call::Next { now: picture(3) }).unwrap_err();
        println!("{habit}: {fault}");
        assert!(begun.elapsed().as_secs_f64() < 2.0);
        // It stays harmless afterward.
        assert!(slot.call(&Call::Next { now: picture(3) }).is_err());
    }
}

/// The call is far larger than the pipe to the program.
#[test]
fn a_program_that_does_not_read_is_given_up_in_time() {
    let folder = plugin("deaf");
    let mut slot = Slot::load(folder.path(), true, &[]).unwrap();
    let call = Call::Start {
        first: picture(5),
        moving: vec![],
        settings: vec![Setting {
            name: "x".repeat(4 << 20),
            value: 0.0,
        }],
    };
    let begun = Instant::now();
    let fault = slot.call(&call).unwrap_err();
    assert!(matches!(fault, Fault::Slow), "{fault}");
    assert!(begun.elapsed().as_secs_f64() < 5.0);
}
