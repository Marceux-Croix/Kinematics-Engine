//! What the file `plugin.toml` may say.

use plugins::{Kind, Manifest};

const GOOD: &str = r#"
name = "my-tracker"
version = "0.1.0"
type = "tracker"
api = "1"
run = "wasm"
file = "tracker.wasm"
permissions = ["frames"]

[controls.sensitivity]
kind = "slider"
min = 0
max = 1
default = 0.5
"#;

#[test]
fn the_example_of_the_design_is_read() {
    let manifest = Manifest::parse(GOOD).unwrap();
    assert_eq!(manifest.kind, Kind::Tracker);
    assert_eq!(manifest.defaults()[0].value, 0.5);
}

#[test]
fn mistakes_are_named() {
    for (from, to, words) in [
        ("api = \"1\"", "api = \"2\"", "interface version 2"),
        ("[\"frames\"]", "[]", "permission"),
        ("my-tracker", "../x", "letters"),
        ("tracker.wasm", "../tracker.wasm", "own folder"),
        ("tracker.wasm", "/bin/sh", "own folder"),
        ("default = 0.5", "default = 5", "impossible limits"),
        ("version =", "verzion =", "mistake"),
    ] {
        let text = GOOD.replace(from, to);
        let error = Manifest::parse(&text).unwrap_err().to_string();
        assert!(error.contains(words), "{to}: {error}");
    }
}
