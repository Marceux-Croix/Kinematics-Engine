//! Loads the plugin as the program does and sends it the calls of the sample data.

use plugins::{Answer, Call, Slot};
use serde_json::Value;
use std::{env::consts::EXE_SUFFIX, fs};

#[test]
fn the_plugin_answers_the_sample_calls() {
    let folder = tempfile::tempdir().unwrap();
    let built = env!("CARGO_BIN_EXE_{{name}}");
    fs::copy(built, folder.path().join(format!("program{EXE_SUFFIX}"))).unwrap();
    fs::write(
        folder.path().join("plugin.toml"),
        include_str!("../plugin.toml"),
    )
    .unwrap();
    let mut plugin = Slot::load(folder.path(), true, &[]).unwrap();
    let steps: Vec<Value> = serde_json::from_str(include_str!("../sample/calls.json")).unwrap();
    assert!(!steps.is_empty());
    for step in steps {
        let call: Call = serde_json::from_value(step["call"].clone()).unwrap();
        let answer: Answer = serde_json::from_value(step["answer"].clone()).unwrap();
        assert_eq!(plugin.call(&call).unwrap(), answer, "{call:?}");
    }
}
