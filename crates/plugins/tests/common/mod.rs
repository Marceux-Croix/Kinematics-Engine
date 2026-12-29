//! Makes small plugins for the tests, written by hand in WebAssembly text.
#![allow(dead_code)]

use std::{fs, path::Path};
use tempfile::TempDir;
use wit_component::{ComponentEncoder, StringEncoding, embed_component_metadata};
use wit_parser::Resolve;

/// Memory that only grows, which is enough for a short test.
const MEMORY: &str = r#"
  (memory (export "memory") 4)
  (global $free (mut i32) (i32.const 65536))
  (func (export "cabi_realloc") (param i32 i32 i32 i32) (result i32)
    (local $at i32)
    (local.set $at (i32.and (i32.add (global.get $free) (i32.const 15)) (i32.const -16)))
    (global.set $free (i32.add (local.get $at) (local.get 3)))
    (block $fits
      (loop $grow
        (br_if $fits (i32.le_u (global.get $free) (i32.mul (memory.size) (i32.const 65536))))
        (drop (memory.grow (i32.const 16)))
        (br $grow)))
    (local.get $at))
"#;

pub fn component(world: &str, functions: &str) -> Vec<u8> {
    let mut module = wat::parse_str(format!("(module {MEMORY} {functions})")).unwrap();
    let mut resolve = Resolve::default();
    let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("wit");
    let (package, _) = resolve.push_path(folder).unwrap();
    let world = resolve.select_world(&[package], Some(world)).unwrap();
    embed_component_metadata(&mut module, &resolve, world, StringEncoding::UTF8, false).unwrap();
    let mut encoder = ComponentEncoder::default();
    let encoder = encoder.module(&module).unwrap();
    encoder.encode().unwrap()
}

/// An exporter that writes the file "arm.txt" with a fixed text.
pub fn exporter(text: &str) -> Vec<u8> {
    let length = text.len();
    exporter_that(&format!(
        r#"(i32.store8 (i32.const 0) (i32.const 0))
        (i32.store (i32.const 4) (i32.const 100)) (i32.store (i32.const 8) (i32.const 7))
        (i32.store (i32.const 12) (i32.const 200)) (i32.store (i32.const 16) (i32.const {length}))
        (i32.const 0)) (data (i32.const 100) "arm.txt") (data (i32.const 200) "{text}""#
    ))
}

pub fn exporter_that(body: &str) -> Vec<u8> {
    let name = "kinematics:plugin/exporter@1.0.0#save";
    let function =
        format!(r#"(func (export "{name}") (param i32 i32 i32 i32) (result i32) {body})"#);
    component("exporter-plugin", &function)
}

/// An explorer that asks for the start pose again.
pub fn explorer() -> Vec<u8> {
    let name = "kinematics:plugin/explorer@1.0.0#next";
    component(
        "explorer-plugin",
        &format!(
            r#"(func (export "{name}") (param $poses i32) (param i32 f64 i32 i32) (result i32)
            (i32.store8 (i32.const 0) (i32.const 1))
            (i32.store (i32.const 4) (i32.load (local.get $poses)))
            (i32.store (i32.const 8) (i32.load offset=4 (local.get $poses)))
            (i32.const 0))"#
        ),
    )
}

/// A tracker with one point, which moves right by `step` with each picture. `next`
/// can hold extra code.
pub fn tracker(step: f64, extra: &str) -> Vec<u8> {
    let name = |function: &str| format!("kinematics:plugin/tracker@1.0.0#{function}");
    component(
        "tracker-plugin",
        &format!(
            r#"(global $x (mut f64) (f64.const 10)) (global $calls (mut i32) (i32.const 0))
            (func (export "{start}") (param i32 i32 i32 i32 i32 i32 i32 i32) (result i32)
              (global.set $x (f64.const 10))
              (f64.store (i32.const 16) (f64.const 10)) (f64.store (i32.const 24) (f64.const 20))
              (i32.store (i32.const 0) (i32.const 16)) (i32.store (i32.const 4) (i32.const 1))
              (i32.const 0))
            (func (export "{next}") (param i32 i32 i32 i32) (result i32)
              (global.set $calls (i32.add (global.get $calls) (i32.const 1)))
              {extra}
              (global.set $x (f64.add (global.get $x) (f64.const {step})))
              (i32.store8 (i32.const 32) (i32.const 1))
              (f64.store (i32.const 40) (global.get $x)) (f64.store (i32.const 48) (f64.const 20))
              (i32.store (i32.const 0) (i32.const 32)) (i32.store (i32.const 4) (i32.const 1))
              (i32.const 0))
            (func (export "{restart}") (global.set $x (f64.const 10)))"#,
            start = name("start"),
            next = name("next"),
            restart = name("restart"),
        ),
    )
}

pub const NEEDS: [(&str, &str); 4] = [
    ("driver", "devices"),
    ("exporter", "model"),
    ("explorer", "motors"),
    ("tracker", "frames"),
];

pub fn folder() -> TempDir {
    tempfile::tempdir().unwrap()
}

/// Writes a plugin into a folder, over whatever version is there.
pub fn write(folder: &Path, kind: &str, version: &str, code: &[u8]) {
    let permission = NEEDS.iter().find(|(name, _)| *name == kind).unwrap().1;
    let manifest = format!(
        "name = \"test-{kind}\"\nversion = \"{version}\"\ntype = \"{kind}\"\napi = \"1\"\n\
         run = \"wasm\"\nfile = \"plugin.wasm\"\npermissions = [\"{permission}\"]\n\
         [controls.detail]\nkind = \"slider\"\nmin = 0\nmax = 10\ndefault = 5\n"
    );
    fs::write(folder.join("plugin.toml"), manifest).unwrap();
    fs::write(folder.join("plugin.wasm"), code).unwrap();
}

/// A driver with no motor, one heater and one thermometer that always shows 25.
/// Setting an output does nothing.
pub fn driver() -> Vec<u8> {
    driver_that("")
}

/// The same driver, with extra code before it sets an output.
pub fn driver_that(on_output: &str) -> Vec<u8> {
    let export = |function: &str| format!("kinematics:plugin/driver@1.0.0#{function}");
    let text = |at: u32, start: u32, length: u32| {
        format!(
            "(i32.store (i32.const {at}) (i32.const {start})) \
             (i32.store (i32.const {}) (i32.const {length}))",
            at + 4
        )
    };
    let number = |at: u32, value: f64| format!("(f64.store (i32.const {at}) (f64.const {value}))");
    // The inventory lies at 0, the output at 64 and the input at 128.
    let inventory = [
        text(0, 0, 0),
        text(8, 64, 1),
        text(16, 128, 1),
        text(64, 300, 1),
        text(72, 301, 4),
        text(80, 305, 8),
        number(88, 0.0),
        number(96, 1.0),
        number(104, 0.0),
        number(112, 10.0),
        number(120, 0.0),
        text(128, 313, 1),
        text(136, 314, 11),
        text(144, 325, 7),
        number(152, -10.0),
        number(160, 60.0),
        number(168, 10.0),
        number(176, 0.0),
    ]
    .concat();
    let done = "(i32.store8 (i32.const 200) (i32.const 0)) (i32.const 200)";
    // A failed call with an empty reason.
    let failed = "(i32.store8 (i32.const 208) (i32.const 1)) (i32.const 208)";
    component(
        "driver-plugin",
        &format!(
            r#"(data (i32.const 300) "hheatfractionttemperaturecelsius")
            (global $time (mut f64) (f64.const 0))
            (func (export "{scan}") (result i32) {inventory} (i32.const 0))
            (func (export "{motor}") (param i32 i32) (result i32) {failed})
            (func (export "{goal}") (param i32 i32 f64) (result i32) {done})
            (func (export "{caps}") (param i32 i32 f64 f64) (result i32) {done})
            (func (export "{torque}") (param i32 i32 i32) (result i32) {done})
            (func (export "{output}") (param i32 i32 f64) (result i32) {on_output} {done})
            (func (export "{input}") (param i32 i32) (result i32)
              (global.set $time (f64.add (global.get $time) (f64.const 1)))
              (i32.store8 (i32.const 224) (i32.const 0))
              (f64.store (i32.const 232) (global.get $time))
              (i32.store8 (i32.const 240) (i32.const 1))
              (f64.store (i32.const 248) (f64.const 25))
              (i32.const 224))"#,
            scan = export("scan"),
            motor = export("read-motor"),
            goal = export("set-goal"),
            caps = export("set-caps"),
            torque = export("set-torque"),
            output = export("set-output"),
            input = export("read-input"),
        ),
    )
}
