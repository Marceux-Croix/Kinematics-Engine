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

pub const NEEDS: [(&str, &str); 3] = [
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
