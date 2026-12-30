# Plugin interface, version 1

A plugin is an add-on that gives the program a new ability, such as a new file format or a new family of motors. This page is for people who write plugins: it says what stays the same, so that a plugin you write today keeps working.

The **interface** is the set of agreed messages and files through which the program and a plugin talk. Version 1 is stable: a plugin made for it works with every later version of the program that offers version 1. It has three parts, one per row. To start a plugin from a template, see [the command line page](guide/command-line.md#write-a-plugin).

| Part | Where it is defined |
| --- | --- |
| The manifest, `plugin.toml`, a small file that describes a plugin | `crates/plugins/src/manifest.rs`; every key (setting) is in `crates/plugins/tests/v1/manifest.toml` |
| WebAssembly plugins, which run in a sandbox, cut off from the rest of the computer | `crates/plugins/wit/plugin.wit`, package `kinematics:plugin@1.0.0` |
| Program plugins, which are separate programs that exchange JSON lines (one message of text on each line) | Every call and answer is in `crates/plugins/tests/v1/*.jsonl` |

## What never changes in version 1

These points stay as they are, so that an existing plugin keeps loading and working.

- `plugin.wit`, the file that defines what a WebAssembly plugin offers. No type, function or world (the set of functions that one kind of plugin has) in it changes. Nothing is added to one of its worlds, because a plugin that already exists would no longer load.
- The calls and answers of program plugins: their names, their fields, and the meaning and unit of each field.
- How pictures reach a program plugin. The last word on its start command names a file that the program and the plugin both read from memory. A picture is `width`, `height` and `offset` in that file, one byte for each pixel, row by row from the top.
- The keys of the manifest, and what each permission gives.
- The rules: a driver (a plugin that talks to motors) needs your approval, a program plugin needs permission to run, and an answer that makes no sense or comes too late is refused.

## What may be added without a new version

These changes do not break an existing plugin.

- A new plugin type, as a new interface and world in a new `.wit` file.
- A new field in a call to a program plugin, when a plugin that ignores it still does the right thing. A program plugin must ignore fields that it does not know. The program adds no new call for an existing type, and never requires a new field or form in an answer.
- A new optional key or permission in the manifest.

Everything else needs version 2.

## Older and newer

This says what happens when the plugin and the program are not the same age. Each row is one case.

| Plugin | Program | What happens |
| --- | --- | --- |
| Version 1 | Any that offers version 1 | It works. |
| Version 2 (`api = "2"`) | Version 1 only | Refused: "it needs interface version 2; this program has version 1". |
| Version 1 with a new optional manifest key | An older program that does not know the key | Refused: the manifest "has a mistake", and the message names the key. |
| A new plugin type | An older program | Refused: the manifest names a type that the program does not know. |

## How this is checked

An automatic test proves that old plugins still work. The test `crates/plugins/tests/stable_v1.rs` fails when the frozen files and the program no longer agree. It compares `plugin.wit` with its frozen copy, reads every recorded call and answer, runs the four WebAssembly plugins that were built when version 1 was declared, and talks to a program plugin that knows only the recorded conversations. Do not edit the files in `tests/v1` to make a test pass.
