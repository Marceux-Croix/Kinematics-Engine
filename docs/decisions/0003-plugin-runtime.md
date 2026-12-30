# Decision 0003: Plugins are pure functions, in a sandbox by default

**Status:** Accepted (2026-12-28)
**Related:** the full app milestone (M3); requirements for add-ons (E2, E4, E5); `crates/plugins`

---

## Decision

A plugin is an add-on to the program. By default it runs in a sandbox, cut off from the rest of the computer, and
only turns its input into an answer. It cannot move a motor.

- `crates/plugins/wit/plugin.wit` defines the interfaces. Version 1 has three types: exporter (saves
  results), explorer (chooses moves) and tracker (follows points in pictures).
- A plugin gets its input as arguments and returns an answer. It imports nothing, not even WASI
  (the standard way for WebAssembly code to reach files and the system). A plugin that asks for an
  import does not load.
- WebAssembly plugins run in Wasmtime, with a limit of 1.5 seconds for each answer and 512 MB of
  memory.
- A plugin can also be a separate program. It exchanges JSON lines (one message of text on each
  line), and pictures lie in a file that both sides map into memory. It has all your rights on the
  computer, so it runs only when you name it with `--allow-program`.
- A new version of a plugin first answers recorded calls, then reaches the state of the running
  one, and then takes over. The old one stays ready and answers when the new one fails.

## Context

The design asks for nine plugin types, a sandbox by default, helper programs for heavy work,
replacement of a running plugin in at most 2 seconds and replay of any session.

## Options considered

- **All nine types now.** Rejected: an interface is a promise. Motor drivers come with the second
  arm (the different-machine milestone, M4), scenes of objects with object handling (M8), and nothing needs the others yet.
- **WASI access for plugins.** Rejected: no type needs files, a clock or a network.
- **Shared libraries (plugin code loaded into the program itself).** Rejected: a crash would take
  the program with it.

## Consequences

- A bad plugin can only fail to answer. It cannot reach a motor.
- Replay needs no arm, because each call holds all its input.
- A tracker plugin works with one camera only for now.

Revisit when a plugin type needs data that is too large to pass as an argument.
