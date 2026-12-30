# Add-on programs, the window, network and graphics card

We checked that add-on programs (plugins) can extend the program, that its window is simple and can always stop the
machine, and that it works with no network and no graphics card. All checks passed on 2026-12-29, some of them with
only a small test add-on or made test data.

These are requirements of two stages of [the roadmap](../../ROADMAP.md): the full app (M3) and a different machine
(M4). Each requirement is written out in [the design](../DESIGN.md).

## Results

Each row is one requirement. The notes under the table give the details.

| What was checked | Result |
| --- | --- |
| A second family of motors can be added as a plugin | Pass |
| A running plugin can be replaced within 2 seconds | Pass, with a small plugin |
| One command makes a running plugin | Pass |
| A plugin that crashes or never ends cannot harm the program | Pass |
| A recorded session can be played again through any plugin version | Pass, with a made session |
| At most five clicks from start to a learned arm | Pass: 3 clicks |
| One main action on each screen | Pass |
| The Stop button and the space bar work on every screen | Pass |
| A second camera gives a better result | Pass |
| The program works with no network | Pass, run with the network off |
| The program works with no graphics card | Pass |
| The main program names no machine or machine type | Pass |

### Plugins

- **Second motor family.** The tests of the new motor code (driver) passed. The safety process, the only part that
  can move motors, refused the driver without your approval. With approval it started, moved and read the motor.
  Adding the driver changed only the plugin code, the safety tests and the architecture document.
- **Replacing a running plugin** took 11 ms while full-size pictures were replayed. The window controls and the
  state of the spot follower (tracker) were kept. The test plugin is small and written by hand. A large plugin takes
  longer to load.
- **One command.** `arm new-plugin` made all four kinds of plugin (exporter, explorer, tracker and driver). Each one
  built, passed its sample test and reported ready.
- **Bad plugins.** An endless loop was ended after 1.50 s. A crash, a wild memory access, endless self-calls and
  memory greed were ended after less than 1 ms. For plugins that run as separate programs, a crash, a hang and
  nonsense output were refused. A motor driver that hangs is not asked again. A plugin in the closed environment
  (sandbox) has no way to reach a motor. A plugin that runs as a separate program, and that you allow, has your
  rights on the computer. No test can limit that.
- **Replay.** Two exporters, an explorer and two trackers replayed one session, and a failing version was named
  together with the call that failed. The test writes the session itself. It was not recorded from a real run.

### Window

- **Clicks.** The three clicks are "The area is clear", "Continue" and "Learn this machine". The test runs the real
  window page. The test plays the part of the program behind it and leaves out the 3D view.
- **One main action.** 5 screens in 8 situations each show at most one main button. The Drive screen shows no
  control until you open the line "Buttons and sliders". The keys Tab and Enter work on that line.
- **Stop.** On all those screens, the button and the space bar send a stop, also when a tab has focus. In a text
  field the space bar writes a space, by design.

### Network and computer

- **No network.** On Linux, with only the computer's internal connection on, a normal user could not reach an outside
  address. The window page loaded, pictures arrived, the commands to start and stop learning were accepted, and
  learning reached 7% after 90 s on a busy server. The program made no call to any address outside the computer.
  Learning was not run to its end.
- **No graphics card.** See [the page about graphics cards](p3-no-graphics-card.md).
- **No machine names.** A test searches the main program for a list of known machine names. It cannot find a type
  that is described without a name.

## Second camera: tip position error

A second webcam made the largest error smaller in all 5 comparisons, and the typical error smaller in 4 of them.

The error is the distance between where the program says the tip of the arm is and where it is. It is given as a
share of the arm's length when stretched out. Each row is one comparison: the same arm, camera position and random
webcam faults, with one and with two webcams. The median error is the typical one: half of the errors are smaller.

| Arm | Median error, one webcam | Median error, two webcams | Largest error, one webcam | Largest error, two webcams |
|---|---|---|---|---|
| SO-101 | 0.31% | 0.15% | 0.52% | 0.30% |
| SO-101 | 0.25% | 0.14% | 0.41% | 0.24% |
| SO-101 | 0.19% | 0.15% | 0.29% | 0.25% |
| CR10 | 0.75% | 0.76% | 1.54% | 1.40% |
| CR10 | 1.23% | 1.05% | 1.99% | 1.73% |

The program handles the second camera the same way as the first.

A picture with more pixels did not help on the one arm that was measured (SO-101). The width of the picture and the
errors were as follows. With the 640-pixel width, one joint fewer was learned.

| Picture width (pixels) | Median error | Largest error |
|---|---|---|
| 640 | 0.16% | 0.31% |
| 1280 | 0.19% | 0.29% |
| 1920 | 0.29% | 0.50% |

The reason: the tracker finds each spot on a small picture of 512 x 384 pixels and only refines it at full size.

## Totals and conditions

All tests except the long learning tests: 303 passed, 0 failed, 5 skipped. The Rust code checker and the format
check reported nothing. The window tests: 86 passed. The Rust checks ran on Linux (cargo 1.101) and the window
checks on macOS. The Rust checks were not run on macOS or Windows.

## Reproduce

| Check | Command |
|---|---|
| Second motor family | `cargo test -p plugins --test count_servo` and `cargo test -p safety --test driver` |
| Replacing a plugin | `cargo test -p plugins --test wasm swap -- --nocapture` |
| One command | `cargo test -p cli --test new_plugin` |
| Bad plugins | `cargo test -p plugins --test wasm contained -- --nocapture`, `--test process contained`, `--test driver hangs` |
| Replay | `cargo test -p plugins --test replay` |
| Clicks, main action, Stop | `cd ui && npm test` (`src/acceptance.test.ts`) |
| Second camera | `scene_trial` with and without `SECOND=60` |
| No network | `sudo unshare -n`, then `strace -f -e trace=connect,sendto,sendmsg,sendmmsg` and `ss`; `cargo test -p workbench --test boundaries` |
| No graphics card, no machine names | `cargo test -p workbench --test boundaries` |
| Totals | `cargo test --workspace --exclude learner`, `cargo clippy --workspace --all-targets -- -D warnings`, `cargo fmt --all -- --check`, `cd ui && npm test` |

Commits: `62ade20` for the totals, the one-main-action check and the merged code; `2b4a58a` for the five plugin
checks; `e8fd074` for the no-network check, with the Drive controls folded away. The commit that added the second
motor driver is `3db978b`.
