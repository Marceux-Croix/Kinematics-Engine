# Contributing

You can help with code, tests, documentation or a report of what did not work. The most useful report now is from a **real webcam or a
real motor**, because the program was tested with simulated ones only.

## Report a problem

Open an [issue](https://github.com/Marceux-Croix/Kinematics-Engine/issues) and write:

- what you did, what you expected, and what happened, with the words of the message;
- your system (macOS, Windows or Linux), and how you started the program;
- the webcam or the motors, if you used real ones.

Please ask before you start on something large, so that your work fits the [plan](ROADMAP.md).

## Set up

[Get started](docs/guide/get-started.md) says what to install and how to build. The tests also need the
[optional library](docs/guide/get-started.md#the-optional-library): without it, one test fails.

## Where things are

| Folder | Contents |
|---|---|
| `crates/` | The program, in Rust. [Architecture](ARCHITECTURE.md#crates) says what each crate does |
| `ui/` | The window, in TypeScript |
| `models/` | The neural network that follows points |
| `docs/guide/` | How to use the program |
| `docs/methods/` | How each method works, with its formulas and limits |
| `docs/trials/`, `docs/evidence/` | The tests and their results |
| `docs/decisions/` | Important decisions and the reasons |
| `scripts/`, `docs/images/src/` | Tools that make the charts and the drawings |

To add a new motor family, a file format or a tracker, you do not have to change the program. Write a
[plugin](docs/guide/command-line.md#write-a-plugin).

## Check your change

```bash
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
(cd ui && npm test && npm run build)
```

- All Rust tests together take more than an hour, because many of them learn a simulated machine. While you work, test one crate, for example
  `cargo test -p estimator`.
- The test build needs about 12 GB of disk space.
- Some tests work in real time. They can fail when the computer does much other work. Run such a test again alone.
- `cargo test -p safety` alone needs an example program first: `cargo build -p plugins --examples`.
- No test opens a real webcam or a real motor. The webcam test that does so runs only when you ask for it
  ([how](docs/guide/machines-and-cameras.md#real-webcams)).

## Rules

The [project rules](docs/STANDING_RULES.md) hold for every change. In short:

1. **Free licenses only.** Each library, model and data file needs a license such as MIT, BSD or Apache 2.0.
2. **Any machine, any system.** The core of the program names no robot, no motor maker and no operating system. A test checks this.
3. **Simulation first.** Every feature works and is tested without hardware.
4. **No machine types.** The program never asks what kind of machine it sees.

Also:

- **Only the safety process reaches the motors.** A test checks this too.
- **The program must say when it is not sure.** A wrong answer that looks right is worse than no answer.
- **Each file has one job**, and each new behavior has a test.
- **Documentation changes with the code.** Write short sentences, and explain a term where it first appears.
- **Do not change the limits of a test to make it pass.** A failed test is reported as failed.

## Send a change

1. Fork the repository and make a branch.
2. Make one change for each pull request. Say what it does, why, and how you tested it.
3. Commit messages begin with the kind of change: `feat:`, `fix:`, `docs:` or `test:`.

Your contribution comes under the [MIT license](LICENSE) of the project.
