# Windows check (2026-12-31)

The program builds on Windows with free tools, and all its tests pass there. It also learned a simulated robot arm with the
neural network that follows spots, without an extra Microsoft library. The checks ran on Windows Server 2025 computers.
Earlier checks found faults, which are corrected.

No real webcam and no real motor was tried on Windows.

## First check

Each row is one thing that was tried.

| What was tested | Result |
| --- | --- |
| All tests except the long learning tests | All pass |
| The program starts and shows its window; the safety process ends when the program is forced to close | Yes |
| Learning the simulated SO-101 arm from one simulated cheap webcam at a recommended camera position (test run 13) | All 6 joints learned, none wrong, tip position off by 0.22% of the arm's length, 494 s |
| Six learning tests that start from pictures (`from_pictures`) | All pass |
| The test of spot following (`tracker`) | Fails: 37 of 344 followed spots are wrong; the limit is 1 of 12 |
| Learning after the camera is bumped (`bumped_camera`) | Fails |

The spot following test also fails on Linux, with the same count for each motor. The fault is in the program's code,
not in Windows.

## Second check (the program as of the evening of 2026-12-29)

| What was tested | Result |
| --- | --- |
| Tests that need neither the Rust compiler nor the neural network | All pass. They include the bumped camera, learning from pictures, add-ons, motor drivers and the program with its window |
| One command builds an add-on (`new_plugin`) | Not checked: it needs the Rust compiler |
| The program starts and shows its window; the safety process ends when the program is forced to close | Yes |
| Learning with the simple spot follower, SO-101, one cheap webcam, a recommended camera position, test run 13 | All 6 joints learned, none wrong, tip position off by 0.28% of the arm's length |
| The neural network spot follower: the video clip tests, one spot following test, and learning with it | **Not checked.** Its library (ONNX Runtime) needs the Microsoft Visual C++ Redistributable, version 14.40 or later, and this computer did not have it |

The script `scripts/get-runtime.ps1` now warns when that library is missing or too old. The program then uses its
simple spot follower and shows a message.

The window tests in the second check ask the build tool where the safety process is, so a stand-in gave its location.

## Third check (the program as of 2026-12-30)

This time the computer had the Microsoft Visual C++ Redistributable, version 14.44.

| What was tested | Result |
| --- | --- |
| The library of the neural network starts | Yes |
| Following points in three simulated video clips (white arm, black arm, full desk) with the neural network | Pass. 98 to 99.6% of the followed points stay on the right part |
| The two point following tests (`tracker`) | Pass |
| Learning the simulated SO-101 arm with the neural network, two webcams of 1920 x 1080 pixels, a recommended camera position, test run 13 | All 6 joints learned, none wrong, largest tip error 0.19% of the arm's length |
| Learning from pictures (6 tests), after the camera is bumped (4 tests), the limit search and the second look | All pass |
| A saved model file gives back exactly the same numbers | Failed: the last digit of a number could change. Corrected since then |

The tests that start a second program could not judge anything, because the test package did not hold those programs.

## Fourth check (the program as of 2026-12-31)

First everything ran without the Microsoft Visual C++ Redistributable. The program then calculates the neural network with
its own built-in engine instead of the library ONNX Runtime.

| What was tested | Result |
| --- | --- |
| All tests of all parts (98 test programs) | 858 passed, 28 failed, 12 are not run by default |
| Learning the simulated SO-101 arm with the neural network and no Microsoft library: two webcams of 1920 x 1080 pixels, a recommended camera position, test run 13 | All 6 joints learned, none wrong, largest tip error 0.19% of the arm's length, 23 minutes |

Why 28 tests failed, and what the repeats showed:

| Failed tests | Cause | Repeated |
| --- | --- | --- |
| 26 tests of the window's program | A helper file was missing in the test package. It tells the tests where the safety process is | All 86 tests pass |
| 1 test that compares the two engines of the neural network | It needs the Microsoft library | With the library, all 7 tests pass |
| 1 test in which one command builds an add-on (`new_plugin`) | It needs the Rust compiler | Not repeated |

## Fifth check: built on Windows itself (2026-12-31)

The four checks before used programs that were built on Linux. This time a fresh Windows computer got the source code from
GitHub, the Rust compiler and a C compiler, and built everything itself.

| What was tested | Result |
| --- | --- |
| Building the whole program | Works, in 5.5 minutes on 16 processors |
| All tests except those of the learning and the calculation, which passed in the fourth check | 637 passed. One of them, the comparison of the two engines of the neural network, first failed, and passed after the Microsoft library was installed |
| One command builds an add-on (`new_plugin`), for all four kinds of add-ons | Pass. This test had never run on Windows before |

### Build it on Windows

1. Install Rust from <https://rustup.rs> with the host `x86_64-pc-windows-gnu`. It needs no Microsoft build tools.
2. Install [MSYS2](https://www.msys2.org) and in it the package `mingw-w64-x86_64-gcc`. One library of the program has a
   few parts in C. Put the folder `C:\msys64\mingw64\bin` into the `PATH`.
3. Optional: `scripts\get-runtime.ps1` fetches the faster library for the neural network. It needs the Microsoft Visual
   C++ Redistributable.
4. `cargo build --workspace`

## Conditions

- The last changes of 2026-12-31 came after the fifth check: the lens that is held longer, the check of two joints that both moved, and the
  start check for steppers. They were tested on macOS and Linux only. They use no feature of the operating system.
- The test computer: 8 processors (AMD EPYC), 16 in the fourth and the fifth check, no graphics card. Except in the fifth check, no Rust, no compiler and no camera installed.
- In the first four checks, the programs were built on Linux (`x86_64-pc-windows-gnu`) and copied to it with the test data.
- In the second check, the last build step on Ubuntu 24.04 (the linker) made programs that ended at once, until it
  was told to load them at a fixed address. A build on Windows itself does not use that linker.

## Reproduce

Build on Linux for `x86_64-pc-windows-gnu`, copy the programs and test data to a Windows computer, and run them. For
the second check, add the linker option `-Wl,--disable-dynamicbase`.
