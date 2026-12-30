# Which spot follower to use

The program follows spots on a machine from picture to picture. A neural network called LocoTrack was chosen over the
program's simple method: it followed 89% of visible spots correctly against 64%, but also reported more wrong ones
(9.6% against 6.0%) (2026-12-29).

The part that follows spots is called a **tracker**. The choice is recorded in
[decision 0010](../decisions/0010-locotrack-follows-the-points.md).

## What came out

- LocoTrack reports more spots that are in fact hidden behind something (29% against 11%). With a stricter setting
  that falls to 7%, the wrong share is 6.4%, and 82% of visible spots are followed correctly.
- It costs about 67 seconds more for each learning run and 1.2 GB of memory.
- AllTracker, another neural network, was 4 to 6 times slower than LocoTrack and less accurate.
- A smaller version of LocoTrack saves less than 0.05 seconds for each picture and is not better.

## How to read the tables

- **Right** is the share of visible spots that the tracker reports within 5 pixels of their true place.
- **Wrong** is the share of reported spots that are 5 pixels or more off, or hidden.
- **Hidden but reported** is the share of hidden spots that the tracker reports anyway.
- **Median error** is the typical pixel error of reported visible spots: half of the errors are smaller.
- **Input size** is the picture size the network works on, height by width.
- **Strict** LocoTrack counts a spot as seen only when its own confidence is above 0.9, not 0.5. The value 0.9 was
  chosen after the first results, on the same data.

## Arm that moves and stops, all spots

This is how the program works: move, stop, take pictures. There were 6 sets of pictures with 984 spots. Each row is
one tracker and input size.

| Tracker and input size | Right | Wrong | Hidden but reported | Median error (pixels) | Seconds per picture | Peak memory (GB) |
| --- | --- | --- | --- | --- | --- | --- |
| Simple tracker | 64% | 6.0% | 11% | 0.64 | 0.14 | 0.06 |
| LocoTrack 384x512 | 89% | 9.6% | 29% | 0.95 | 0.46 | 1.2 |
| LocoTrack 384x512, strict | 82% | 6.4% | 7% | 0.81 | 0.46 | 1.2 |
| LocoTrack small 384x512 | 89% | 10.0% | 31% | 0.95 | 0.42 | 1.2 |
| LocoTrack 256x256 | 85% | 15.2% | 52% | 1.32 | 0.18 | 0.71 |
| LocoTrack small 256x256 | 84% | 16.1% | 60% | 1.32 | 0.16 | 0.69 |
| AllTracker tiny 384x512 | 83% | 17.1% | 46% | 1.52 | 1.78 | 2.4 |
| AllTracker full 384x512 (4 sets only) | 85% | 14.3% | 42% | 1.32 | 2.76 | 2.5 |

On the 4 sets that the full AllTracker ran, the simple tracker was right for 68% (median error 0.65 pixels),
LocoTrack 384x512 for 89% (0.90) and AllTracker for 85% (1.32).

## The end of the arm

The last two parts of the arm (the two-finger hand and its moving finger) are the hardest to learn. There were 522
spots on them.

| Tracker and input size | Right | Wrong | Median error (pixels) |
| --- | --- | --- | --- |
| Simple tracker | 59% | 6.2% | 0.88 |
| LocoTrack 384x512 | 91% | 9.3% | 1.27 |
| LocoTrack 384x512, strict | 82% | 6.0% | 1.14 |
| LocoTrack 256x256 | 85% | 16.2% | 1.79 |
| AllTracker tiny 384x512 | 80% | 21.6% | 2.23 |

## Arm in continuous motion

Both do much worse on video of the arm in motion. There were 3 clips with 563 spots.

| Tracker and input size | Right | Wrong | Median error (pixels) | Seconds per picture | Peak memory (GB) |
| --- | --- | --- | --- | --- | --- |
| Simple tracker | 19% | 30% | 1.89 | 0.17 | 0.07 |
| LocoTrack 256x256 | 54% | 44% | 3.93 | 0.30 | 11.2 |

## Cost of one learning run

Each row is the time and memory that following spots alone would take for one run (230 pictures, 260 spots, one
camera).

| Tracker and input size | Time | Peak memory |
| --- | --- | --- |
| Simple tracker | 43 s | 0.06 GB |
| LocoTrack 384x512 | 110 s | 1.2 GB |
| LocoTrack 256x256 | 49 s | 0.71 GB |
| AllTracker tiny 384x512 | 411 s | 2.4 GB |
| AllTracker full 384x512 (measured with 213 spots or fewer) | about 630 s | 2.5 GB |

## The version that the program uses

LocoTrack was converted to ONNX (a standard file format for neural networks) and lost no accuracy, also on the gray
pictures that the program has. Each row is one model size and number precision (32 or 16 bits), on the 6 sets above.

| Model | Right | Right, end of the arm only | Wrong | Median error (pixels) |
| --- | --- | --- | --- | --- |
| Base, 32 bits | 90% | 91% | 9.1% | 0.90 |
| Base, 16 bits | 90% | 91% | 9.1% | 0.90 |
| Base, 16 bits, strict | 83% | 83% | 6.1% | 0.77 |
| Small, 32 bits | 89% | 90% | 9.6% | 0.91 |
| Small, 16 bits | 89% | 90% | 9.6% | 0.92 |

- With color pictures the base model was right for 89%.
- With 16 bits, single hard spots can differ by many pixels (about 1% of seen spots differ by more than 0.5 pixels on
  the hardest set).
- The converted 32-bit model matches the original program within 0.12 pixels.

The model is stored in two files. "Picture step" runs once for each picture, "spot step" on all pictures of one move.

| What | Small model | Base model |
| --- | --- | --- |
| Picture step file, 16 bits | 10.9 MB | 10.9 MB |
| Spot step file, 16 bits | 7.0 MB | 13.8 MB |
| Picture step file, 32 bits | 21.3 MB | 21.3 MB |
| Spot step file, 32 bits | 13.0 MB | 26.4 MB |
| Picture step, seconds per picture | 0.10 | 0.10 |
| Spot step, 6 pictures and 260 spots, seconds | 1.04 | 1.13 |
| Peak memory, 64 spots at a time | 1.2 GB | 1.3 GB |
| Peak memory, all spots at once | 2.1 GB | 2.1 GB |
| Peak memory, 64 at a time, memory reserve off | 1.0 GB | 1.0 GB |

A learning run of 230 pictures takes about 70 to 85 s of spot following (an estimate from the times above). Turning
the memory reserve off saves 0.2 GB; the one timed run was 15 to 25% slower.

## Test conditions

- Simulated pictures of the SO-101 arm and the CR10 arm with a gripper (`so101`, `cr10+gripper`), with cheap webcam
  faults, 1280 x 720. All trackers got the same files and the same starting spots.
- Move and stop: 6 sets (backgrounds plain, desk, shelf). Each motor moves both ways, 5 steps of 5 degrees. 360
  pictures.
- Clips: the 3 scenes of `clips.rs`, 450 pictures each, at 15 pictures per second.
- True position: the place on the arm under the starting spot, traced into each later picture. A spot is hidden when
  something nearer covers it, or it is out of the picture. Spots not on the arm do not count.
- Computer: 4 processors, 16 GB, no graphics card, one run at a time.
- LocoTrack processed each move and each clip as one video. AllTracker worked on 16 pictures at a time.
- Licenses checked: LocoTrack code and model Apache 2.0, AllTracker code and model MIT.

## Limits

- This test did not measure whether the program learns an arm better with these spots. Later runs in the program are in
  [the scene trial findings](scene-trial-findings.md#the-neural-network-tracker-in-the-program-2026-12-29).
- The first tables used color pictures. Gray pictures are covered in the ONNX section.
- LocoTrack got each move as a whole. The program then gave a tracker one picture at a time, so that had to change.
- Not measured: LocoTrack on pictures larger than 384x512, AllTracker larger than 384x512, AllTracker on the clips,
  the full AllTracker on 2 of the 6 sets, speed inside the program's own library.
- Simulated pictures only. The unstable focus of the simulated webcam moves spots by up to about 1 pixel, which the
  true positions do not include. This is the same for all trackers.

## Without a library from Microsoft (2026-12-30)

On Windows, ONNX Runtime (the library that runs the two model files) needs the Microsoft Visual C++ library. The
question was whether an engine written in Rust can run the same files. One can: **rten** finds the same points. It
takes about 1.2 times as long and about 0.3 GB more memory. ONNX Runtime stays the usual one. A program built with
the feature `neural/rten` uses rten.

All candidates have the MIT License or the Apache License 2.0 (ONNX Runtime: MIT). Each row is one candidate.

| Candidate | Result on the two files |
| --- | --- |
| rten 0.28 | Runs them after one change to the point file (below). Same points |
| tract 0.23 | Same points, but the point step takes about 11 times as long |
| candle-onnx 0.11 | Stops: it cannot do the kind of resizing that the files use. From its list of operations, it also lacks some others that they need |
| ONNX Runtime built into the program | The ready-made builds that the Rust crate `ort` offers for Windows are for the Microsoft compiler, not for the GNU one that was used here. Not tested |
| ONNX Runtime with the Microsoft library built in | ONNX Runtime has a build switch for this. It needs the Microsoft compiler. Not tested |
| ONNX Runtime through `ort-tract` or `ort-candle` | These use tract and candle, so the rows above hold |
| burn | It turns a model file into Rust code at build time. Not tested, because rten was good enough |
| wonnx | Needs a graphics card. Not tested |

### The change to the point file

The point step reads values between pixels, also next to the edge of a picture. There the file asked for the edge
value (`border`). rten can only take zero there (`zeros`). The file now first limits each place to the outermost
pixel centers, and then reads with `zeros`. This is the same calculation. ONNX Runtime gives the same places within
0.0001 pixels and the same scores, in the same time. Both engines read the changed file.
[`clamp_border.py`](../../models/locotrack/clamp_border.py) makes the change.

### Same points and same cost

Four sets of simulated pictures (two arms, four backgrounds), each with 8 pictures and 128 points. Places are in
pixels of a 1280 x 720 picture, compared with ONNX Runtime on the unchanged files. A point is "seen" here when its
score in ONNX Runtime is above 0.5.

| Difference to ONNX Runtime | rten | tract |
| --- | --- | --- |
| Largest place difference, seen points | 0.05 | 0.30 |
| Largest place difference, all points | 0.35 | 2.04 |
| Median place difference | below 0.001 | below 0.001 |
| Largest score difference | 0.0014 | 0.0029 |
| Points that changed between seen and not seen | 0 of 4096 | 0 of 4096 |

The times are from 4 cores of a busy 32-core server, one run after the other. The picture step ran in 4 copies and
the point step in 2, each copy on one core, as in the program.

| What was measured | ONNX Runtime | rten | tract |
| --- | --- | --- | --- |
| Picture step, one picture on one core | 1.86 s | 2.24 s | 2.06 s |
| Picture step, 4 copies, per picture | 0.47 s | 0.56 s | 0.52 s |
| Point step, 8 pictures and 64 points on one core | 2.35 s | 2.85 s | 25 s |
| Peak memory | 1.3 GB | 1.6 GB | 1.8 GB |

One trap: by default all copies of rten share one set of threads. With one thread in that set, the copies wait for
each other. In the program each copy has its own thread.

### One full learning run

The same learning run with each engine: the simulated SO-101 arm, plain background, two webcams with 1920 x 1080
pixels. Both ran at the same time, each on its own 4 cores of the busy server.

| What was measured | ONNX Runtime | rten |
| --- | --- | --- |
| Joints learned | 6 of 6 | 6 of 6 |
| Joints wrong by more than 5 degrees | 0 | 0 |
| Median axis error | 0.180 degrees | 0.179 degrees |
| Largest tip error, share of the reach | 0.14% | 0.14% |
| Following points | 538 s | 628 s |
| Whole run | 20 min 54 s | 22 min 6 s |
| Peak memory | 2.5 GB | 2.8 GB |

### Windows

The program and `scene_trial` were cross-built for `x86_64-pc-windows-gnu` with `neural/rten`. They import only
libraries that are part of Windows (`KERNEL32.dll`, `msvcrt.dll`, `ntdll.dll` and others). For comparison,
`onnxruntime.dll` 1.23.2 imports `MSVCP140.dll`, `MSVCP140_1.dll`, `VCRUNTIME140.dll` and `VCRUNTIME140_1.dll`, which
belong to the Microsoft Visual C++ library. The programs built with rten were not started on a Windows computer.

This holds for the GNU compiler. With the Microsoft compiler (`x86_64-pc-windows-msvc`), a Rust program itself uses
`VCRUNTIME140.dll` unless it is built with the setting `crt-static`. That build was not tested.

### Limits of this comparison

- Simulated pictures only, on one processor type (Intel or AMD with AVX2, without AVX-512).
- The server ran other work at the same time, so single times can be off by some percent or more.
- One learning run with each engine, on one arm.
- Not measured: macOS, ARM processors, Windows.

## Reproduce

The numbers of the tracker comparison above are in [tracker-comparison.csv](tracker-comparison.csv). 
