# Decision 0010: LocoTrack follows the points

**Status:** Accepted (2026-12-29)
**Related:** the standing rules on open licenses (SR-1) and any computer system (SR-2); decision 0008;
`docs/trials/tracker-comparison.md`; the accurate learning milestone (M2)

---

## Decision

A tracker finds the same points on a machine again from picture to picture. A neural network called LocoTrack now
does this: it found 89% of visible points correctly, against 64% for the earlier simple method.

1. The program follows points with **LocoTrack base**, a neural network, at 384 x 512 pixels. The
   present simple matching method then places each point exactly in the full picture.
2. The network runs on the processor with ONNX Runtime (a library that runs neural networks). The
   two model files are in `models/locotrack/`. A script gets the runtime library once; after that no
   network is needed.
3. The simple tracker alone stays as the fallback when the files are missing. The program then shows a message.
4. TAPNext++, another tracker, is not tested and not needed for now.

## Context

The scene trial (tests in many surroundings) failed on small end parts and on busy backgrounds,
because too few points stayed followed there. The design named TAPNext++ and asked for a test of
LocoTrack and AllTracker first.

## Options considered

All trackers got the same pictures and points (6 sets, 984 points) on 4 processors without a graphics card. "px"
means pixels. Each row is one tracker.

| Tracker | Visible points right within 5 px | Wrong | Seconds for each picture | License |
| --- | --- | --- | --- | --- |
| Simple tracker, as before | 64% | 6% | 0.14 | own |
| **LocoTrack base** | 89% | 10% | 0.46 | Apache 2.0 |
| LocoTrack small | 89% | 10% | 0.42 | Apache 2.0 |
| AllTracker tiny | 83% | 17% | 1.78 | MIT |
| AllTracker full (4 sets) | 85% | 14% | 2.76 | MIT |

On the gripper and jaw LocoTrack finds 91% of the points, the simple tracker 59%.

- **LocoTrack small:** as good within the accuracy of the test. Base is slightly better with gray
  pictures (90% against 89%), and 7 MB larger. Base is chosen.
- **AllTracker:** slower and less accurate. Not chosen.
- **TAPNext++:** not tested, because LocoTrack solves the problem.

## Consequences

- A learning run takes about one to two minutes longer on a laptop and needs 1.3 GB more memory
  while it learns.
- The program needs a library for each system: macOS, Windows and Linux on Intel and AMD, macOS and
  Linux on ARM. The maker of the library offers all of them under the MIT License.
- A tracker plugin (add-on) still replaces the built-in one.
- A new comparison is needed only when a tracker with a permissive license is better on the same
  sets.
