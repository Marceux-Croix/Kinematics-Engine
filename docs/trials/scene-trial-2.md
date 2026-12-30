# Scene trial, second plan

This plan repeats the first step of [the scene trial](scene-trial.md), which tests from which camera positions the
program can learn a robot arm. Under this plan, one position that worked for both arms was found on the third try
(2026-12-29).

The plan was written on 2026-12-28, before any run under it, because step 1 of the first plan did not pass. It
applies to all runs after that step. The results are in [the findings](scene-trial-findings.md).

## What changed

- **The CR10 arm carries a gripper** (a two-finger hand), as such an arm does in use. Without it, the camera cannot
  see the last joint turn: turning the bare end of the arm by 26 degrees changed only 13 to 220 of 921,600 pixels in
  four views.
- **Stickers are measured separately.** Both arms also run in step 1 with three printed stickers on each moving part.
  These runs show how much stickers help. They do not count for the requirements to pass.

## What stayed

All requirements to pass, the arms, the steps, the camera positions, the backgrounds, the measured values and the
rules of the first plan. Step 1 ran again from the start with new random webcam faults (test runs 3 and 4). The first
runs had been used to choose the fixes, so they cannot confirm them.

## Reproduce

Each run is `scene_trial <arm> <scene> <direction> <height> <distance> <view> <seed>`; see
[the first plan](scene-trial.md). The names with stickers are `so101+stickers` and `cr10+gripper+stickers`, and the
CR10 with a gripper is `cr10+gripper`. The results are in `scene-trial-2-results.csv`, made at commit `9a3a791`.
