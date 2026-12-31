# Learning an arm on a sliding rail (2026-12-30)

**Result: the program learned the slide in all four runs that ended.** It said "slides" for the rail motor and was
sure of it, and the direction of the rail was wrong by at most 1.23 degrees. Of the other four planned runs, two were
stopped and two did not start, because the time ran out. They say nothing. The CR10 has only one finished run.

This shows that the program can learn a slide that moves something large. It does not change the result for
[the small sliding jaws](m4-sliding-parts.md), which move only a few pixels and are not learned.

The program was told nothing about the rail. No part of the program that learns was changed for this test.

## Results

Each row is one planned run. A moving part is one motor's part. "Learned" means that the program was sure and was
right, "wrong" that it was sure and was not right, and "not learned" that it was not sure or saw no motion.
Each machine has seven moving parts.

| Run | Machine | Webcams | Test run number | Learned | Wrong | Not learned | Rail: error of direction | Rail: error of motion | Arm: largest error of direction |
|---|---|---|---|---|---|---|---|---|---|
| 1 | SO-101 on a rail | 1 | 1001 | 7 | 0 | 0 | 0.16 degrees | 0.08% | 0.33 degrees |
| 2 | SO-101 on a rail | 1 | 1002 | 5 | 0 | 2 | 0.55 degrees | 0.09% | 0.28 degrees |
| 3 | CR10 on a rail | 1 | 1001 | 4 (5) | 1 (0) | 2 | 1.23 degrees | 0.40% | 2.01 degrees |
| 4 | SO-101 on a rail | 2 | 1001 | 7 | 0 | 0 | 0.06 degrees | 0.01% | 0.31 degrees |
| 5 | CR10 on a rail | 1 | 1002 | not finished | | | | | |
| 6 | SO-101 on a rail | 2 | 1002 | not run | | | | | |
| 7 | CR10 on a rail | 2 | 1001 | not run | | | | | |
| 8 | CR10 on a rail | 2 | 1002 | not finished | | | | | |

- **Error of direction** is the angle between the learned and the true axis of a joint. "Arm" means the six joints
  above the rail, and only those that the program was sure of.
- **Error of motion** is how far the learned carriage is from the true one in 20 new poses, as a share of the size of
  the machine.
- Runs 5 and 8 were stopped while the program still moved the machine and looked at it. They printed no result.

What the program said, and how long it took:

| Run | What the program says | Time in which the simulated machine moved | Time of the whole trial |
|---|---|---|---|
| 1 | nothing, all parts are learned | 9 minutes | 26 minutes |
| 2 | the surface is too plain to follow; add a sticker or a few pen marks | 12 minutes | 26 minutes |
| 3 | the surface is too plain to follow; for the last motor, the camera sees too little move | 14 minutes | 56 minutes |
| 4 | nothing, all parts are learned | 6 minutes | 43 minutes |

The time of the whole trial is from a computer that did other work at the same time. It is not a measure of speed.

## The part that was 29 degrees wrong in run 3

The trial program marks the part of the second motor of run 3 as wrong by 29.39 degrees. This is the part that
turns on the carriage. Its axis is right: the error of direction is 0.68 degrees. But 19 of its 23 spots lie on the
next part, the upper arm, close to the next joint. The trial program compares a learned part only with the real parts
that hold its spots, so it compared this part with the upper arm. Compared with the part that the motor really turns,
the error of its motion is 0.36 degrees in turn and 0.40% in place.

The table gives the first count of the trial program, and in parentheses the count after a correction: it now also
compares each part with the real part that its own motor moves. The correction was made after the runs. It changed
only this one verdict in run 3.

## Conditions

These were fixed before the first result. Each run uses the trial program of
[the sliding parts page](m4-sliding-parts.md), with the neural tracker.

- Machines: the SO-101 and the CR10 on a straight rail (`so101+rail`, `cr10+rail`, built in `crates/sim/src/rail.rs`).
- The first motor slides the carriage with the whole arm. One radian of this motor moves it by 5% of the length of
  the bare arm (about 0.02 m for the SO-101). The carriage can go 40% of this length to each side.
- Test run numbers: 1001 and 1002.
- One simulated cheap webcam (noise, blur and unstable focus) at direction 20 degrees around the machine, 25 degrees
  up, two machine lengths away, with a view angle of 55 degrees. The rail runs 32 degrees from its line of sight.
- Each machine and test run number was planned once with this webcam, and once with a second one 60 degrees farther
  around.

The errors of direction were calculated after each run from the kept positions of the spots, in the same way as in
the axis test of the learner (`crates/learner/tests/common/mod.rs`).

## Reproduce

    SEEN=<folder> NEURAL=<folder of the tracker> \
      cargo run --release -p learner --example machine_trial -- so101+rail 20 25 2.0 55 1001

Use `cr10+rail` for the CR10, and add `SECOND=60` for the second webcam. Use a new `SEEN` folder for each run with
a different number of webcams, because the name of the kept file does not include it.
