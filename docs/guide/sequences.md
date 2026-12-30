# Routines

![The Sequence screen](../images/film/window-sequence.jpg)

A routine is a list of steps that the robot plays in order, for example: go to a position, close the gripper, wait, go to
another position. The window calls a routine a sequence.

## Build a routine from positions

1. Move the robot to a position: drag the ball or a part.
2. Press **Add this position**. Repeat for each step.
3. Press **Check** to see the whole routine with the transparent copy. The robot does not move.
4. Press **Run**. You can pause the routine and continue.

![The arm plays four saved positions](../images/film/run-sequence.gif)

## Teach a routine by hand

Choose **Show a motion by hand**. The robot now holds its own weight, and you can guide it with your hand. The program records
the path. You can then check it, run it and save it.

In tests with two simulated arms, the largest distance between the recorded path and the replay was 1.0% of the arm's length
for the SO-101 and 1.9% for the CR10 ([test report](../evidence/m3-true-shapes.md)).

## Use a terminal

The program saves routines as files in the folder `sequences/`. These commands list, open, check and run them:

```bash
cargo run -p cli -- sequence list
cargo run -p cli -- sequence open "Pick and place"
cargo run -p cli -- sequence check
cargo run -p cli -- sequence run --area-is-clear
```
