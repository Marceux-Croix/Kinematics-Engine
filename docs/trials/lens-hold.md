# Test: telling the program what a usual webcam lens looks like

Every lens bends straight lines a little, and the program has to work out how much. When the program was held close
to usual webcam values, it learned more arms: all six joints of the CR10 arm in 11 of 12 runs and of the SO-101 arm
in 10 of 11 runs, up from 9 of 12 for each (2026-12-29).

A **joint** is a place where two parts of an arm move against each other, and its **axis** is the line it turns about.
In no run was a joint reported as learned with a wrong axis.

## The problem

The program describes the bending (lens distortion) with two numbers. The simulated camera has -0.08 and 0.02, but in
saved runs of the [scene trial](scene-trial.md) the program arrived at values as low as -0.66 and -0.67. On a
recording of a [real camera](real-arm-recording.md) it found -0.4 to -1.9, while the camera's own file states no
bending. The errors of the followed spots are not random, and a strongly bent picture can soak them up. The learned
arm is then bent too.

The best setting: the first number may move freely from -0.1 to 0.1, is pulled back strongly outside that range, and
the second number is fixed at zero.

## Results

Each row is one setting, tried on the same 24 saved recordings. "Pull strength" is how strongly the program pulls the
first number toward usual values, compared with the earlier setting. Tip errors are the distance between the learned
and the true position of the arm's tip, as a share of the arm's length when stretched out. The median error is the
typical one: half of the errors are smaller. Each error is the average over the runs.

| Pull strength | Second number | CR10 runs with all six joints learned | SO-101 runs with all six joints learned | CR10 tip error, median | CR10 tip error, largest | SO-101 tip error, median | SO-101 tip error, largest |
|---|---|---|---|---|---|---|---|
| 1 (earlier setting) | pulled, strength 1 | 9 of 12 | 9 of 12 | 1.4% | 3.7% | 0.7% | 1.0% |
| 100 | fixed at zero | 10 of 12 | 10 of 12 | 1.2% | 3.1% | 0.3% | 0.6% |
| 1,000 | fixed at zero | 10 of 12 | 8 of 12 | 1.0% | 2.5% | 0.3% | 0.6% |
| 3,000 | fixed at zero | 10 of 12 | 8 of 12 | 0.9% | 2.3% | 0.3% | 0.5% |
| 10,000 | fixed at zero | 11 of 12 | 9 of 12 | 0.6% | 1.1% | 0.3% | 0.6% |
| 30,000 | fixed at zero | 11 of 12 | 8 of 12 | 0.6% | 1.0% | 0.4% | 0.6% |
| 100,000 | fixed at zero | 11 of 12 | 8 of 11 | 0.5% | 0.9% | 0.4% | 0.6% |
| **Free from -0.1 to 0.1, then 100,000** | fixed at zero | **11 of 12** | **10 of 11** | 0.8% | 1.5% | 0.3% | 0.5% |

The CR10 errors in the first row are from 10 runs, and the SO-101 errors from 11.

With the free range, the tests that use exact spot positions of linked joints still pass. A plain pull toward zero of
10,000 or more makes one of them fail, because it also bends right answers.

## Lenses that bend more

A lens that bends somewhat more than usual costs accuracy but gave no wrong joint. These runs (plain background and
full desk, test run 51) used a plain pull toward zero, not the free range.

- True first number -0.2: all six joints learned in 4 of 4 runs at strengths 1,000, 3,000 and 10,000. The typical axis
  error rises from 0.1 to 0.5 degrees at 1,000 to 0.3 to 0.8 degrees at 10,000.
- True first number 0.1: all six joints learned in only 1 of 4 runs at each of these strengths, against 0 of 4 at 100.

Very wide lenses (view angle of 90 degrees and more) bend the picture more than this and were not tried.

## Limits

The free range was chosen on the 24 recordings of the table, so they do not confirm it. The later runs that test it
are in [the scene trial findings](scene-trial-findings.md).

## Conditions

The 24 recordings are simulated: six backgrounds, two arms, webcam test runs 41 and 42, one webcam at direction 20
degrees around the arm, 25 degrees up, 2 arm lengths away.

## Reproduce

The recordings are made and calculated with `scene_trial` (`SEEN=<folder>` keeps what the camera saw):

    SEEN=<folder> NEURAL=models/locotrack \
      cargo run --release -p learner --example scene_trial -- so101 plain 20 25 2.0 55 41

The pull strengths are set in the program code.
