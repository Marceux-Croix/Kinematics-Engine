# Scene trial: what affects learning

The program tried to learn simulated robot arms from webcams at many camera positions and backgrounds. The camera
position mattered most: from the best one it learned all six joints in 12 of 12 runs, but with random positions and
surroundings in only 11 of 40.

- The best position is 20 degrees around the arm, 25 degrees up and 2 arm lengths away. It was the one position that
  worked for both arms in the first step of the test. Farther than 2.2 arm lengths, few runs learn all six joints.
- A shelf of books was the hardest background in the random runs: 0 of 10.
- In the 100 runs of the last round, no joint reported as learned had a wrong axis.
- The two final tests have their own pages: the [first](scene-trial-exam.md) did not pass, the
  [second](scene-trial-exam-2.md) passed (both 2026-12-29).

A **joint** is a place where two parts of an arm move against each other, and its **axis** is the line it turns about.
The **median** is the typical value: half of the values are smaller. **Tip error** is the distance between the learned
and the true position of the arm's tip, as a share of the arm's length when stretched out. The **tracker** is the part
of the program that follows spots on the arm from picture to picture.

The test steps and requirements are in [the plan](scene-trial.md). The newest results come first.

## Last round of camera, background and random tests (2026-12-29)

These 100 runs used one webcam and the neural network tracker, with the program as it was just before the first final
test.

### Camera position

Each cell below is the number of runs, out of four, that learned all six joints: two arms, two sets of webcam faults.
The distance in arm lengths is in brackets.

| Direction (degrees) | Height 5 degrees | Height 25 degrees | Height 50 degrees |
|---|---|---|---|
| 20 | 2 (distance 1.3) | **4** (2.0) | 0 (3.0) |
| 110 | 3 (2.0) | 2 (3.0) | 2 (1.3) |
| 200 | 0 (3.0) | 2 (1.3) | 2 (2.0) |
| 290 | 2 (1.3) | 2 (2.0) | 0 (3.0) |

At distance 3, only 2 of 16 runs learned all six joints; nearer, 19 of 32. The program's first screen now says to
place the camera at most two machine lengths away, and a little higher than the machine.

![A map from above with one dot for each camera position](../evidence/scene-trial/camera-places.svg)

The arm is in the middle. Each dot is a camera position of these tests and of the first final test. Blue dots are
positions where five or six joints were learned, and red dots positions where none was. A larger dot stands for more
runs.

Leaving out the best position and the background with changing screens, all six joints were learned in 47% of the 62
runs up to 2.2 arm lengths away, and in 14% of the 35 runs farther away.

### Background

At the best position, all six joints were learned in **12 of 12** runs, over six backgrounds and two arms. The median
axis error was 0.43 degrees and the median tip error 0.43% of arm length. This meets the requirements. A weak camera
position (direction 110, height 5, distance 2) was not tried again with this version.

### Random mixes

40 runs had random camera positions, backgrounds, lenses and webcam faults.

| What was measured | Result |
|---|---|
| Runs with all six joints learned | 11 of 40 |
| Joints learned | 165 of 240 |
| Joints reported as learned but wrong | 0 |
| Median axis error of the learned joints | 0.47 degrees |
| Median tip error | 0.67% of arm length |

With the shelf of books, 0 of 10 runs learned all six joints. Of the 16 runs farther than 2.2 arm lengths, 2 did; of
the 24 nearer ones, 9.

## Three causes of failure found and fixed (2026-12-29)

1. **A bent lens.** The program believed that the lens bent straight lines strongly when it did not, and the whole
   learned arm bent with it. The learned lens now stays in the range of usual webcams
   ([lens test](lens-hold.md)). The largest tip error of the CR10 fell from about 3% to 1.8% of arm length.
2. **Answers that left spots out.** Two checks compared possible answers without counting the spots that an answer had
   given up. In one run this reported six wrong joints as learned, and in another one a part with 12 bad spots became
   a second joint, 6 degrees wrong. Both are fixed, and a joint without spots is never reported as learned.
3. **Wider turns never came.** The program asks for wider turns (up to 69 degrees) of a joint it is not sure of, but
   the test program did not pass the request on. With it, the jaw of the SO-101's gripper (its two-finger hand) is
   learned in most runs.

The table shows runs at the best position in which all six joints were learned, one row per version of the program.
Each version had new webcam faults.

| Version of the program | Test run numbers | CR10 | SO-101 | Both arms | Wrong joints |
|---|---|---|---|---|---|
| Estimates the accuracy of each followed spot | 21, 22 | 10 of 12 | 6 of 12 | 16 | 0 |
| Also follows spots on plain areas and takes more looks | 41, 42 | 9 | 9 | 18 | 0 |
| Also keeps the lens in the usual range | 51, 52 | 11 | 6 of 11 | 17 of 23 | 0 |

### When the program trusts a joint

The program calculates from parts of the data and reports a joint as learned only when the results agree within 3
degrees. All saved runs (89 runs, 534 joints) were calculated again after the fixes. Each row groups joints by how far
those calculations disagreed.

| Disagreement between the calculations (degrees) | Joints | Largest true error (degrees) |
|---|---|---|
| 0 to 1 | 381 | 2.1 |
| 1 to 2 | 81 | 2.1 |
| 2 to 2.5 | 31 | 4.0 |
| 2.5 to 3 | 14 | 1.3 |
| 3 to 4 | 5 | 2.3 |
| 4 to 5 | 6 | 5.9 |
| more than 5 | 16 | 137 |

Before the lens was kept in range, joints wrong by more than 5 degrees appeared at a disagreement of 3 degrees, so the
limit was then 2.5.

## The neural network tracker in the program (2026-12-29)

The program then changed to a neural network (LocoTrack) to follow spots
([why](../decisions/0010-locotrack-follows-the-points.md)). One webcam, seven camera positions and six backgrounds: in
64 runs, no joint reported as learned had a wrong axis. Each row is one version of the program or group of runs.

| Runs | Number of runs | Runs with all six joints learned | Joints learned |
|---|---|---|---|
| First version, six backgrounds at the best position | 18 | 13 | 93 of 108 |
| With an accuracy estimate for each spot, stopped after 7 of 24 runs | 7 | 5 | 38 of 42 |
| The same version, all 24 runs with new webcam faults | 24 | 16 | 129 of 144 |
| Plain background, seven camera positions, stopped early | 15 | 6 | 68 of 90 |

At this point 16 of 24 runs (67%) learned everything, and 80% were needed: **not passed**. Most missed joints were the
jaw of the SO-101 and the last two joints of the CR10 in front of the shelf. Their answers were mostly right (off by
0.3 to 2.5 degrees), but the program could not tell. Spots on plain areas and extra moves then gave these joints more
data.

## Camera position, first try (2026-12-28)

**Not passed. No camera position worked, so the test stopped until the program was better.** Each arm had 24 runs.

| What was measured | SO-101 | CR10 |
|---|---|---|
| Joints reported as learned, out of 144 | 10 | 7 |
| Joints reported as learned but wrong by more than 5 degrees | 0 | 1 |
| Runs that ended without an answer | 0 | 1 |
| Median tip error | 1.8% | 4.1% |

One joint was wrong by 14 degrees although the program reported it as learned (CR10, direction 20, height 50,
distance 3, test run 1). One run also stopped with "a camera moves again and again" although the camera stood still.
A simulated arm covered in marks had all joints learned with an error of 0.22 degrees. That figure does
not hold for arms that look real.

**The cause was spot following, not the calculation.** With the true position of every spot, 5 or 6 of the 6 joints
are learned on both arms. Most spots sat on the outline of the arm, and spots on the outline slide when the arm turns:
after moves of more than 40 pixels, one in ten was wrong by 10 to 19 pixels.

The saved runs were then calculated again with changes to the calculation: spots far from where they belong lose their
weight, and each joint is trusted on its own. Learned joints rose from 17 to 99 of 282, with none wrong by more than 5
degrees. The limits were chosen on these same runs, so the step had to run again with new pictures.

## Moves that show a spinning part

A smooth part that only spins looks still. When its joint is held turned while the next joint bends, the direction of
the bend shows the axis. The program now turns each joint together with the next one. On 15 repeated runs, joint 5 of
the SO-101 was within 2 degrees in 8 of 8 runs (before: 6 of 8), and the CR10 had 13 learned joints (before: 9).

## Stickers and a gripper

Three printed stickers on each moving part doubled the learned joints of the smooth CR10. They did not help the
SO-101, which has edges and screws of its own; its open problem is the small gripper jaw. The test had eight camera
positions with a plain background, one run each.

| Arm | Joints learned, out of 48 | Wrong by more than 5 degrees | Median tip error |
|---|---|---|---|
| CR10 with gripper | 21 | 0 | 1.0% |
| CR10 with gripper and stickers | 42 | 0 | 0.25% |
| SO-101 | 38 | 0 | 1.1% |
| SO-101 with stickers | 40 | 0 | 1.5% |

![The CR10 arm without and with stickers](../evidence/gripper-and-stickers.jpg)

Left: the CR10 with a gripper. Right: the same arm with stickers.

**Second sticker test (2026-12-30).** Stickers made the answers more exact, but not one more arm complete. The test used
the ten recommended camera positions of the [second final test](scene-trial-exam-2.md) with a later version of the
program and one webcam, one run each. Each arm had three stickers on each part, at random places.

| What was measured | Without stickers | With stickers |
|---|---|---|
| Runs with all six joints learned | 7 of 10 | 7 of 10 |
| Joints reported as learned, out of 60 | 56 | 57 |
| Reported as learned but wrong by more than 5 degrees | 0 | 0 |
| Mean axis error of joint 6 | 1.3 degrees | 0.9 degrees |
| Median tip error | 0.24% | 0.17% |

The same three positions stayed incomplete. There the error of joint 6 with stickers was only 0.5 to 1.4 degrees, but
the parts of the data still disagreed by more than 3 degrees, so the program did not call the joint learned. The last
part is small in the picture, and few of its stickers faced the webcam.

## Camera position, second try (2026-12-28)

**Not passed: still no camera position worked. No wrong joint was reported as learned in all 96 runs.** This was the
first run of [the second plan](scene-trial-2.md), with new webcam faults (test runs 3 and 4).

| What was measured | SO-101 | CR10 with gripper | SO-101 with stickers | CR10 with gripper and stickers |
|---|---|---|---|---|
| Runs | 24 | 24 | 24 | 24 |
| Joints reported as learned, out of 144 | 85 | 80 | 104 | 104 |
| Reported as learned but wrong by more than 5 degrees | 0 | 0 | 0 | 0 |
| Runs with all six joints learned | 1 | 6 | 2 | 10 |
| Median axis error of all joints (degrees) | 0.34 | 0.87 | 0.22 | 0.43 |
| Median tip error | 1.3% | 1.2% | 0.7% | 0.4% |
| Runs that ended without an answer | 1 | 0 | 0 | 0 |

The gripper jaw of the SO-101 was still the hard part: joints 1 to 4 were within 2 degrees in every run that gave an
answer, joint 5 in 87% and the jaw in 39%. A false "camera moves" alarm that stopped one run was fixed afterwards.

## Camera position, third try (2026-12-29)

**One camera position works: direction 20, height 25, distance 2. All six joints are learned on both arms in both
repeats.** The plan was the same, with new webcam faults (test runs 6 and 7).

| What was measured | SO-101 | CR10 with gripper |
|---|---|---|
| Runs | 24 | 24 |
| Joints reported as learned, out of 144 | 109 | 94 |
| Reported as learned but wrong by more than 5 degrees | 0 | 0 |
| Runs with all six joints learned | 4 | 12 |
| Median axis error of all joints (degrees) | 0.31 | 0.74 |
| Median tip error | 1.3% | 0.8% |
| Runs that ended without an answer | 0 | 0 |

At the good position the median axis error of a run is 0.17 to 0.35 degrees and the median tip error 0.2 to 0.6%.

Each row below is one camera position. The last four columns are joints learned out of 6, in each of the two repeats.

| Direction (degrees) | Height (degrees) | Distance (arm lengths) | SO-101, first repeat | SO-101, second repeat | CR10, first repeat | CR10, second repeat |
|---|---|---|---|---|---|---|
| 20 | 5 | 1.3 | 5 | 5 | 6 | 6 |
| 20 | 25 | 2 | 6 | 6 | 6 | 6 |
| 20 | 50 | 3 | 0 | 4 | 4 | 4 |
| 110 | 5 | 2 | 5 | 6 | 0 | 1 |
| 110 | 25 | 3 | 5 | 4 | 0 | 4 |
| 110 | 50 | 1.3 | 5 | 5 | 0 | 0 |
| 200 | 5 | 3 | 6 | 1 | 6 | 6 |
| 200 | 25 | 1.3 | 4 | 4 | 0 | 0 |
| 200 | 50 | 2 | 5 | 5 | 6 | 6 |
| 290 | 5 | 1.3 | 4 | 5 | 6 | 6 |
| 290 | 25 | 2 | 4 | 5 | 6 | 6 |
| 290 | 50 | 3 | 5 | 5 | 5 | 4 |

Five more positions work for the CR10 alone. For the SO-101 the jaw is within 2 degrees in 42% of the runs, joint 5 in
83%, and joints 1 to 4 in all. One position out of 12 that passes four runs can be luck, so the next step used it with
new webcam faults.

## Following spots in video clips

At least 95% of followed spots must lie on the right part of the arm in 30-second clips of the SO-101 and the CR10 in
motion. At first they did not: the two SO-101 clips had 94.4% and 96.5%, and the CR10 clip was under the limit. All passed
after the tracker was changed to drop spots that move away from their neighbors and to look for lost spots where they
were last seen. Each row below is one
set of three clips; each number is one clip.

| Clips | Followed spots on the right part | Share of visible spots followed |
|---|---|---|
| The three clips of the test | 97.4%, 97.4%, 98.4% | 32%, 34%, 36% |
| Three new clips, other camera positions and webcam faults | 97.5%, 96.0%, 99.4% | 41%, 24%, 43% |

## One camera and two (2026-12-28)

A second webcam, 60 degrees to the side, gave more learned joints and smaller errors. The test had seven camera
positions with a plain background.

| What was measured | SO-101, one webcam | SO-101, two webcams | CR10 with gripper, one webcam | CR10 with gripper, two webcams |
|---|---|---|---|---|
| Joints learned, out of 42 | 24 | 36 | 32 | 36 |
| Wrong by more than 5 degrees | 0 | 0 | 0 | 0 |
| Median axis error of all joints (degrees) | 0.33 | 0.17 | 0.58 | 0.47 |
| Median tip error | 0.4% | 0.3% | 0.9% | 0.6% |

The first try of this comparison reported four joints of one SO-101 run as learned although all of them were 83 to 138
degrees wrong. From far away, a zoomed-in lens looks almost like a usual lens close by, and near looks almost like
far. The program now prefers usual lenses, tries the mirror-image answer, and lets one unclear joint at the base put
all other joints in doubt.

## Time to learn

The target for a 6-joint arm is at most 15 minutes and 6 GB of memory, a last calculation of at most 60 seconds, and
at most 2 seconds to update after each new position. All runs below used 4 processors of a server and one webcam. The
times leave out the later search for where each joint stops.

### With the neural network tracker (2026-12-29)

**Learning usually takes about 9 minutes, but one run in 16 took more than the 15 minute target.** That run was the
CR10 in front of the shelf, where the program looked again four times; its last calculation took 69 seconds (limit
60). The most memory used was 3.4 GB. The table gives seconds for the 16 runs at the best position.

| Part of learning | Typical (median) | Longest | Longest without the CR10 in front of the shelf |
|---|---|---|---|
| The arm moves | 322 | 598 | 360 |
| Following spots (mostly while the arm moves on) | 122 | 389 | 181 |
| Choosing the next positions | 58 | 504 | 131 |
| Last calculation | 29 | 69 | 54 |
| **All parts one after the other** | **about 9 minutes** | **26 minutes** | **11 minutes** |

**For an ordinary laptop this is an estimate:** the time holds in usual backgrounds. One core of the server is faster
than one core of a common laptop processor by up to about a third, but the laptop has more cores (10 against 4), and
the arm's own moves take more than half of the time. Nothing was timed on a laptop
([why](../decisions/0008-laptop-speed-is-estimated.md)). With two webcams the same arms took 20 to 25 minutes; the
target does not cover two webcams.

### An earlier measurement (2026-12-29)

With the calculation and the spot following spread over several processors, learning took 7.1 to 7.9 minutes and all
four targets held.

| What was measured | Limit | SO-101 | CR10 with gripper |
|---|---|---|---|
| The arm moves (seconds) | | 342 | 308 |
| Following spots (seconds) | | 58 | 45 |
| Choosing the next positions (seconds) | | 37 | 38 |
| Last calculation (seconds) | 60 | 38 | 35 |
| All together (seconds) | 900 (15 minutes) | 475 | 426 |
| Update after a new position (seconds) | 2 | 1.2 | 1.6 |

Choosing the next position took a further 0.3 seconds, and memory use was 0.8 GB (limit 6). One core of this server is
rated 2,888 in the PassMark speed list and one core of a Core i5-1235U laptop processor 3,036
([server](https://www.cpubenchmark.net/cpu.php?cpu=AMD+EPYC+9V74),
[laptop](https://www.cpubenchmark.net/cpu.php?cpu=1235u)), so the estimate is that a laptop needs no more time.

On 2026-12-28, before the calculation used several processors, the same steps took 8.4 minutes (SO-101) and 8.1
minutes (CR10), with 0.18 GB of memory. The simulator needed 357 and 278 seconds more to draw the pictures, which a
real camera does not need.

## Larger pictures

On 2026-12-30, the ten recommended positions of the second final test were repeated with one webcam and without stickers. The
larger pictures have 1920 x 1080 pixels, with 1.5 times as much blur and noise in each pixel, as from the same lens. With
them, the program also looks for each point a second time, once it knows how the part turns.

| | 1280 x 720 pixels | 1920 x 1080 pixels, and each point is looked for twice |
|---|---|---|
| Runs with all six joints learned | 7 of 10 | 9 of 10 |
| Mean error of the direction of the last joint | 1.34 degrees | 0.71 degrees |
| Median tip error | 0.24% of the arm's length | 0.19% |

No joint reported as learned was wrong by more than 5 degrees. These positions were also used to develop the program, so
this is not a final test.

## Reproduce

One run (the variables are explained at the top of `crates/learner/examples/scene_trial/main.rs`):

    NEURAL=models/locotrack SEEN=<folder> \
      cargo run --release -p learner --example scene_trial -- <arm> <scene> <direction> <height> <distance> <view> <seed>

Every run is one line in one of these files:

| Result file | Runs | Commit |
|---|---|---|
| `scene-trial-results.csv` | Camera position, first try | `94f61f1` |
| `sticker-test-results.csv` | Stickers and a gripper | not recorded |
| `sticker-test-2-results.csv` | Second sticker test. The times do not compare, because the server did other work | `e895d23` |
| `scene-trial-2-results.csv` | Camera position, second try | `0357a74` |
| `scene-trial-3-results.csv` | Camera position, third try | `5146309` |
| `scene-trial-step-2-results.csv`, `scene-trial-step-2-second-results.csv`, `scene-trial-step-2-third-results.csv` | Background runs | not recorded |
| `scene-trial-neural-results.csv` | Neural network tracker runs and the last round | not recorded |
