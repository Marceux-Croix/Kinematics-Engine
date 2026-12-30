# Test results

In the simulation, the program learned the whole robot arm in 15 of 20 runs of the last complete test, with one webcam in a
recommended position. With two webcams it was 18 of 19, and one run has not ended. For other machines it is not reliable yet.

All tests used simulated machines and simulated webcams. The robots have the shape of real products, and the pictures have the
faults of a cheap webcam: noise, blur, unstable focus and compression. No test with a real robot has been done yet.

## Robot arms

### The second test

The second test had 40 runs. Three robot arms (SO-101, Dobot CR10 and Techman TM12) learned their own shape in front of a carpet,
printed posters and a moving curtain. There were 20 camera positions: 10 in the recommended area and 10 anywhere around the robot. Each
position was used once with one webcam and once with two.

The chart shows in how many runs the program learned all six joints of the arm.

![Runs that learned the whole arm: 8 of 10 with a recommended webcam position; at random positions 5 of 10 with one webcam and 6 of 10 with two](../images/chart-exam.svg)

The table compares the results with the requirements that were set before the test.

| | Requirement | One webcam | Two webcams |
|---|---|---|---|
| Wrong joints, in all 20 runs: the program was sure, but the direction was wrong by more than 5 degrees | 0 | **0** | **0** |
| Typical (median) error of the joint directions, recommended positions | at most 0.5 degrees | **0.25 degrees** | **0.23 degrees** |
| Typical (median) error of the tip position, recommended positions | at most 2% of the arm's length | **0.28%** | **0.22%** |
| Runs that learned all six joints, recommended positions | at least 8 of 10 | **8 of 10** | **8 of 10** |
| Runs that learned all six joints, random positions | none set | 5 of 10 | 6 of 10 |

The recommended area is at most 2.2 arm lengths away and 20 to 35 degrees above the robot. The same version of the program was also tested
at the camera positions of an earlier test. There it learned all six joints in 6 of 10 runs with one webcam and in 7 of 10 with
two. The [test report](../trials/scene-trial-exam-2.md) has all runs.

### The third test

The third test had new camera positions and new backgrounds: a wall with tools, windows with moving leaves, and wallpaper with a
pattern. Each of the 30 positions ran with one webcam of 1920 x 1080 pixels, with two of them, and with one of 1280 x 720 pixels.
Again no joint was wrong in the runs that have ended. But one webcam did **not** learn enough complete arms:

| | Requirement | One webcam, 1920 x 1080 | Two webcams, 1920 x 1080 | One webcam, 1280 x 720 |
|---|---|---|---|---|
| Runs that learned all six joints, recommended positions | at least 16 of 20 | **15 of 20, not met** | 18 of 19, one run has not ended | **13 of 20, not met** |
| Typical (median) error of the tip position, recommended positions | at most 2% of the arm's length | 0.24% | 0.19% | 0.32% |
| Runs that learned all six joints, random positions | goal: 8 of 10 | 7 of 10 | 6 of 10 | 5 of 10 |

The [report of the third test](../trials/scene-trial-exam-3.md) has all runs and the causes. The causes were corrected. A
[fourth test](../trials/scene-trial-exam-4.md) with new positions and backgrounds shows whether that helped. It still runs. In one of its runs, a joint counted as learned but was wrong by 5.9 degrees. The
webcam had only 1280 x 720 pixels and stood 2.9 arm lengths away, at a random position.

### Error of each joint

The joints near the base are the most exact. The last joint is small and turns about its own axis, so its error is the largest.

![Error of each joint's direction](../images/chart-accuracy.svg)

### Effect of the background

In the first test, screens with changing pictures stopped the learning in all 6 runs. In the second test, a moving curtain stopped it in 3
runs. Both faults were corrected after the tests. The chart shows the results before the corrections.

![Runs that learned the whole arm, for each background](../images/chart-scenes.svg)

## Other machines

| Machine | Result | Report |
|---|---|---|
| Robot hand with 16 motors, two webcams | Not reliable yet. Four runs learned 14, 12, 11 and 0 joints. No answer was wrong. The requirement is a fingertip error of at most 5 mm. The best run met it for three of four fingertips (largest error 2.71 mm). The others did not (largest error 27.43 mm) | [Hand](../evidence/m6-hand.md) |
| Four-bar linkage, one motor | 22 of 40 runs gave an answer, and all of them were right: the joints without a motor were at most 0.78 degrees wrong (requirement: 2 degrees). At recommended positions, 7 of 10 runs gave an answer with one webcam and 5 of 10 with two (requirement: 8 of 10). In the other runs the program was not sure | [Test](../trials/four-bar-test.md) |
| Small machine with sliding jaws and a roller | It does not work. In six runs the program found the motors, the pump, the heater and the sensors, but it did not learn any moving part | [Sliding parts](../evidence/m4-sliding-parts.md) |

## Driving

Two arms learned their shape and then moved to random points ([test report](../evidence/m3-true-shapes.md)).

| | SO-101 | CR10 |
|---|---|---|
| Typical (median) distance from the target, 20 points | 0.27% of the arm's length | 0.72% |
| Collisions in 4,000 random moves | 0 | 0 |
| Time from Stop to standstill | 55 milliseconds | 60 milliseconds |

## Time to learn

Measured with one webcam on 4 processor cores of a server. The goal is 15 minutes. The time depends much on the processor.

| Background | Server | Typical (median) time | Shortest and longest |
|---|---|---|---|
| Plain, best camera position | slower processor (AMD EPYC 9V74) | about 8 minutes | 7 to 8 minutes |
| Carpet, posters or curtain, recommended camera positions | faster processor (AMD EPYC 9V45) | about 15 minutes | 8 to 26 minutes |
| Third test, webcam of 1920 x 1080 pixels, recommended camera positions | server of the third test | about 8 minutes | 8 to 46 minutes |

A robot hand needed 69 to 148 minutes. The longest run shared the server with other tests.

## Known problems

- **Smooth last joint.** In about one of three runs the last joint of a smooth arm is not learned. A sticker helps.
- **Webcam too far away or too low.** From more than two robot lengths away, or from the height of the table, the program seldom learns all
  joints.
- **Small sliding parts.** They move only a few pixels in the picture, which is not enough.
- **Long learning time.** When a joint stays uncertain, the robot makes more moves, and each one takes time.
