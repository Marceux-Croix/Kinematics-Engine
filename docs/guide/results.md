# Test results

In the simulation, the program learned the whole robot arm in 18 of 20 runs of the last test, with one webcam of 1920 x 1080
pixels in a recommended position. With two webcams it was also 18 of 20. With a small picture of 1280 x 720 pixels it was only 13 of
20. For other machines it is not reliable yet.

All tests used simulated machines and simulated webcams. The robots have the shape of real products, and the pictures have the
faults of a cheap webcam: noise, blur, unstable focus and compression. No test with a real robot has been done yet.

## Robot arms

### The fourth test

The fourth test is the last one. Its 30 camera positions and three backgrounds were new again: bookshelves, a kitchen, and plants with
leaves that move. With pictures of 1920 x 1080 pixels it passed, with one webcam and with two. With one small picture it did **not**
pass.

![Runs that learned the whole arm. Recommended webcam position: 18 of 20 with one webcam of 1920 x 1080, 18 of 20 with two, 13 of 20 with one of 1280 x 720. Random positions: 8 of 10, 9 of 10 and 5 of 10](../images/chart-exam.svg)

| | Requirement | One webcam, 1920 x 1080 | Two webcams, 1920 x 1080 | One webcam, 1280 x 720 |
|---|---|---|---|---|
| Wrong joints, in all 30 runs: the program was sure, but the direction was wrong by more than 5 degrees | 0 | **0** | **0** | **1, not met** |
| Typical (median) error of the joint directions, recommended positions | at most 0.5 degrees | 0.24 degrees | 0.20 degrees | 0.25 degrees |
| Typical (median) error of the tip position, recommended positions | at most 2% of the arm's length | 0.17% | 0.15% | 0.29% |
| Runs that learned all six joints, recommended positions | at least 16 of 20 | **18 of 20** | **18 of 20** | **13 of 20, not met** |
| Runs that learned all six joints, random positions | goal: 8 of 10 | 8 of 10 | 9 of 10 | 5 of 10 |

- **The wrong joint** was off by 5.9 degrees. The webcam stood 2.9 arm lengths away, so the part was very small in the picture. Since
  then the program does not accept joints of such small parts.
- **Two webcams can be worse than one.** In 2 of 20 runs, one webcam learned the whole arm, and two webcams learned nothing after more
  than an hour. In one of them, the second webcam had learned a wrong machine and spoiled the right answer. This is corrected: the
  program now also solves each webcam alone when a joint stays uncertain. Seven runs were repeated with the correction. Four of them had
  learned nothing before, and now all four learned the whole arm. No joint was wrong. These runs were chosen because of the fault, so they
  do not change the counts in the table. Some still took very long: 57, 67 and 102 minutes.

The [report of the fourth test](../trials/scene-trial-exam-4.md) has all runs.

### The third test

The third test had new camera positions and new backgrounds: a wall with tools, windows with moving leaves, and wallpaper with a
pattern. Each of the 30 positions ran with one webcam of 1920 x 1080 pixels, with two of them, and with one of 1280 x 720 pixels.
Again no joint was wrong, and two webcams passed. But one webcam did **not** learn enough complete arms:

| | Requirement | One webcam, 1920 x 1080 | Two webcams, 1920 x 1080 | One webcam, 1280 x 720 |
|---|---|---|---|---|
| Runs that learned all six joints, recommended positions | at least 16 of 20 | **15 of 20, not met** | 18 of 20 | **13 of 20, not met** |
| Typical (median) error of the tip position, recommended positions | at most 2% of the arm's length | 0.24% | 0.19% | 0.32% |
| Runs that learned all six joints, random positions | goal: 8 of 10 | 7 of 10 | 6 of 10 | 5 of 10 |

The causes were corrected before the fourth test. The [report of the third test](../trials/scene-trial-exam-3.md) has all
runs and the causes.

### The second test

The second test had 40 runs. Three robot arms (SO-101, Dobot CR10 and Techman TM12) learned their own shape in front of a carpet,
printed posters and a moving curtain. There were 20 camera positions: 10 in the recommended area and 10 anywhere around the robot. Each
position was used once with one webcam and once with two.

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

### Error of each joint

These are the errors of the fourth test with one webcam of 1920 x 1080 pixels. The joints near the
base are the most exact. The last joint is small and turns about its own axis, so its error is the largest.

![Error of each joint's direction](../images/chart-accuracy.svg)

### Effect of the background

In the first test, screens with changing pictures stopped the learning in all 6 runs. In the second test, a moving curtain stopped it in 3
runs. Both faults were corrected after the tests. The chart shows all four tests, with one and two webcams together.

![Runs that learned the whole arm, for each background](../images/chart-scenes.svg)

## Other machines

| Machine | Result | Report |
|---|---|---|
| Robot hand with 16 motors, two webcams | Not reliable yet. Four runs learned 14, 12, 11 and 0 joints. No answer was wrong. The requirement is a fingertip error of at most 5 mm. The best run met it for three of four fingertips (largest error 2.71 mm). The others did not (largest error 27.43 mm) | [Hand](../evidence/m6-hand.md) |
| Four-bar linkage, one motor | 22 of 40 runs gave an answer, and all of them were right: the joints without a motor were at most 0.78 degrees wrong (requirement: 2 degrees). At recommended positions, 7 of 10 runs gave an answer with one webcam and 5 of 10 with two (requirement: 8 of 10). In the other runs the program was not sure | [Test](../trials/four-bar-test.md) |
| Robot arm on a sliding rail | The program learned the slide in all eight runs; its direction was at most 1.23 degrees wrong. The SO-101 was learned completely in three of four runs, the CR10 in none. One CR10 run states a wrong joint (8.5 degrees) | [Rail](../evidence/m4-arm-on-a-rail.md) |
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
| Third test, one webcam of 1920 x 1080 pixels, recommended camera positions | server of the third test | about 8 minutes | 8 to 46 minutes |
| Fourth test, one webcam of 1920 x 1080 pixels, recommended camera positions | server of the fourth test | about 10 minutes | 8 to 34 minutes |
| Fourth test, two webcams of 1920 x 1080 pixels, recommended camera positions | server of the fourth test | about 13 minutes | 10 to 96 minutes |

A robot hand needed 69 to 148 minutes. The longest run shared the server with other tests.

## Known problems

- **A learned joint can still be wrong.** This happened three times in the fourth test and the runs after it: 5.9, 6.9 and 8.4
  degrees off, always on a part that was small or plain in the picture. The program now refuses all three
  ([the check](../methods/checks.md#does-the-picture-show-enough-of-the-part)), but another cause can exist. Compare the drawn robot with the
  webcam picture before you use the result.
- **Four-bar linkages often stay unknown.** In the last test, 18 of 40 runs gave no answer: the program was not sure. The 22 answers
  that it gave were all right. This does not meet the requirement of 8 answers in 10 runs, and work on it is paused
  ([test](../trials/four-bar-test.md)).
- **Smooth last joint.** In about one of three runs the last joint of a smooth arm is not learned. A sticker helps.
- **Webcam too far away or too low.** From more than two robot lengths away, or from the height of the table, the program seldom learns all
  joints.
- **Small pictures.** With 1280 x 720 pixels, about one of three runs at recommended positions misses a joint.
- **Small sliding parts.** They move only a few pixels in the picture, which is not enough.
- **Weights are rough estimates.** The program can estimate the weight of each part from the motors. This was tested in simulation
  only: how accurate it is on a real arm is not known. There, most parts were within about 40% of the true weight, but very light parts
  came out two to three times too heavy ([method](../methods/part-weights.md)).
- **Contact between parts.** The program checks its moves against the learned shapes, but the shapes are not exact, and the base has none.
  It can miss a contact ([how often](../methods/body-shapes.md)).
- **Long learning time.** When a joint stays uncertain, the robot makes more moves, and each one takes time.
