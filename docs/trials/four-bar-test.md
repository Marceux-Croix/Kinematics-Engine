# Final test: four-bar linkages

This test measures how often the program learns a closed ring of four bars from webcam pictures, and whether its
answers are right. **The test was not passed: every answer was right, but there were too few answers.**

Such a ring is called a four-bar linkage. One motor turns one bar. The other joints (places where two bars turn against
each other) have no motor and follow along; they are called passive joints.

## Rules

- The program does not change from the first run to the last. Its version (commit) is marked with the tag `four-bar-freeze`.
- Each run happens once. Every run is reported.
- The program has never seen these 20 linkages, camera positions and webcam faults.
- A random number program chose the camera positions and lenses. They are in [four-bar-test-runs.txt](four-bar-test-runs.txt).
  Each line gives the machine, the direction around it, the height angle, the distance, the view angle of the lens and
  the number that sets the random webcam faults.

The runs form two groups. Each row is one thing that sets a camera position.

| | Group A | Group B |
|---|---|---|
| Linkages | 50 to 59 | 60 to 69 |
| Direction | at most 40 degrees from the line that is square to the flat side | any |
| Height | 20 to 35 degrees above the machine | 15 to 40 degrees |
| Distance | 1.6 to 2.2 machine lengths | 1.6 to 2.4 machine lengths |
| View angle of the lens | 45 to 70 degrees | 45 to 70 degrees |

Each camera position is used with one webcam, and again with a second webcam 60 degrees farther around. The motor turns
up to 1.2 radians (69 degrees) to each side. The surroundings are plain, and the webcam is cheap: noise, blur and
unstable focus.

For each linkage of group A there is also a look-alike: the same bars, moved by gears, without a closed ring.

## Requirements

Each row is one thing the program must meet. An "answer" means that the program reports the machine as learned.

| What is measured | Requirement |
|---|---|
| Passive joints, in every run with an answer | at most 2 degrees wrong over the whole motion |
| Runs of group A with an answer | at least 8 of 10 |
| Look-alikes for which the program reports a ring | 0 |

Group B has no required number of answers. The errors of the directions and places of the bars are reported for both
groups, without a requirement.

## Results (2026-12-30)

The program gave an answer in 22 of the 40 runs with a ring. All 22 answers were right.

| What is measured | Requirement | One webcam | Two webcams |
|---|---|---|---|
| Runs of group A with an answer | at least 8 of 10 | **7 of 10** | **5 of 10** |
| Largest error of a passive joint, in all answers | at most 2 degrees | 0.77 degrees | 0.78 degrees |
| Bars in the wrong place, in all answers | no requirement | 0 | 0 |
| Runs of group B with an answer | no requirement | 3 of 10 | 7 of 10 |

The program reported no ring for any of the 10 look-alikes. It learned one of them completely and correctly, and was not
sure of the other nine.

In the answers, the direction of a bar was at most 2.31 degrees wrong, and its place at most 1.8% of the size of the machine.

The next table has all runs. The number after "learned" is the largest error of a passive joint in degrees. "Not learned"
means that the program said that it was not sure. Linkages 50 to 59 are group A, and 60 to 69 are group B.

| Linkage | One webcam | Two webcams |
|---|---|---|
| 50 | learned, 0.77 | not learned |
| 51 | learned, 0.35 | learned, 0.35 |
| 52 | not learned | not learned |
| 53 | learned, 0.77 | learned, 0.78 |
| 54 | not learned | not learned |
| 55 | learned, 0.12 | learned, 0.39 |
| 56 | learned, 0.17 | learned, 0.18 |
| 57 | not learned | not learned |
| 58 | learned, 0.31 | not learned |
| 59 | learned, 0.11 | learned, 0.23 |
| 60 | learned, 0.21 | learned, 0.41 |
| 61 | not learned | not learned |
| 62 | not learned | not learned |
| 63 | not learned | learned, 0.21 |
| 64 | 2 of 3 bars learned | not learned |
| 65 | 2 of 3 bars learned | learned, 0.30 |
| 66 | learned, 0.38 | learned, 0.37 |
| 67 | 2 of 3 bars learned | learned, 0.38 |
| 68 | not learned | learned, 0.14 |
| 69 | learned, 0.52 | learned, 0.23 |

The reasons that the program gave in the 18 runs without an answer: the surface is too plain to follow (9 runs), one part moves
in a way that the program does not understand (7), and the pictures do not show the lens well enough (2).

All numbers are in [four-bar-test-results.csv](four-bar-test-results.csv). A run took about 10 minutes (median) on 4
processors of a server.
