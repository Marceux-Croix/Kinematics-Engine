# Test: does a 4K webcam help?

**A little, and only a good one** (2026-12-31). A sharp 4K webcam made the arm more exact, and it learned the whole
arm in 17 of 20 runs instead of 16, which can be chance. A cheap 4K webcam gave nothing. A second webcam helps much more: two webcams with 1920 x 1080 pixels learned the
whole arm in all 20 runs at the same positions.

A picture of a 4K webcam has 3840 x 2160 pixels, four times as many as one of 1920 x 1080. But more pixels do not always show more:

- **Sharp:** each small pixel is as sharp and as free of noise as a pixel of the usual simulated webcam. This is an
  expensive 4K webcam in good light.
- **Soft:** the lens and the light are those of a cheap webcam. The lens blurs the same part of the scene as before, and each
  small pixel gets less light and has more noise. This is a cheap 4K webcam.

## Result

One webcam at each of the 20 recommended camera positions of the [sixth final test](scene-trial-exam-6.md), with three
robot arms. The webcam with 1920 pixels is a soft one too. The errors are medians over the 15 positions at which all three
webcams learned the whole arm, so they compare the same runs. The tip error is a share of the arm's length.

| | 1920 x 1080 | 4K, sharp | 4K, soft |
|---|---|---|---|
| Runs with all six joints learned | 16 of 20 | 17 of 20 | 16 of 20 |
| Wrong joints | 0 | 0 | 0 |
| Median axis error | 0.18 degrees | 0.12 degrees | 0.20 degrees |
| Median error of the last joint | 0.50 degrees | 0.57 degrees | 0.66 degrees |
| Median tip error | 0.14% | 0.10% | 0.12% |

- **What a sharp 4K webcam does not cure.** The runs that stay incomplete are of the same kind as with 1920 pixels: the
  smooth white CR10 arm, where the program says that the surface is too plain to follow. More pixels of a plain surface show no more
  marks.
- **It takes longer.** The program has more pixels to work through. This test cannot say how much longer a real run
  takes, because the simulator needs most of the time to draw such large pictures.

**What we recommend:** two webcams with 1920 x 1080 pixels, and a sticker on smooth parts. If you have a 4K webcam already, it
works too.

The program asks a real webcam for at most 1920 x 1080 pixels. So a real 4K webcam gives the result of the first
column today.

## Every run

Each cell gives the joints learned (of 6) and the median axis error in degrees. "-" means that no joint was learned.

| Test run | Arm | Background | 1920 x 1080 | 4K, sharp | 4K, soft |
|---|---|---|---|---|---|
| 1301 | TM12 | plants | 6, 0.18 | 6, 0.06 | 6, 0.11 |
| 1302 | SO-101 | screens | 6, 0.14 | 6, 0.11 | 6, 0.26 |
| 1303 | CR10 | posters | 6, 0.34 | 6, 0.31 | 6, 0.65 |
| 1304 | TM12 | kitchen | 6, 0.40 | 6, 0.15 | 6, 0.23 |
| 1305 | SO-101 | brick | 6, 0.14 | 6, 0.15 | 6, 0.30 |
| 1306 | CR10 | workshop | 6, 0.49 | 6, 0.16 | 6, 0.47 |
| 1307 | TM12 | plants | 6, 0.36 | 6, 0.12 | 6, 0.18 |
| 1308 | SO-101 | lab | 6, 0.18 | 6, 0.27 | 3, 0.66 |
| 1309 | CR10 | window | 4, 0.83 | 4, 1.49 | 0, - |
| 1310 | TM12 | tiles | 6, 0.05 | 6, 0.06 | 6, 0.16 |
| 1311 | SO-101 | carpet | 6, 0.05 | 6, 0.08 | 6, 0.20 |
| 1312 | CR10 | workbench | 4, 1.19 | 5, 1.14 | 4, 1.56 |
| 1313 | TM12 | workshop | 6, 0.03 | 6, 0.05 | 6, 0.17 |
| 1314 | SO-101 | posters | 6, 0.16 | 6, 0.17 | 6, 0.66 |
| 1315 | CR10 | screens | 6, 0.19 | 6, 0.16 | 6, 0.43 |
| 1316 | TM12 | bookshelf | 6, 0.40 | 6, 0.10 | 6, 0.12 |
| 1317 | SO-101 | curtain | 6, 0.13 | 6, 0.12 | 6, 0.13 |
| 1318 | CR10 | carpet | 4, 0.37 | 4, 1.28 | 6, 0.73 |
| 1319 | TM12 | windows | 6, 0.19 | 6, 0.09 | 6, 0.14 |
| 1320 | SO-101 | bookshelf | 0, - | 6, 0.28 | 0, - |

The runs with 1920 pixels are the recordings of the sixth final test, calculated again with the program version of the 4K runs or a slightly
newer one. The version of the sixth test itself also learned 16 of 20. The 4K values are in `large-picture-test-results.csv`.

## Reproduce

    NEURAL=models/locotrack WIDTH=3840 \
      cargo run --release -p learner --example scene_trial -- <arm> <scene> <direction> <height> <distance> <view> <seed>

Add `SOFT=1` for the cheap webcam. The words of each run are in the results file.
