# A moved camera

If somebody bumps the camera, the program notices it and finds the camera's new place. It must, because it calculates
everything from where the camera stands.

```mermaid
flowchart LR
  A[Background corners] --> B[Find them again]
  B --> C{Shifted}
  C -->|no| D[Go on]
  C -->|yes| E[New place]
```

## Notice that the camera moved

The program watches the background, which should not move.

**Problem.** A moved camera and a moved machine both change the picture. Only the background tells them apart.

**In:** the first picture, the pixels of the machine, and a new picture. **Out:** the camera stands, or the camera
moved.

1. **Select corners.** The program takes two sets of up to 80 clear corners, at least 25 pixels apart. The first set is
   where the machine was not seen to move. It serves when the machine is at the same position as before. The second set
   is at least 1/20 of the picture width away from everything that moved. It serves when the machine is somewhere else.
2. **Search for a large shift.** It compares very small copies of both pictures (1/16 of the size) and finds the shift
   that fits best, up to 192 pixels to each side.
3. **Find each corner.** It follows each corner from the first picture to the new one and back, with the
   [method for points](following-points.md#make-the-places-exact). It does this from the large shift and also from no
   shift. The way back must end within 0.7 pixels of the start, and both patches must be alike (above 0.8).
4. **Decide.** The first rule that fits decides:

The distances in this table and the 0.7 pixels above are for pictures up to 1280 pixels wide. They grow with wider
pictures: at 1920 pixels, all are 1.5 times as large. A change of focus shifts a larger picture by more pixels.

Each row is one rule and its result.

| Rule | Result |
|---|---|
| Too few corners are found again: fewer than 5, or fewer than a quarter | Moved or covered |
| At least 5 corners, and at least a quarter of all, moved by less than 1 pixel | Stands |
| The median shift is more than 2 pixels | Moved |
| Otherwise | Stands |

The second rule comes before the third because a person or a curtain can cover or move most of the background. The
camera still stands when a good part of the corners did not move.

For the second set, lost corners count for nothing, because the machine may cover them. Only the found ones decide.

Corners that shift more than twice in the pictures of the start position during learning are left out. They are on
something that moves by itself.

**When it fails.** The check with the first set needs at least 12 corners. In front of a plain wall there are fewer.

**Files:** `crates/vision/src/steady.rs`, `crates/vision/src/near.rs`

## During learning

A moved camera is treated as a new camera, so learning goes on.

**Problem.** Pictures from two camera places must not be mixed.

The program checks each time the machine is back at the start position after a move.

1. If a camera moved, the pictures since the last check do not count.
2. From now on, the camera counts as a new camera. The [calculation](calculation.md#several-cameras) finds its place, as
   for any other camera. The old pictures stay useful.
3. The program repeats the moves with one motor alone, so that the new camera sees every joint (a place where two parts
   move against each other).

**When it fails.** After more than 6 new places, or 6 disturbed looks at the start, learning ends: "a camera moves again
and again; fix it in place".

**Files:** `crates/learner/src/watcher.rs`, `crates/learner/src/routine.rs`

## After learning

You can ask the program to find the camera again.

The program checks every 2 seconds while the machine rests. Each time, it averages 3 pictures. It compares them with the
picture from the start of this rest, and compares the background with the first picture of learning. When 2 checks in a
row find a shift, you see: "The ... camera was moved or covered. The machine model is still good." The model describes
the machine and does not depend on the camera. Only the camera's place is wrong, and with it everything that the program
draws into the picture.

Press **Look again** to find the new place.

**In:** the learned machine, its points, and one new picture. **Out:** the camera's new place and direction (6 numbers).
The lens stays as learned.

1. The machine goes to the start position of learning. The program knows where each point is in space there.
2. It finds the learned points in the new picture.
3. It calculates the place of the camera from which the points appear where they are seen. It does this in three rounds.
   A point that is farther off than 200, then 20, then 2 pixels counts less than
   in plain least squares.
4. At least 10 points must be found, and the median distance must be at most 2 pixels.

   These distances grow with pictures wider than 1280 pixels, as in the check above.

**Success:** "The camera's new place is known."

**When it fails:** "The camera's new place was not found; learn the machine again".

**Files:** `crates/workbench/src/bumps.rs`, `crates/learner/src/look_again.rs`, `crates/estimator/src/relocate.rs`

Next: [the ends of the joints](joint-ends.md).
