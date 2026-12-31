# Learning

The robot finds out its own shape: it moves, and the webcams watch. Today this works with simulated robots and webcams.

## What happens

1. **The robot moves one motor at a time**, a little to each side. After each move it stands still while the webcams take
   pictures. A cheap webcam gives sharp pictures only of things that stand still.
2. **The program calculates the joints.** It finds where each joint is and in which direction it turns, and where each webcam
   stands. If a joint is not certain, the robot makes more moves.
3. **The robot finds the end of each joint's movement.** It turns the joint slowly and with little force until something stops
   it.

You can watch the 3D model grow. You can drive the robot when learning is complete.

| An arm | A robot hand |
|---|---|
| ![The 3D model of an arm while it is learned](../images/film/learn-arm-3d.gif) | ![A robot hand while it is learned](../images/film/learn-hand.gif) |

**Left:** the program first knows only two parts, in transparent orange, because it is not sure of them. Then it finds all parts of
the arm. **Right:** the blue lines are the finger parts that the program has found so far. Some are still wrong while the
learning goes on.

## When a joint stays unknown

The program learns as much as it can by itself. If a joint stays unknown, or is not exact enough, you can help. This is
optional. The **Model** screen shows one advice, for example to look at one joint again. **More ways to help** has all
the others:

| Help | What you do |
|---|---|
| Look again at a joint | Make sure that the area is clear. The robot moves that joint again, and the webcams watch |
| Touch the table | Check that only the table is near the robot, that nobody is near it, and that you can reach its power switch. The robot touches the table gently with its tip, in several places |
| Measure a length | Measure the distance between the center lines of two joints with a ruler, and enter it |
| Say how two axes lie | Choose parallel, right angle or axes meet. Do this only if you know it from how the robot was made |
| Touch a fixed mark | Put a small mark on the table. Bring the same spot of the robot to it from two or more directions; five is better |

The program first tries by itself and only then asks you for facts. The touches of the table were tested **in
simulation only**, and they make the model [only a little more exact](../methods/touches.md#test). If the program
does not know how low the robot can safely go, if you marked boxes, or if too few touches come, it says why and
changes nothing. Stop ends the touches at once.

The window lists the extra facts and whether each one fits. A fact that does not fit is not used. You can remove
each one. The [method](../methods/outside-evidence.md) shows how the program uses these facts.

## Where to put the webcam

One webcam is the minimum. **Use two if you can.** In the last test, the program learned the whole arm in all 20 runs with two webcams
and in 16 of 20 with one. A robot hand needs two, because the fingers hide each other. The two webcams can be
[of different kinds](../trials/two-different-webcams.md).

- Put the webcam **at most two robot lengths away**, a little higher than the robot.
- Use a webcam with **1920 x 1080 pixels**. With one webcam of 1280 x 720 pixels, the program misses a joint more often. A 4K
  webcam [hardly helps](../trials/large-picture-test.md).
- Put the second webcam about **60 degrees around the robot** from the first. All tests with two webcams did this.
- The picture must show the **whole robot**, also when it stretches out.
- Keep the webcam still. If somebody moves it while the robot learns, the program notices this and repeats the single moves
  from the new position. If somebody moves it after learning, press **Look again**. The robot goes back to its first
  position, and the program calculates where the webcam now stands.
- People, screens and curtains behind the robot may move.

![A good place for the webcam: at most two robot lengths away, and higher than the robot so that it looks down](../images/webcam-place.svg)

In the tests, this is where the program learned the most joints. The [report](../trials/scene-trial-findings.md) shows every
camera position that was tried.

## Messages

When the program is not sure of a joint, it gives the reason.

| Message | What helps |
|---|---|
| The surface is too plain to follow; add a sticker or a few pen marks | Put a small sticker on the part, or print the sticker sheet from the program. This message is most frequent for the last joint of a smooth white arm |
| The motion is too small to tell whether this part turns or slides | Give the part more space to move |
| The camera is too far away to tell near from far | Move the webcam closer |
| This part is too small or too plain in the picture; move the camera closer, use larger pictures or add a sticker | Move the webcam closer, use one with 1920 x 1080 pixels, or put a small sticker on the part |
| One camera cannot tell how large and how far away this part is; add a second camera | The machine has several arms or fingers. Add a second webcam that sees this one too |
| Two answers fit equally well; move the camera to the side | Move the webcam to the side, then press **Learn again** |
| The pictures do not show the lens well enough | Let more joints move, or add a second webcam |
| The camera sees nothing move with this motor | The motor moves something inside the machine. You do not need to do anything |
| One part moves in a way that the program does not understand yet | The program cannot learn this part |
| A camera moves again and again; fix it in place | Attach the webcam firmly |

These messages come only from a robot with motors that count their steps and have no sensor.

| Message | What helps |
|---|---|
| The motors only count their steps, and the count began again | Wait for the look at the pictures, or press **Check the start position** |
| This saved model has no pictures of the start position | Learn again, or confirm that the robot stands exactly where the learning began |
| The machine does not stand in its start position | Switch the motors off, turn the named motor back by hand by the given angle, and start again |
| The machine stands a little beside its start position | Press **Check the start position**. The robot goes there slowly |
| The camera does not stand where it stood during the learning | Put the webcam back and look again, or learn again |
| Lost steps were seen in the pictures and corrected | Lower the speed or the load, or look for something in the way |
| Probably a motor lost steps, and the pictures do not show well enough where it stands now | Learn again, or put the robot in its start position by hand and start again |

## How long it takes

An arm in front of a plain background needs about 8 minutes on a computer with 4 processor cores. In front of a busy background
it typically needs 12 minutes with one webcam and 17 with two, and up to about 40 in a difficult place. A robot hand needs 24
minutes to more than three hours. See the
[measured times](results.md#time-to-learn).
