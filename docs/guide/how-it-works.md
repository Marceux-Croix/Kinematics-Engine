# How it works

## A robot can calibrate the camera

Usually you calibrate a camera before you measure with it: you find the exact properties of its lens and its exact position.
This program does not need that step, because it knows how far it turned each motor.

![A camera that moves around a part sees the same pictures as a still camera in front of a turning part](../images/arm-teaches-camera.svg)

When a part turns 32 degrees in front of a still camera, the picture is the same as when the camera moves 32 degrees around
the part. Pictures from different sides show the depth of an object, as two eyes do. So the turning robot gives the program
the views that it needs. From them it calculates three things together: the shape of the robot, the position of the camera
and the properties of the lens.

## The four steps

![It moves one motor, follows points, calculates the shape and checks its answer](../images/how-it-works.svg)

### 1. Move one motor

The robot makes a small move and stops. Then the webcam takes several pictures. A cheap webcam blurs things that move, but it
gives a sharp picture of things that stand still.

### 2. Follow points

The program selects some hundred points on the surface of the robot, for example corners and edges. It finds the same points again in
each new picture. A small neural network, [LocoTrack](../decisions/0010-locotrack-follows-the-points.md), finds the approximate
position of each point, and a second calculation makes it exact. Things that change while the robot stands still, such as a screen
behind it, are ignored.

### 3. Calculate the shape

First the program finds the order of the parts. On a robot arm, the motor at the base moves every part, and the last motor moves only
the hand. So the motors that move a point show on which part it is. In the same way the program finds the fingers of a hand, or
several parts that one motor moves.

Then it calculates the numbers: where each joint is, in which direction it turns, and where the camera stands. It changes these numbers
step by step until a robot with these numbers would give the pictures that the camera took.

### 4. Check the answer

Sometimes a wrong answer explains the pictures almost as well as the right one. The program therefore checks each joint:

- It calculates the joint again from only a part of the pictures. If the direction changes by more than 3 degrees, the joint counts as
  not learned.
- It looks for a different robot that explains the pictures equally well. If there is one, the robot moves to a position where the two
  answers would look different.
- It tests whether a part that seems to turn could also be a part that slides.

These checks are good, but not perfect. In the [last test](results.md) no joint that passed them was wrong in the 30 runs with two
webcams. In the 60 runs with one webcam, one was wrong, by 16 degrees. The cause is corrected since.

## What a camera cannot show

- **Size.** A small robot nearby looks the same as a large one far away. You measure one length with a ruler, and the program then
  gives all sizes in millimeters.
- **Smooth round parts.** When a plain cylinder turns about its own axis, the picture does not change. A sticker on the part solves this.
- **Machines on which every part slides.** Without a part that turns, the program cannot calculate the lens.

The [methods pages](../methods/README.md) explain every step with its formulas and limits.
