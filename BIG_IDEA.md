# Kinematics Engine

**A program that watches an unknown robot arm through an ordinary webcam, moves
its motors carefully, and works out by itself how the arm is built and how far
it can move.**

## The problem

To put a robot's hand at a chosen point, software needs an exact description of
the robot: how long each part is, where each joint sits, which way it turns,
which motor drives it, and where it must stop. Without that description, the
software can turn motors but cannot say where the hand will go.

Many arms do not have a correct description. A student builds an arm from
printed parts, and each part comes out slightly different. A lab repairs an arm,
and the old description no longer fits. A maker of low-cost arms ships every
unit with the same description, although no two are assembled exactly alike. A
used arm arrives with its documents lost.

Today, people measure the arm by hand, write the description themselves, or move
every joint through its range one at a time. The most precise tools are laser
trackers, which are large and expensive measuring instruments. Research programs
that learn a robot from pictures tend to need special cameras, careful camera
setup, or a powerful graphics card.

## What using it is like

This is the finished program. Today the same steps work with simulated arms and simulated
webcams. Real ones can be connected, but nobody has tried that yet.

You plug in the arm and point one or two webcams at it. You do not measure
anything, and you do not tell the program where the cameras are. You confirm
that the area is clear and that you can reach the power switch.

Then you press one button. The arm makes very small moves, one motor at a time.
It moves, stops, and lets the camera look. On the screen, a skeleton slowly
appears on top of the live video of the arm. You can see whether the skeleton is
right, because it either lines up with the real arm or it does not. A stop
button is always there.

When the arm is learned, you drag its tip to a new place on the screen. A ghost
arm shows the planned move first. Then the real arm makes it. You can also save
the finished description and use it in other software.

On-screen controls move one joint at a time, or move the tip in a straight line.
When the arm is where you want it, you save that position as a step. Or you guide
the arm by hand and the program records what you did. A list of steps becomes a
routine: go here, close the gripper, wait, go there, repeat. You can change the
order, watch the ghost arm play the whole routine, and then run it.

If the program cannot see a part well, it says so in plain words and tells you
what would help, such as moving the camera or adding a sticker.

## The arm teaches the camera

The usual way to measure with a camera is to calibrate the camera first: find
the exact properties of its lens and its exact position. That takes time and
care, and one bump undoes it.

This project does not do that step. The program knows how far it turned each
motor. When a part turns by a known angle in front of a still camera, the
picture carries the same information as a camera moving around a still object.
So the program solves for the arm and the camera together, from the same
pictures.

The program looks only while the arm is still. An inexpensive webcam blurs and
lags when things move, but its picture of a still scene is good. Several still
pictures together are better again.

One limit comes from physics. A small arm close to the camera looks the same as
a large arm far away. The program can find shape and angles without help, but it
needs one known length before it can give sizes in millimeters.

## It says what it does not know

Every value the program learns carries a measure of how sure it is. A joint it
cannot see well is marked as unknown, with the reason. A wrong description that
looks confident is worse than none, because someone will move a machine with it.

The same caution controls motion. One small, separate part of the program is the
only part that can move the motors, and it checks every request against strict
limits. Everything else can only ask. A planned move stays above the lowest
place that the arm reached while it learned, and out of the boxes that you mark.
This is not certified safety equipment: a physical power switch is
required, and nobody should be within reach while the arm learns.

## How it runs

It is designed for an ordinary laptop, and it needs no internet connection after
it is installed. The goal is to learn a six-joint arm in 15 minutes or less.
In the last test, a simulated arm typically took 12 minutes with one webcam
and 17 with two, and up to 43 minutes in a difficult place. No real arm has been learned yet.

"Any arm" has one condition. Each family of motors speaks its own language, so
each family needs a small add-on that translates.

## Where this goes

The goal is a system that plugs into any powered machine, of any shape, with any
kind of sensor, actuator or emitter, and learns to operate it. Build the hardware,
plug this in, and the machine finds out how its own body works, as a baby does. A
humanoid robot is one such body. A machine on a factory floor is another. This is the
goal and not the present state: so far the program has learned only simulated machines,
and robot arms are the only kind that it learns well.

The way there goes in steps, and each step adds one new difficulty. Small desktop
arms come first. Next come linkages, where one motor moves several connected parts,
and then hands, where the parts are small and hide one another.

Later, the same webcams also look at the space around the arm. Put some blocks on a
table, and the arm can stack them. After that, you do a task, the arm watches, and
it does the same its own way.
