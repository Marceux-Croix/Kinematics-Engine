# Driving

After the robot has learned its shape, you can move it with the mouse.

![The Drive screen](../images/film/window-drive.jpg)

- **Drag the ball** in the 3D view to move the tip of the robot. **Drag a part** to turn its joint.
- **Click a point** in a camera picture to send the tip to that point.
- A **transparent copy** of the robot shows each move before the robot makes it.
- The **ring** around a joint shows how far the joint can turn. The dot on the ring shows its present position.
- **Buttons and sliders** opens the controls for single joints, for straight moves of the tip and for the gripper. Pumps, heaters
  and sensors of the machine are in **Other outputs and inputs**.

The program plans each move so that the robot does not touch itself, go below the lowest place that it reached while it
learned, enter a box that you marked, or turn a joint past its range. Other space that the robot has not visited is not
blocked. If it cannot reach a point, it tells you why.

**Motors without a position sensor.** If a motor only counts its steps, the robot goes to its start position now and then,
looks for lost steps, and comes back. The window says so 5 seconds before. Press **Stop** if it must not. After a new start with a
saved model, the program first checks in the pictures that the robot stands where its learning began. See
[steppers without a position sensor](real-motors.md#steppers-without-a-position-sensor).

## The 3D model

![The Model screen](../images/film/window-model.jpg)

The Model screen lists each joint, how far it turns, and how exact the result is.

**Set the size.** In a picture, a small robot nearby looks the same as a large robot far away. The program therefore needs one
measurement from you. Measure the distance between two joints with a ruler and type it in. All sizes are then in
millimeters.

**Weigh the parts.** A camera cannot see weight, but a motor can feel it. After the learning, and once the size is set,
the screen has the row **Weigh the parts**. It asks first that the area is clear. Then the robot moves each joint,
slowly and with low force, and each result shows as it comes. Stop ends it at once.

- With motors that report electrical power, the result is in grams.
- With motors that report only load, enter a known weight first. The program asks you to fasten it near the tip, waits
  until you say **The weight is on**, and later until you say **The weight is off**. Without a known weight, the result
  is only in proportion, and the model gets no weights.
- With motors that report neither, the program refuses.

At the end, each part has an estimated weight with its usual error, marked as an estimate or as only a guess. The
saved model files then hold the weights. A new size or a new learning run removes them. **This was tested in
simulation only. How accurate it is on a real arm is not known.** See [the method](../methods/part-weights.md).

**Save the model** to use it in other robot software. The program writes two common formats: URDF, and MJCF for the
MuJoCo simulator. When the model has solid shapes, URDF comes as a ZIP file with the shapes in it. Unpack it first.
