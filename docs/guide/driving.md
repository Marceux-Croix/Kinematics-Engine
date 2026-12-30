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

## The 3D model

![The Model screen](../images/film/window-model.jpg)

The Model screen lists each joint, how far it turns, and how exact the result is.

**Set the size.** In a picture, a small robot nearby looks the same as a large robot far away. The program therefore needs one
measurement from you. Measure the distance between two joints with a ruler and type it in. All sizes are then in
millimeters.

**Save the model** to use it in other robot software. The program writes two common formats: URDF, and MJCF for the
MuJoCo simulator. When the model has solid shapes, URDF comes as a ZIP file with the shapes in it. Unpack it first.
