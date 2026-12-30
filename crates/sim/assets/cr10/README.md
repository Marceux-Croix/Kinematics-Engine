# Shape of the Dobot CR10 arm

This folder holds the outer shape of the CR10 robot arm by Dobot. The simulator uses it to draw the
arm that the program practices on.

`links.bin` holds the shape of each link (rigid part between joints), with less detail so that the
file is smaller (made with `../make_links.py`). The source is
<https://github.com/Dobot-Arm/DOBOT_6Axis_ROS2_V4>, version
`7807ef8fb31e8f86a76cd474a4a9cddffef6eca9`, folder `dobot_rviz`. Its license is MIT
(see `LICENSE`).

Changes: the coordinates were rounded to 0.1 mm, and the color was set to white plastic.
