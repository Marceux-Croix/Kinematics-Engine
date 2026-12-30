# Shape of the SO-101 arm

This folder holds the outer shape of the SO-101 robot arm by TheRobotStudio. The simulator uses it
to draw the arm that the program practices on.

`links.bin` holds the shape of each link (rigid part between joints), with less detail so that the
file is smaller (made with `../make_links.py`). The source is <https://github.com/TheRobotStudio/SO-ARM100>, version
`141aea7bcac2744d92998e30268c413202a56f96`, folder `Simulation/SO101`. Its license is
Apache 2.0 (see `LICENSE`).

Changes: points closer than 0.6 mm were merged, all pieces of a link were joined, and the colors
were set to those of a printed black arm with one white finger.
