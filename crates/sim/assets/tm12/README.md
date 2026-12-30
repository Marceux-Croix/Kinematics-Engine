# Shape of the Techman TM12 arm

This folder holds the outer shape of the TM12 robot arm by Techman Robot. The simulator uses it to
draw the arm that the program practices on.

`links.bin` holds the shape of each link (rigid part between joints), with less detail so that the
file is smaller (made with `../make_links_obj.py`). The source is <https://github.com/TechmanRobotInc/TM_Cobots_ROS2_Description>, version
`d425edc2fc39efe4a816e649d88408879dcf8930`, folder
`tm_description/cobot/tm12_description`. Its license is BSD 3-Clause (see `LICENSE`,
and `package.xml` of that folder).

The shape files are in `meshes/tm12/visual`, one for each link, base first: `tm12-base`,
`tmr_750w_01`, `tm12-arm1`, `tm12-arm2`, `tmr_100w_01`, `tmr_100w_02` and `tmr_ee`.

The command that made the file:

    make_links_obj.py <meshes/tm12/visual> 4 links.bin <the seven names>

The places, directions, ranges and masses of the joints (where two parts move against each other) in `../../src/tm12.rs` are from
`xacro/macro.tm12-nominal.urdf.xacro`.

## Start pose

The start pose is the set of joint angles at which a test run begins. It is chosen so that the
cameras see the arm and the arm does not hit the table. The maker's named poses do
not fit the camera tests: in `home` (all joints zero) the upright arm does not fit in the pictures
of the near cameras, and from `ready1`, `ready2` and `ready3` a gripper can reach the table. The
start pose follows these rules:

1. It has the shape of the CR10's start pose: only the shoulder and the elbow are bent, both the
   same way.
2. With the gripper, every joint can turn about 29 degrees (0.5 radians) in every mix of
   directions and the arm stays off the table.
3. At each of the four nearest camera positions of `docs/trials/scene-trial.md` (distance 1.3), at
   least as large a share of the corners of the shape is in the picture as for the CR10 with its
   gripper.

The CR10's own angles (0.5 and 0.5 radians, 29 degrees each) do not meet rule 3. Their mirror image,
-0.5 and -0.5, meets all three rules: `[0, -0.5, -0.5, 0, 0, 0]`. The tests check rules 2 and 3.

The colors are those of the maker's material files (`.mtl`). The robot description can also paint the whole
arm in one chosen display color; that choice is not used.

Changes: the coordinates were rounded to 4 mm.
