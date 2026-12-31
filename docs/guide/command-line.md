# Command line

You can control the program by typing commands in a terminal instead of clicking in its window. The command is called
`arm`. It talks to a **workbench**, the main part of the program, which must already be running, and it can do what the
window does.

```bash
cargo run -p cli -- status                      # show what the robot does now
# A joint is a place where two parts move against each other. The tip is the end of the arm.
cargo run -p cli -- area-is-clear               # unlock the motors. Check first that nobody is near the robot
cargo run -p cli -- learn                       # start learning
cargo run -p cli -- joint 2 45                  # turn joint 2 to 45 degrees
cargo run -p cli -- tip 0.2 0.1 0.3             # move the tip to x, y, z in the units of the model
cargo run -p cli -- length 2 3 140              # set the size: joints 2 and 3 are 140 mm apart
cargo run -p cli -- devices                     # list pumps, heaters and sensors
cargo run -p cli -- export arm.urdf             # save the model. Use arm.xml for MuJoCo
cargo run -p cli -- stop                        # stop the robot
cargo run -p cli -- cameras                     # list the webcams. No workbench is needed
```

The model is the learned description of the robot's parts and joints. `cargo run -p cli -- --help` lists all commands.

## Control it from other software

Your own programs can send the same commands. Send them to the workbench as JSON (a common text format):

```bash
curl -X POST http://localhost:8740/api/command \
  -H 'content-type: application/json' -d '{"type":"stop"}'
```

The workbench accepts connections only from the same computer. The file
[`crates/protocol/src/lib.rs`](../../crates/protocol/src/lib.rs) defines all messages.

## Help with a joint that stays unknown

The program learns by itself first. When a joint stays unknown or not exact enough, you can help. All of this is
optional. The answer of `GET /api/hello` has a field `helps`. It says whether the helps can be used, lists your facts
with a verdict on each one, and gives one advice on what to do next. Joints are numbered from zero. Each row is one
command.

| Command | What it does |
|---|---|
| `{"type":"look_at_joint","joint":2}` | Goes back to the start position on a planned way, then moves and films this joint again. It moves motors, so confirm the area first |
| `{"type":"touch_table","only_the_table_is_near":true}` | Touches the table gently with the tip, in several places, at low speed and torque. It moves motors, so confirm the area first, and send `true` only when only the table is near the machine. Stop ends it |
| `{"type":"weigh_parts","area_is_clear":true,"known_grams":100}` | [Weighs the parts](../methods/part-weights.md#in-the-program). It moves motors. `known_grams` is optional, for motors that report only load |
| `{"type":"weight_is_fastened","on":true}` | Says that the known weight is on (`true`) or off (`false`), when the program waits for it |
| `{"type":"add_length","joints":[0,1],"millimeters":120,"error":1}` | A measured distance between two joint axes. `error` is optional (1 mm) |
| `{"type":"add_relation","joints":[1,2],"relation":"parallel"}` | `parallel`, `right_angle` or `meeting`. `tolerance` is optional |
| `{"type":"add_touch","joint":2}` | Records where the motors are as a touch of a new mark. Guide or drive the machine there first |
| `{"type":"add_touch","joint":2,"mark":3}` | A further touch of the same mark, with another position of the machine |
| `{"type":"remove_fact","id":3}` | Removes one fact |

After each change of the facts, the program calculates the machine again. It moves nothing. A fact that does not fit
stays in the list and is not used. See [facts from outside the pictures](../methods/outside-evidence.md).

A new learning run removes all facts, because they belong to the earlier model.

The state report has a field `job` while the machine moves on its own: `{"kind":"learning"}`,
`{"kind":"look_at_joint","joint":2}`, `{"kind":"touch_table"}` or `{"kind":"weigh_parts","joint":2,"ask":null}`. `ask`
is `true` or `false` while a weighing waits for the known weight to go on or off. The answer of `GET /api/hello` has a
field `weighing` with the results.

The weighing was tested in simulation only, and its accuracy on a real arm is not known. To try it with a simulated
arm, `--sim-readings` sets what the simulated motors report: `load` (the usual), `cheap-load`, `servo-power`,
`stepper-power` or `none`. A simulated arm cannot carry the known weight, so use a power setting to get grams.

`--sim-readings steps` turns the simulated motors into steppers without a position sensor, which only count their steps.
`steps:<motor>:<goal>:<cycles>` makes one of them lose that many cycles of 4 steps at the goal with that number ([lost steps](../methods/lost-steps.md)).

The touches of the table were tested in simulation only, and the measured
[gain is small](../methods/touches.md#test). To try them with a simulated arm, start the workbench with
`--sim-table`, which puts the arm on a table.

## Keep the learned model

Without the option `--keep`, the program learns again after each start. With it, the learned model, the recording of the
learning and your facts stay in one file:

```bash
cargo run --release -p workbench -- --keep machine.json
```

For most machines, the program does not check after a start whether the machine or a camera moved meanwhile. Learn again if
one of them did.

A machine with motors that only count their steps is checked, because their count begins again with the power. The file then
also holds the first picture of each camera. The machine is not driven until its start position is
[confirmed](../methods/lost-steps.md#check-the-start-position-after-power-on). The state report has a field `start_check`
with the reason until then.

| Command | What it does |
|---|---|
| `arm check-start` or `{"type":"check_start"}` | Compares the pictures with the start position. When `start_check` has `"moves":true`, the machine goes there first |
| `arm stands-at-start` or `{"type":"stands_at_start","it_stands_there":true}` | A person confirms that the machine stands exactly where the learning began |

## Write a plugin

A plugin is an add-on that gives the program a new ability. This command makes a new plugin from a template, builds it and runs its test:

```bash
cargo run -p cli -- new-plugin tracker my-tracker
```

Each row is one type of plugin that the command can make.

| Type | What the plugin does |
|---|---|
| `exporter` | Saves the 3D model in another format |
| `explorer` | Chooses the next learning move |
| `tracker` | Follows points in the pictures |
| `driver` | Connects a family of motors |

Most plugins run in a sandbox (a closed box inside the computer): they cannot reach the motors or your files. A driver, or a
plugin that is a program of its own, runs outside the sandbox, so it starts only after you allow it. You can replace a plugin while the program runs. See the
[plugin interface](../PLUGINS.md).

To test a plugin with a recorded session (the saved record of one run of the program):

```bash
cargo run -p plugins --bin replay -- sessions/<session> plugins/<plugin>
```
