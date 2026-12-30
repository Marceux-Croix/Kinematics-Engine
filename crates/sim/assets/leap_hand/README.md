# Shape of the LEAP Hand

This folder holds the outer shape of the right LEAP Hand, a robot hand. The simulator uses it to
draw the hand that the program practices on.

`links.bin` holds the shape of each rigid part, with less detail so that the file is smaller (made
with `../make_links_mjcf.py`). The source is
<https://github.com/google-deepmind/mujoco_menagerie>, version
`0b8773ab17a2472e819ac366cd9f73d4df352435`, folder `leap_hand`, file `right_hand.xml`.
Its license is MIT (see `LICENSE`).

Changes: points closer than 1.5 mm were merged, all visible pieces of a part were joined, the
white fingertips were grown by 1.2 mm so that the piece under them does not show through, and the
colors are the two materials of the model, black and white. The places of the joints (where two
parts move against each other), their ranges and the masses in `../../src/leap_hand.rs` are those of
the model.
