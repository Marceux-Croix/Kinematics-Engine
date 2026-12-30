# The program needs no graphics card

The program does all its calculation on the main processor, so a computer needs no graphics card to run it. It
followed the same number of spots on two computers without one: Linux (Intel Xeon) and Windows (AMD EPYC).

This covers following spots in the pictures, working out how the machine is built, planning moves and safety. The web
browser draws the window with whatever graphics the computer has, and the program reads nothing back from it.

The same learning tests pass on macOS (Apple), Linux and Windows. A later Windows run could not start the neural
network spot follower; see [the Windows check](p4-windows.md).

No run was made on computers with graphics cards from the different makers. The program does not calculate on a
graphics card, so there is nothing to compare there.

## Reproduce

The test `nothing_calculates_on_a_graphics_card` checks that the program stays this way:

    cargo test -p workbench --test boundaries
