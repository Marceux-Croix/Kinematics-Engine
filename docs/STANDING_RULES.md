# Kinematics Engine Standing Rules

The program follows four rules: use only openly licensed material, do not tie the program to one arm or computer system,
never ask what kind of machine it is, and test in simulation first.

---

## SR-1: Only code with a free license (2026-12-27)

Every library, model file, dataset and code sample in the program must have a license that
allows free use and change, such as MIT, BSD or Apache 2.0.

- Not allowed: proprietary, leaked or decompiled code, software kits from a maker with
  restrictive terms, non-commercial licenses, share-alike licenses, and code with no license.
- Check the license before you add a library. Check the files of trained models and datasets
  separately from their code.
- You may write code from a published paper. Name the source in the code.

**Why:** everyone who gets the program may then use all of its parts.

## SR-2: Must work with any arm and any operating system (2026-12-28)

The core of the program must not know which arm it moves or which operating system it runs on.

- The core has no arm name, part size, number of joints (places where two parts move
  against each other) or motor language (protocol). A driver plugin, an add-on for one family
  of motors, holds everything about that family.
- macOS, Windows and Linux must all be supported from the first build. Code that is specific to one
  system goes behind an interface, in a module of its own.
- A test arm or a test machine is only a test case. It never sets a default in the core.

**Why:** the product is meant for any arm that has a driver, on any ordinary laptop.

## SR-4: No machine types (2026-12-29)

The program must learn a machine without being told what it is.

- You never select a type of machine, and the program never asks you to describe how it is built.
- One kind of help is allowed since 2026-12-30: after the program has learned the machine by itself, you may state how
  two axes lie to each other (parallel, at a right angle, or meeting). The program weighs this against the pictures and
  never requires it ([decision 0011](decisions/0011-evidence-from-outside-the-pictures.md)).
- There is no library of machine types, and no code that runs for only one type of machine.
- A value that fits only one kind of machine (one motor for each joint, rotating joints only,
  one chain of parts, a fixed number of joints) is an assumption. The program must find it from
  the data, or report that it cannot tell.
- The program also starts with no knowledge of a simulated machine. No screen shows the true
  description that the simulator uses.

**Why:** the goal is a program that works on a machine that nobody has thought of
([decision 0009](decisions/0009-any-machine-without-a-type.md)).

## SR-3: Simulation first, devices can be swapped (2026-12-28)

All development and tests run on a simulated arm and simulated cameras. To change from
simulated to real hardware, you change an option at program start, not the code.

- The program reaches motors and cameras only through the interfaces in the `device` crate
  (a package of Rust code). Only the part that starts the program names which version
  (backend), simulated or real, to use.
- The motors and the cameras can be changed independently.
- Every backend passes the shared interface tests in the `device` crate.
- The learning code never reads the true description of the machine that the simulator uses.

**Why:** work moves to a real arm only after everything works in simulation.
