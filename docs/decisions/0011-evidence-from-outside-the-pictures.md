# Decision 0011: Facts from outside the pictures count as evidence

**Status:** Accepted (2026-12-30)
**Related:** changes point 1 of [decision 0009](0009-any-machine-without-a-type.md) and the standing rule on no
machine types (SR-4), only as far as written here; the method is in
[facts from outside the pictures](../methods/outside-evidence.md)

---

## Decision

1. **Facts from outside the pictures may improve a learned machine.** A fact is a length between two axes, a mark or a
   flat surface that the tip touched in several positions, or an optional relation between two axes: parallel, at a
   right angle, or meeting. An axis is the line that a joint turns about. The program first tries to collect contacts
   by itself. You may help when that fails.
2. **Relations are the only change to decision 0009.** Its point 1 says that you never describe how the machine is
   built. After learning, you may now state how two axes lie to each other. All other parts of decision 0009 stay as
   they are.
3. **A fact is evidence, never an order.** The program weighs it against the pictures. A fact that contradicts them is
   left out, and the program says so and by how much.
4. **The program never requires a fact from you.** It always learns by itself first, and it works without any help.
5. **There are still no machine types.** The program does not ask for a type, does not hold a library of types, and
   does not guess a relation from a type.

## Context

On a plain surface, the followed points slip in a similar way in many pictures. Some joints then stay in doubt, also
after more moves. A person with a ruler can often measure in a minute what the pictures do not show.

## Options considered

- **No help at all.** Not chosen: a joint in doubt would stay in doubt although a simple measurement can settle it.
- **A typed value replaces the learned one.** Not chosen: one typing error would bend the whole machine, and nothing
  would show it.
- **You select a machine type, which brings its relations with it.** Not chosen: this is the library of types that
  decision 0009 rules out.
- **Facts as extra evidence, each with its error.** Chosen.

## Consequences

- The limits for a learned joint stay the same. A fact can end a doubt only for a joint whose axis it really holds.
- A wrong fact that the pictures cannot contradict is used. This can happen with a joint that the camera hardly sees.
- A screen that asks for facts must make clear that they are optional.
