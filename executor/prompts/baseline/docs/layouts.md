# Layouts: where things start

## 1. The regime

`task.yaml` `layouts.regime` says how an episode's starting arrangement is made.

**`generated`.** Every seed is a draw, seed 0 included. The same seed always gives the same
arrangement. For each free part, in its `layouts.domains` entry:

- **stance**: the part starts in its declared resting orientation, given as `stance.quat_wxyz` of
  its object frame in `world`. With no stance, the object frame is aligned with `world` (the
  orientation it has in the assembly). A stance turned 90 deg about y lays the part on its side.
- **flip** (`free`): by a coin, the part is turned by its proved half-turn whose axis lies in the
  table plane. That is a symmetry of the part: the flipped part occupies the same space, but its
  faces have swapped sides.
- **yaw** (`free`): a uniform turn about the vertical.
- **place**: the part rests on the table top, drawn uniformly where its whole footprint fits
  inside its region (`layouts.regions`, rectangles in `world` on the table top). It keeps
  `constraints.clearance_m` from the parts already placed.

The orientations a part can start in are therefore its stance, flipped or not, at any yaw, which
is rarely the orientation its seat needs. Turning it is part of your task.

**`fixed_with_seeded_jitter`.** Each free part starts at its pose in the fixed layout
(`layouts/<name>.json`), moved by a draw from its `layouts.jitter` range. Seed 0 is the fixed
layout exactly.

## 2. Static, free and fixtures

- `layouts.static` is the assembly's fixture (`base1`). It stands at its fixed pose in every
  episode, is kinematic (no contact moves it), and is the reference the target is judged against.
  The fixed layout file gives its pose.
- `layouts.free` lists the parts the planner moves.
- `layouts.fixtures_held` lists the cell's fixtures and their poses. They are fixed to the table
  for every episode, and their geometry and function are in the environment declaration
  (`contents`, `kind: fixture`). The task does not say which part uses a fixture, in what
  orientation, or at which step.
- `layouts.regions` names areas on the table: where the parts start (`staging`), where they are
  assembled (`assembly`), and free space around the fixture (`reorient`).

## 3. Resetting in the lab

`lab__reset_scene(seed)` puts the cell into the arrangement an episode with that seed would
start from: parts placed, arm at the home pose, gripper open. Its result lists each drawn part's
yaw, flip and footprint. Use many seeds to see the starts your planner will meet.
`lab__checkpoint` / `lab__restore` keep and bring back any arrangement you make yourself. Your
session starts in the arrangement of `layouts.opening_seed`.

## 4. Reading the arrangement at run time

The planner reads where things are from the pose channel (`docs/robot.md` §4), each time it
needs them, with the arm at rest when precision matters: the parts, `base1` and the fixtures are
all on it. Never read them from a layout file or a literal pose: the referee runs seeds you have
not seen.
