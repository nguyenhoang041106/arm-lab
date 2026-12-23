# How it works

This page explains the ideas behind Arm Lab in plain language, then lists
questions an interviewer might ask about it.

## The shape of the program

All the robot maths lives in `src/core/` and knows nothing about the screen. The
page in `src/ui/` asks it questions ("where is the tool for these joint angles?",
"is this move safe?") and draws the answers. That split is why the maths can be
tested without a browser.

## Forward kinematics: joints to tool pose

A *pose* is a position plus an orientation. Each joint is described by four
numbers, the Denavit-Hartenberg (DH) parameters: turn about the joint axis
(theta), slide along it (d), slide to the next axis (a) and twist to line up with
it (alpha). Each row gives a small transform. Multiplying the six in order gives
the pose of the wrist flange, and a fixed 80 mm offset gives the grip point.

The Safety tab shows the live DH table. Code: `src/core/robot.js`.

## Inverse kinematics: tool pose to joints

The last three axes of this arm cross at one point, the *wrist centre*. That
splits one hard problem into two easier ones.

1. **Position.** The wrist centre is fixed by the target: step back from the grip
   point along the tool axis by 152 mm (72 mm wrist to flange plus 80 mm tool).
2. **Joint 1** turns the arm to face that point, or faces away and reaches over
   backwards. Two choices.
3. **Joints 2 and 3** form a flat two-link triangle. The law of cosines gives the
   elbow angle, which can bend either way. Two choices.
4. **Joints 4, 5, 6** must supply whatever orientation is still missing. They can
   do it with joint 5 bent one way, or the other way with joints 4 and 6 turned
   half a revolution. Two choices.

2 x 2 x 2 = 8 solutions. (With the wrist centre exactly above joint 1's axis,
joint 1 can take any angle; the app then tries a range of them.) Some break a joint limit, and the app says which. Among
the rest it takes the one that moves the joints least from where they are.

A second solver, *damped least squares*, finds a solution by repeatedly taking
small steps that reduce the pose error. The damping stops the steps from blowing
up near a singularity. The app does not use it; the tests use it as a
cross-check. Code: `src/core/ik.js`.

## The Jacobian and singularities

The **Jacobian** is a 6 x 6 table that turns joint speeds into tool speed: three
rows for moving, three for rotating. Running it backwards (solving the equations)
gives the joint speeds needed for a wanted tool speed.

At a **singularity** the Jacobian cannot be solved: some tool motion is
impossible, whatever the joints do. Near one, the motion is possible but needs
very high joint speeds. For this arm the determinant factors into three parts,
one per singularity:

| Name | When | What you see |
|---|---|---|
| Wrist | joint 5 straight, so axes 4 and 6 line up | joints 4 and 6 spin in opposite directions |
| Elbow | upper arm and forearm in one line | the arm cannot move further out |
| Shoulder | wrist centre directly above joint 1's axis | joint 1 has to swing very fast |

The **velocity ellipsoid** shows the same thing as a shape: how fast the tool can
move in each direction without rotating. A round one is comfortable; a flat one
means a direction is nearly lost.

Code: `src/core/jacobian.js`, `singularity.js`, `ellipsoid.js`.

## Trajectories: when to be where

**MoveJ** (joint move). Each joint goes from start to end. All six use the same
speed shape (speed up, cruise, slow down: a *trapezoid*), so they start and stop
together. The top speed suits the joint with the most to do for its speed limit,
and the acceleration suits the one with the most to do for its acceleration
limit. Those can be different joints, so the move can take a little longer than
either joint would alone. The tool follows a curve.

**MoveL** (straight line). The tool must follow a straight line, so the path is
fixed and only the timing is free. Let `s` run from 0 to 1 along the line. Then:

```
joint speed        = q'(s) * sdot
joint acceleration = q'(s) * sddot + q''(s) * sdot^2
```

`q'(s)` says how the joints change along the line; it comes from the Jacobian.
With `x = sdot^2` and `u = sddot`, every limit becomes a straight-line inequality
in `x` and `u`. The planner walks the line twice:

- **Backwards**, to find at each point the fastest speed from which it can still
  brake in time.
- **Forwards**, accelerating as hard as allowed without going over that speed.

Near a singularity `q'(s)` changes very quickly, so the planner puts more points
there. Without that, limits that hold at the points are broken between them; a
random test found a joint at 2.6 times its acceleration limit.

Code: `src/core/trajectory.js`.

## Collision checks

Checking the drawn 3D model would be slow, so each part of the arm is wrapped in
a simple shape: **capsules** (a line segment with a radius) for links, **boxes**
for the gripper, the parts and the barrier.

- Capsule against capsule: find the closest distance between two segments and
  compare it with the two radii.
- Capsule against box: find the closest distance from the segment to the box.
- Box against box: the *separating axis test*. If some direction shows a gap
  between the two, they do not touch.

A move is checked before it starts by looking at many poses along it, close
enough that no joint turns more than half a degree between two of them. This can
miss something very thin. Code: `src/core/collision.js`, `geometry.js`.

## Finding a way round

When the direct move would hit something, **RRT-Connect** searches joint space.
It grows one tree of safe poses from the start and one from the goal, each time
reaching toward a random pose, until the two trees meet. The resulting path
zig-zags, so it is then shortened by cutting corners wherever the shortcut is
also safe. The finished path must then pass the same check the app runs before
any move; if it does not, the search is repeated. The random numbers are seeded,
so the same request gives the same path. Code: `src/core/rrt.js`.

## The teach pendant

A program is a list of lines such as:

```
MOVEJ PICK_A UP 200    # joint move to 200 mm above a taught point
MOVEL PICK_A           # straight down
GRIP
MOVEL PICK_A UP 200
```

Before anything moves, the whole program is run "on paper": every move is
planned and checked, and the parts are moved in a copy of the cell. If line 7
would fail, you are told so and the arm stays still. Code: `src/core/program.js`,
`interpreter.js`, `gripper.js`.

## How it was tested

- Forward kinematics and the Jacobian are compared on 200 poses with an outside
  library (Peter Corke's Robotics Toolbox), which was given the arm as a chain of
  moves, not as a DH table.
- Inverse kinematics solutions are compared with those found by that library.
- Geometry checks are compared with brute-force sampling.
- Trajectory speeds and accelerations are measured from outside by looking at the
  planned motion at closely spaced times.
- The page is driven in a real Chrome at desktop and phone sizes.

See [verification.md](verification.md) for the numbers and the gaps.

## Likely interview questions

**What is the difference between forward and inverse kinematics?**
Forward goes from joint angles to tool pose and has exactly one answer. Inverse
goes from tool pose to joint angles and can have none, several (here up to 8) or
infinitely many (at a singularity).

**Why does this arm have a closed-form inverse solution?**
The three wrist axes meet in one point, so position depends on joints 1 to 3 and
orientation is completed by joints 4 to 6. An arm without that property usually
needs a numerical method.

**Why keep a numerical solver at all?**
It shares very little code with the analytic one, so agreement between them is
evidence that both are right. It also works for arms with no closed form.

**What is a singularity, and why care?**
A pose where the Jacobian loses rank: some tool motion is impossible, and nearby
motions need very high joint speeds. A straight-line move through one can demand
more than the motors can give.

**How would a real robot get past a wrist singularity?**
Use a joint move instead of a straight line, plan the path so joint 5 stays away
from zero, mount the tool at an angle, or accept a small orientation error to keep
joint speeds bounded (damped least squares does this).

**MoveJ or MoveL: when do you use each?**
MoveJ for getting from one place to another quickly, when the path in between does
not matter. MoveL when it does: approaching a part, inserting, welding, gluing.

**Why is the straight-line planner's change of variable useful?**
With `x = sdot^2` and `u = sddot`, the limits are linear in the unknowns and
`dx/ds = 2u`. The search becomes two simple passes, with no optimisation library.

**Is the motion smooth?**
Speed is continuous, but acceleration jumps at the corners of the profile, so
jerk is not limited. A real controller would limit jerk to reduce vibration.

**How are collisions made fast enough?**
Simple shapes instead of meshes, and a cheap bounding-sphere test first: if two
spheres do not overlap, the exact test is skipped.

**What can the collision check miss?**
It samples poses, so a very thin object could pass between two samples. A
continuous check would sweep the shapes through the motion.

**Why RRT-Connect, and what are its weaknesses?**
It is short, needs no model of the free space and works in six dimensions. It does
not give the shortest path, and if it fails it cannot prove that no path exists.

**What would you need to run this on a real robot?**
A driver for the controller, calibration of the real link lengths, the maker's
true acceleration and jerk limits, a measured model of the cell, and safety that
does not rely on this software: emergency stop, guarding and reduced speed.

**What bugs did testing turn up, and what did they teach you?**
Straight lines next to a singularity broke the acceleration limit between the
planner's grid points: limits that hold at sample points say nothing about the
gaps. A second review found that most "singularity" refusals were really joint
limits, because the planner jumped to another configuration when one left its
range. It also found that a move reported as blocked still ran if the arm was
already touching something. Each has a test now.

**How do you know the maths is right?**
The answers are compared with things computed another way: an outside library,
a second solver, brute force and finite differences. A test suite that only
compares code with itself would not show much.
