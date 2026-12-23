# Design decisions

The project was built without design approvals, so each choice and its reason is
recorded here.

## Scope

A browser playground for one 6-axis arm: forward and inverse kinematics,
singularity warnings, trajectory planning with velocity limits, collision checks
and a teach-pendant mode for pick and place. No server, account or saved data
beyond the browser's local storage.

## Stack

| Choice | Reason | Rejected |
|---|---|---|
| Plain JavaScript ES modules, no build step | Every line that runs is a line in the repository, which is easier to explain | TypeScript and a bundler: more setup to explain |
| Three.js, copied into `vendor/` | Works offline, no CDN or account; MIT licence kept beside it | Raw WebGL: much code with nothing to do with robotics |
| All robot maths in `src/core/`, with no DOM or Three.js | The same code is tested in Node and used in the page | Maths inside the UI: not testable |
| Node's built-in test runner | No test framework to install | |

## The arm

A generic arm with the link lengths, joint ranges and joint speeds that ABB
publishes for the IRB 120 (580 mm reach to the wrist centre). It is not an ABB
model: the look, the gripper and the accelerations are made up here. A spherical
wrist was chosen because inverse kinematics then has an exact solution with all
8 configurations, which can be checked.

Assumed, not published: joint acceleration limits
(600, 500, 600, 1200, 1200, 1500 deg/s^2), tool speed 1 m/s and tool
acceleration 3 m/s^2 for straight-line moves, the gripper geometry.

## Conventions

- Zero pose: upper arm straight up, forearm level and pointing along +X, wrist
  straight. That pose is wrist-singular, so the home pose bends axis 5 by 90 deg.
- Standard Denavit-Hartenberg parameters.
- Tool frame: Z out of the gripper. Orientation is shown as roll, pitch, yaw
  about fixed X, Y, Z.

## Kinematics

- Analytic IK is the one the app uses. A damped least squares solver is kept as
  an independent check in the tests.
- The reference for tests is Peter Corke's Robotics Toolbox, with the arm
  described as a chain of elementary moves rather than a DH table.
  `tools/reference/make_fixtures.py` regenerates the fixtures.
- Singular values use one-sided Jacobi rotations, which stay accurate when a
  value is close to zero. Forming J J^T first would square the error.

## Trajectories

- MoveJ: all joints share one trapezoidal speed profile, so they start and stop
  together. Speed is set by the joint tightest on speed, acceleration by the
  joint tightest on acceleration. This is simple and always within limits, but
  not the fastest synchronised move: it can be a few percent slower than the
  slowest joint alone.
- MoveL: the path is fixed, so only the timing is planned. A backward and a
  forward pass over x = sdot^2 give the fastest timing within joint speed, joint
  acceleration, tool speed and tool acceleration limits. It is exact for the
  sampled constraints and needs no optimisation library.
- MoveL keeps to one joint configuration. A line that would need the wrist or
  elbow to flip is refused rather than silently switched. The configuration is
  followed even past a joint limit, so the refusal names the limit. It used to
  jump to another configuration there and report a singularity.
- Between grid points the motion is a cubic. Its extremes are checked against
  the joint limits, since both ends can be inside while the middle is not.
- Profiles limit speed and acceleration, not jerk. Acceleration steps at the
  corners of the profile. Jerk-limited profiles are a possible later addition.
- The speed override scales speed limits only, not acceleration limits.

**The straight-line grid is refined where the joint slopes change, not only where
joints jump.** A randomised run (`tools/checks/stress.mjs`) found lines next to a
singularity where a joint reached 2.6 times its acceleration limit: the slope
q'(s) changed tenfold inside one grid step, so limits checked at the grid points
said nothing about the space between them. A step is now halved until q' changes
by less than 10 % across it. After the change the worst measured peak over 8000
random lines was about 1 % over the limit.

## Collisions

- Links are capsules and the gripper, parts and barrier are boxes. Capsules make
  distance checks short and exact; visual meshes are not used.
- A move is checked before it starts, by sampling so that no joint turns more
  than 0.5 degrees between checks. Very thin obstacles could slip between
  samples. A blocked move does not start.
- An arm that is already touching something may move if the only contacts along
  the way are the starting ones, clearing and not returning. Without this a jog
  into the table would leave no planned way out.
- The drawn arm is kept inside the collision shapes (a browser test checks every
  vertex), so what looks like a hit is reported as one. The shapes are a little
  larger than the drawing in places.
- A part with another on top of it cannot be gripped, so no part is left hanging
  in the air by pulling out the one below.
- Jogging and sliders are not blocked: they show the collision, as a way to
  explore.

## Teach pendant

- A line-based text language rather than drag-and-drop blocks: it is close to
  what real pendants show and easy to test.
- A program is compiled in full before it runs: parsed, planned, simulated and
  collision-checked. An error names the line and nothing moves.
- A taught point stores the joint values, so MOVEJ returns to the exact
  configuration it was taught in. MOVEL and UP use the tool pose.
- GRIP succeeds only with the grip point within 8 mm of a part's centre, the
  gripper within 5 degrees of straight down and the fingers within 10 degrees of
  square to the part. No contact forces or friction are simulated.
- A released part falls straight down and lands level. It does not tumble.

## Automatic planning

RRT-Connect in joint space, then shortcutting. It was chosen over an optimising
planner because it is short enough to explain and finds the barrier detour in
about a tenth of a second on a two-core test machine (30 seeds: median 89 ms,
longest 223 ms). A request with no solution took 2 seconds, with the page frozen. Its paths are free of collisions but not the shortest, and
the arm stops briefly at each corner. A fixed random seed makes runs repeatable.
