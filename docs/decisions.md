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
