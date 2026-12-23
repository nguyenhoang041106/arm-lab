# Progress

| Milestone | State |
|---|---|
| 1. Kinematics core | Done: forward kinematics, Jacobian, analytic and numeric inverse kinematics |
| 2. 3D viewer, jogging, singularity warnings | Done: works at desktop and phone width |
| 3. Trajectories and collision checks | Done: MoveJ and time-scaled MoveL, capsule and box checks, plots |
| 4. Teach pendant, pick and place | Done: language, gripper, run, step, stop, taught points, save and load |
| 5. Docs and further features | Done: see below |
| 6. Independent review and final checks | Done: findings fixed; see [docs/verification.md](docs/verification.md) |

## Improvements after the core

- MOVEAUTO: RRT-Connect planner for moves around obstacles.
- Velocity ellipsoid and DH joint frames on the Safety tab.
- Single-file build (`npm run build`).
- Randomised stress check of inverse kinematics and straight-line moves.

## Ideas not done

- Jerk-limited motion profiles.
- Continuous (swept) collision checking.
- Planning in a background worker, so a hard search does not freeze the page.
