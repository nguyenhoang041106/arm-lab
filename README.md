# Arm Lab

A 3D playground for a 6-axis robot arm that runs in the browser.

**[Try the live demo](https://nguyenhoang041106.github.io/arm-lab/)**

![The arm carrying a part over the barrier](docs/images/desktop-program.png)

## What it does

- **Forward kinematics:** move each joint, or jog the tool along X, Y, Z and
  roll, pitch, yaw.
- **Inverse kinematics:** type or drag a tool pose and see all 8 joint solutions,
  with the reason when one breaks a joint limit.
- **Singularity warnings:** wrist, elbow and shoulder meters, manipulability, and
  a velocity ellipsoid that flattens near trouble.
- **Trajectory planning:** joint moves and straight-line moves timed within joint
  speed and acceleration limits, with plots.
- **Collision checks:** the arm against itself, the table, a barrier, the parts
  and whatever it is carrying. A planned move that would hit is not started. The
  one exception: an arm already touching something may make a move that only
  takes it out of that contact.
- **Path finding:** "Find a way round" searches for a collision-free path
  (RRT-Connect).
- **Teach pendant:** teach points and write short pick-and-place programs. The
  whole program is checked before the arm moves.

The arm uses the link lengths, joint ranges and joint speeds that ABB publishes
for the IRB 120. It is not an ABB model, and it does not control any hardware.
The accelerations, tool speed limits and gripper are assumptions.

## Run it

Needs Node 22 or newer.

```sh
npm start          # http://localhost:8000
```

There is no build step and nothing to install to run it; Three.js is included in
`vendor/`.

To make one HTML file that opens without a server:

```sh
npm ci
npm run build      # dist/arm-lab.html
```

## Test it

```sh
npm test           # unit tests, no installation needed
npm ci && npm run e2e   # browser tests; needs Google Chrome (or set CHROME=/path/to/chrome)
```

Other scripts:

| Command | What it does |
|---|---|
| `node tools/checks/stress.mjs 2000 1` | Random inverse kinematics and straight-line moves, checked from outside |
| `node tools/checks/screenshots.mjs` | Retakes the pictures in `docs/images/` |
| `python tools/reference/make_fixtures.py` | Regenerates the reference answers (needs `roboticstoolbox-python`) |

## Read more

- [How it works](docs/how-it-works.md): the maths in plain language, with likely
  interview questions
- [Design decisions](docs/decisions.md)
- [Verification](docs/verification.md): what was checked, and what was not
- [Progress](PROGRESS.md)

## Pictures

| Every inverse kinematics solution | Path around the barrier |
|---|---|
| ![](docs/images/desktop-target.png) | ![](docs/images/desktop-plan.png) |

| Near a wrist singularity | Phone |
|---|---|
| ![](docs/images/desktop-safety.png) | <img src="docs/images/phone-program.png" width="260"> |

## Layout

```
src/core/   robot maths, no browser code
src/ui/     the page: 3D view, panels, plots
test/       unit tests, reference answers, browser tests
tools/      local server, single-file build, checks
vendor/     Three.js (MIT licence)
```
