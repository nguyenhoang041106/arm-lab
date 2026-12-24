# Verification

What was checked, how, and what was not. The numbers come from the development
machine: two CPU cores, no GPU, Node 22, Google Chrome with software rendering.

## Automated

| Command | Result | What it covers |
|---|---|---|
| `npm test` | 84 of 84 pass | Robot maths, collisions, planner, program language |
| `npm run e2e` | 46 of 46 pass | 23 checks in Chrome, each at 1440x900 and 390x844 |

One full browser run from a fresh clone reported 45 of 46. The name of the failing
check was not kept. Later full runs passed, including one with the processor kept
busy. Reading the script turned up one timing race, in the check that presses Stop
during a program; it failed on demand with a delay added and passes since the fix.
Whether that race caused the one failure is not known.

## Against independent references

- Forward kinematics and Jacobian agree with Robotics Toolbox 1.6.0 to 1e-9 on
  200 poses. The arm was described to it as a chain of elementary moves, not as
  the DH table the app uses.
- For 12 targets, a numeric search in that library found 8 joint solutions each,
  and the analytic solver reproduces them.
- Segment and box distances are compared with brute-force sampling.
- Mutation checks: moving one link length by 1 mm, freezing a collision shape,
  removing self-collision pairs, halving the speed readout or turning off grid
  refinement each makes at least one test fail.

## Randomised checks (`tools/checks/stress.mjs`)

- 100,000 reachable poses: inverse kinematics solved all of them.
- 8,000 random straight lines: the tool stayed within 0.0001 mm of the line.
  Peak joint speed reached at most 1.002 times its limit and peak acceleration
  1.009 times. No sample was past a joint limit.

## On GitHub

- The test workflow (`npm test` and `npm run e2e`) passed on GitHub.
- The Pages workflow published the site. In a desktop browser the live page loaded
  without console errors, the pick-and-place program moved all three parts to
  their targets, and every tab fitted a 375 pixel width. The browser pane was
  hidden, which pauses animation, so the program was run with a substitute frame
  timer and its on-screen smoothness was not watched.

## Independent review

A separate AI agent that had not seen the code being written reviewed it and
tried to break it. Its main findings, all reproduced, fixed and covered by tests:

- A move reported as blocked still ran if the arm started in contact.
- Joint limits on straight lines were reported as singularities.
- The forearm and gripper were not checked against each other.
- Planned paths could be refused by the app's own check.
- Program status could be wrong after editing during a run, and Stop did not stop
  a "Go" move.
- Error messages could be off screen on a phone.
- Parts could be left floating, and the drawn arm could enter the barrier.
- The speed readout tried only three directions.
- Several statements in these documents were not true.

The fixes themselves were checked by the tests above, not by a second review.

## Not verified

- Any real robot. Accelerations, tool limits and the gripper are assumptions.
- The IRB 120 figures were read from public web results, not measured. Check
  them against ABB's datasheet before quoting them.
- A real phone, touch gestures on real hardware, landscape, Safari or Firefox,
  and rendering on a GPU.
- Opening the single-file build on Windows or macOS.

## Known limits

- Collision checks sample the motion, so a very thin object could be missed.
- Jogging and the joint sliders show collisions but do not prevent them.
- The path search runs on the page's main thread. A request with no solution
  froze the page for 2 seconds on the test machine.
- Motion profiles do not limit jerk.
- Released parts fall straight down and land level.
