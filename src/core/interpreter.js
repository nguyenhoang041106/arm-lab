// Turns a parsed program into timed segments, simulating the cell as it goes.
// Every motion is planned and collision-checked here, before anything moves.
import { add } from './math.js';
import { fk, HOME, ROBOT } from './robot.js';
import { chooseSolution, ikAnalytic } from './ik.js';
import { whyUnreachable } from './jog.js';
import { planJoint, planLinear } from './trajectory.js';
import { checkTrajectory } from './collision.js';
import { planAround } from './rrt.js';
import { findGrasp, release } from './gripper.js';
import { cloneWorld, GRIPPER } from './world.js';

const GRIP_TIME = 0.35;

/** A taught point: the joints where it was taught and the tool pose there. */
export const teach = (q, robot = ROBOT) => ({ q: [...q], pose: fk(q, robot).tcp });

function plan(instruction, points, state, robot) {
  const options = { speed: state.speed, robot };
  if (instruction.op === 'HOME') return planJoint(state.q, HOME, options);
  const point = points[instruction.point];
  const target = { R: point.pose.R, p: add(point.pose.p, [0, 0, instruction.up]) };
  if (instruction.op === 'MOVEL') return planLinear(state.q, target, options);
  let goal = point.q;
  if (instruction.up) {
    const solutions = ikAnalytic(target, { seed: point.q, robot });
    const best = chooseSolution(solutions, point.q);
    if (!best) return { error: `${whyUnreachable(solutions, robot)} above "${instruction.point}"` };
    goal = best.q;
  }
  if (instruction.op === 'MOVEJ') return planJoint(state.q, goal, options);
  return planAround(state.q, goal, state.world, { ...options, opening: state.opening });
}

/**
 * Returns { segments, error, notes, world, q }. Each segment is
 * { line, duration, sample(t) -> { q, opening }, world, trajectory? } where
 * `world` is the cell while that segment runs. `after` on the last segment of
 * a grip or release is the cell once it has finished.
 */
export function compile(instructions, points, { q, world, opening = GRIPPER.open, override = 1, robot = ROBOT }) {
  const state = { q: [...q], world: cloneWorld(world), opening, speed: override };
  const segments = [];
  const notes = [];
  const done = (error) => ({ segments, error, notes, world: state.world, q: state.q, opening: state.opening });

  for (const instruction of instructions) {
    const { op, line } = instruction;
    const fail = (message) => done({ line, message });
    if (op === 'SPEED') {
      state.speed = (override * instruction.value) / 100;
      continue;
    }
    if (op === 'WAIT') {
      const [at, width] = [[...state.q], state.opening];
      segments.push({ line, duration: instruction.value, world: cloneWorld(state.world), sample: () => ({ q: at, opening: width }) });
      continue;
    }
    if (op === 'GRIP' || op === 'RELEASE') {
      const at = [...state.q];
      const from = state.opening;
      let to = GRIPPER.open;
      const before = cloneWorld(state.world);
      if (op === 'GRIP') {
        if (state.world.held) return fail('the gripper is already holding a part');
        const grasp = findGrasp(state.world, state.q, robot);
        if (grasp.error) return fail(grasp.error);
        state.world.held = { id: grasp.id, offset: grasp.offset };
        to = grasp.width;
      } else if (state.world.held) {
        const id = state.world.held.id;
        const fall = release(state.world, state.q, robot);
        if (fall > 0.004) notes.push({ line, message: `part ${id} dropped ${(1000 * fall).toFixed(0)} mm` });
      }
      state.opening = to;
      segments.push({
        line,
        duration: GRIP_TIME,
        world: op === 'GRIP' ? before : cloneWorld(state.world),
        after: cloneWorld(state.world),
        sample: (t) => ({ q: at, opening: from + (to - from) * Math.min(1, t / GRIP_TIME) }),
      });
      continue;
    }

    const trajectory = plan(instruction, points, state, robot);
    if (trajectory.error) return fail(trajectory.error);
    const contact = checkTrajectory(trajectory, state.world, { opening: state.opening, robot });
    if (contact) return fail(`${contact.hits.map((h) => h.text).join(', ')} ${contact.t.toFixed(2)} s into the move`);
    const width = state.opening;
    state.q = [...trajectory.end];
    if (trajectory.duration > 0) {
      segments.push({
        line,
        duration: trajectory.duration,
        world: cloneWorld(state.world),
        trajectory,
        sample: (t) => ({ q: trajectory.sample(t).q, opening: width }),
      });
    }
  }
  return done(null);
}
