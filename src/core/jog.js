// Cartesian jogging: one small step of the tool in the base or tool frame.
import { DEG, add, apply, mul, rotExp, scale } from './math.js';
import { fk, ROBOT } from './robot.js';
import { chooseSolution, ikAnalytic } from './ik.js';

/** Why none of the solutions can be used, in words. */
export function whyUnreachable(solutions, robot = ROBOT) {
  if (!solutions.length) return 'out of reach';
  const over = solutions.map((s) =>
    s.q.flatMap((v, i) => (v < robot.limits[i][0] - 1e-9 || v > robot.limits[i][1] + 1e-9 ? [`J${i + 1}`] : [])),
  );
  if (over.some((list) => list.length === 0)) return null;
  const fewest = over.reduce((a, b) => (b.length < a.length ? b : a));
  return `joint limit on ${fewest.join(', ')}`;
}

/**
 * frame: 'base' or 'tool'. kind: 'move' (metres) or 'turn' (radians).
 * axis: 0, 1 or 2. Returns { q } or { error }.
 */
export function cartesianJog(q, { frame, kind, axis, amount }, robot = ROBOT) {
  const now = fk(q, robot).tcp;
  const unit = [0, 0, 0];
  unit[axis] = 1;
  let target;
  if (kind === 'move') {
    const dir = frame === 'tool' ? apply(now.R, unit) : unit;
    target = { R: now.R, p: add(now.p, scale(dir, amount)) };
  } else {
    const turn = rotExp(scale(unit, amount));
    target = { R: frame === 'tool' ? mul(now.R, turn) : mul(turn, now.R), p: now.p };
  }
  const solutions = ikAnalytic(target, { seed: q, robot });
  const best = chooseSolution(solutions, q);
  if (!best) return { error: whyUnreachable(solutions, robot) };
  // A small tool step that needs a large joint change means a singularity is in the way.
  const jump = Math.max(...best.q.map((v, i) => Math.abs(v - q[i])));
  const allowed = 12 * DEG + (kind === 'turn' ? 2 * Math.abs(amount) : 4 * Math.abs(amount));
  if (jump > allowed) {
    const joint = best.q.findIndex((v, i) => Math.abs(v - q[i]) === jump) + 1;
    return { error: `this step would swing J${joint} by ${Math.round(jump / DEG)} deg (near a singularity)` };
  }
  return { q: best.q };
}
