// How close is the arm to a pose where it loses a direction of motion?
//
// For this arm det(J) = a2 * L * sin(beta) * r * sin(q5), so each of the three
// factors is one named singularity that can be measured on its own:
//   elbow    beta: upper arm and forearm in one line
//   shoulder r:    wrist centre over axis 1
//   wrist    q5:   axes 4 and 6 in one line
import { DEG } from './math.js';
import { fk, ROBOT } from './robot.js';
import { det, jacobian, singularValues, solve } from './jacobian.js';

export const LIMITS = {
  wrist: { warn: 10 * DEG, critical: 2 * DEG },
  elbow: { warn: 10 * DEG, critical: 2 * DEG },
  shoulder: { warn: 0.05, critical: 0.01 }, // metres from axis 1
};

const level = (value, t) => (value < t.critical ? 'critical' : value < t.warn ? 'warn' : 'ok');
const RANK = { ok: 0, warn: 1, critical: 2 };

export function singularity(q, robot = ROBOT) {
  const beta = q[2] + Math.atan2(robot.d4, robot.a3);
  const forearm = Math.hypot(robot.a3, robot.d4);
  const radius = robot.a2 * Math.sin(q[1]) + forearm * Math.sin(q[1] + beta);
  const values = {
    wrist: Math.abs(Math.sin(q[4])) < 1e-12 ? 0 : Math.abs(Math.asin(Math.sin(q[4]))),
    elbow: Math.abs(Math.asin(Math.sin(beta))),
    shoulder: Math.abs(radius),
  };
  const J = jacobian(q, robot);
  const manipulability = Math.abs(det(J));
  const sigma = singularValues(J);
  const result = { manipulability, sigmaMin: sigma[5], worst: 'ok' };
  for (const key of Object.keys(LIMITS)) {
    result[key] = { value: values[key], level: level(values[key], LIMITS[key]) };
    if (RANK[result[key].level] > RANK[result.worst]) result.worst = result[key].level;
  }
  result.speedDemand = speedDemand(J, manipulability, robot);
  return result;
}

/**
 * The largest share of any joint's speed limit needed to move the tool at
 * 0.1 m/s in the worst direction, orientation fixed. For joint j, speed is a
 * linear function of the tool velocity, so its maximum over all directions is
 * the length of that function's three coefficients.
 */
function speedDemand(J, manipulability, robot) {
  if (manipulability < 1e-12) return Infinity;
  const perAxis = [0, 1, 2].map((axis) => {
    const twist = [0, 0, 0, 0, 0, 0];
    twist[axis] = 0.1;
    return solve(J, twist);
  });
  if (perAxis.some((dq) => !dq)) return Infinity;
  return Math.max(...robot.vmax.map((v, j) => Math.hypot(...perAxis.map((dq) => dq[j])) / v));
}
