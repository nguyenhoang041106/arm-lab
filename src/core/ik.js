// Inverse kinematics.
//
// Analytic: the three wrist axes meet in one point, so the problem splits into
// "put the wrist centre there" (axes 1-3) and "turn the tool to that
// orientation" (axes 4-6). Each split has two choices for shoulder, elbow and
// wrist, which gives up to 8 solutions.
//
// Numeric: damped least squares on the Jacobian, used as a cross-check.
import {
  DEG, apply, clamp, column, mul, norm, rotLog, scale, sub, transpose, wrapAngle,
} from './math.js';
import { fk, ROBOT } from './robot.js';
import { jacobian, solve } from './jacobian.js';

const TAU = 2 * Math.PI;
const EPS = 1e-9;

/** Among angle + k*2pi inside [lo, hi], the one nearest `near`; else the wrapped angle. */
function fitAngle(angle, [lo, hi], near) {
  let best = null;
  const base = wrapAngle(angle);
  for (let k = -2; k <= 2; k++) {
    const a = base + k * TAU;
    if (a < lo - EPS || a > hi + EPS) continue;
    if (best === null || Math.abs(a - near) < Math.abs(best - near)) best = a;
  }
  return best === null ? { value: base, ok: false } : { value: best, ok: true };
}

/** Rotation of frame 3 in the base frame for the first three joints. */
function armRotation(q1, q2, q3) {
  const c1 = Math.cos(q1), s1 = Math.sin(q1);
  const c = Math.cos(q2 + q3), s = Math.sin(q2 + q3);
  // Columns: x3 (up at zero), y3, z3 (forward, along the forearm).
  return [
    c1 * s, s1, c1 * c,
    s1 * s, -c1, s1 * c,
    c, 0, -s,
  ];
}

export function ikAnalytic(target, { seed = [0, 0, 0, 0, 0, 0], robot = ROBOT } = {}) {
  const first = branches(target, seed, robot);
  if (!first[0]?.shoulderSingular || first.some((s) => s.withinLimits)) return first;
  // The wrist is right over axis 1, so joint 1 may take any angle. Try others.
  for (let step = 1; step <= 12; step++) {
    for (const sign of [1, -1]) {
      const next = branches(target, [sign * step * 15 * DEG, ...seed.slice(1)], robot);
      if (next.some((s) => s.withinLimits)) return next;
    }
  }
  return first;
}

/** The eight combinations of shoulder, elbow and wrist. */
function branches(target, seed, robot) {
  const { d1, a2, a3, d4, d6, tool, limits } = robot;
  const approach = column(target.R, 2);
  const wrist = sub(target.p, scale(approach, d6 + tool));
  const L = Math.hypot(a3, d4);
  const phi = Math.atan2(d4, a3);
  const h = wrist[2] - d1;
  const rho = Math.hypot(wrist[0], wrist[1]);
  const shoulderSingular = rho < 1e-7;
  const azimuth = shoulderSingular ? seed[0] : Math.atan2(wrist[1], wrist[0]);
  const cosBeta = (rho * rho + h * h - a2 * a2 - L * L) / (2 * a2 * L);
  if (cosBeta > 1 + 1e-10 || cosBeta < -1 - 1e-10) return [];
  const bend = Math.acos(clamp(cosBeta, -1, 1));
  const elbowSingular = Math.sin(bend) < 1e-7;

  const solutions = [];
  for (const [shoulder, q1raw, r] of [['front', azimuth, rho], ['back', azimuth + Math.PI, -rho]]) {
    for (const beta of [bend, -bend]) {
      const q2raw = Math.atan2(r, h) - Math.atan2(L * Math.sin(beta), a2 + L * Math.cos(beta));
      const arm = [
        fitAngle(q1raw, limits[0], seed[0]),
        fitAngle(q2raw, limits[1], seed[1]),
        fitAngle(beta - phi, limits[2], seed[2]),
      ];
      const [q1, q2, q3] = arm.map((a) => a.value);
      // What is left for the wrist: R36 = Rz(q4) Ry(-q5) Rz(q6).
      const M = mul(transpose(armRotation(q1, q2, q3)), target.R);
      const sinB = Math.hypot(M[2], M[5]);
      const wristSingular = sinB < 1e-7;
      for (const flip of [false, true]) {
        let q4, q5, q6;
        if (wristSingular) {
          // Axes 4 and 6 line up; only their sum (or difference) is defined.
          const straight = M[8] > 0;
          q5 = straight ? 0 : Math.PI;
          const total = Math.atan2(M[3], straight ? M[0] : M[4]);
          q4 = flip ? seed[3] + Math.PI : seed[3];
          q6 = straight ? total - q4 : q4 - Math.atan2(M[1], M[4]);
        } else {
          // Branch chosen by the sign of q5: noflip has q5 >= 0.
          const sign = flip ? 1 : -1; // sign of the ZYZ middle angle, -q5
          const b = sign * Math.atan2(sinB, M[8]);
          q4 = Math.atan2(sign * M[5], sign * M[2]);
          q6 = Math.atan2(sign * M[7], -sign * M[6]);
          q5 = -b;
        }
        const tail = [
          fitAngle(q4, limits[3], seed[3]),
          fitAngle(q5, limits[4], seed[4]),
          fitAngle(q6, limits[5], seed[5]),
        ];
        const all = [...arm, ...tail];
        solutions.push({
          q: all.map((a) => a.value),
          withinLimits: all.every((a) => a.ok),
          shoulder,
          elbow: beta * (shoulder === 'front' ? 1 : -1) >= 0 ? 'up' : 'down',
          wrist: flip ? 'flip' : 'noflip',
          wristSingular,
          elbowSingular,
          shoulderSingular,
        });
      }
    }
  }
  return solutions;
}

/** Largest weighted joint change; the wrist counts for less than the big joints. */
export function jointDistance(a, b) {
  const weight = [1, 1, 1, 0.6, 0.6, 0.4];
  return Math.hypot(...a.map((v, i) => weight[i] * (v - b[i])));
}

/** The solution inside the joint limits that moves the joints least, or null. */
export function chooseSolution(solutions, seed) {
  let best = null;
  for (const s of solutions) {
    if (!s.withinLimits) continue;
    if (!best || jointDistance(s.q, seed) < jointDistance(best.q, seed)) best = s;
  }
  return best;
}

/** Position and orientation error from pose a to pose b, as a 6-vector in the base frame. */
export function poseError(a, b) {
  return [...sub(b.p, a.p), ...apply(a.R, rotLog(mul(transpose(a.R), b.R)))];
}

export function ikNumeric(target, seed, { robot = ROBOT, iterations = 200, tol = 1e-9 } = {}) {
  let q = [...seed];
  let lambda = 0.05;
  let error = poseError(fk(q, robot).tcp, target);
  let size = norm(error);
  let used = 0;
  for (; used < iterations && size > tol; used++) {
    const J = jacobian(q, robot);
    // dq = J^T (J J^T + lambda^2 I)^-1 e
    const A = J.map((row, i) =>
      J.map((other, k) => row.reduce((s, v, c) => s + v * other[c], 0) + (i === k ? lambda ** 2 : 0)),
    );
    const y = solve(A, error);
    const step = q.map((_, c) => J.reduce((s, row, i) => s + row[c] * y[i], 0));
    const trial = q.map((v, i) => v + clamp(step[i], -0.3, 0.3));
    const trialError = poseError(fk(trial, robot).tcp, target);
    const trialSize = norm(trialError);
    if (trialSize < size) {
      q = trial;
      error = trialError;
      size = trialSize;
      lambda = Math.max(lambda * 0.5, 1e-6);
    } else {
      lambda = Math.min(lambda * 4, 10);
    }
  }
  return { q, converged: size <= Math.max(tol, 1e-7), error: size, iterations: used };
}
