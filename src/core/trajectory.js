// Trajectory planning.
//
// Joint move: every joint follows the same trapezoidal profile, so all start and
// stop together. Its top speed is set by whichever joint is tightest on speed
// and its acceleration by whichever is tightest on acceleration.
//
// Straight-line move: the tool path is fixed, so only the timing is free. With
// s the fraction of the path, joint speed is q'(s)·sdot and joint acceleration
// is q'(s)·sddot + q''(s)·sdot². Writing x = sdot² and u = sddot makes every
// limit linear in (x, u). A backward pass finds the fastest speed from which
// the path can still be finished; a forward pass then accelerates as hard as
// allowed without exceeding it.
import {
  apply, clamp, lerp, mul, norm, rotExp, rotLog, scale, sub, transpose, wrapAngle,
} from './math.js';
import { fk, ROBOT } from './robot.js';
import { ikAnalytic, jointDistance } from './ik.js';
import { jacobian, solve } from './jacobian.js';
import { whyUnreachable } from './jog.js';

const DEGREE = Math.PI / 180;
// How much q'(s) may change over one grid step: a share of its size, or an
// absolute amount (radians per whole path) where it is near zero.
const SMOOTH_SHARE = 0.1;
const SMOOTH_FLOOR = 0.1;

/** Fastest move over distance L from rest to rest. at(t) gives { s, v, a }. */
export function trapezoid(L, vmax, amax) {
  if (L <= 0) return { duration: 0, at: () => ({ s: 0, v: 0, a: 0 }) };
  const peak = Math.min(vmax, Math.sqrt(L * amax));
  const ramp = peak / amax;
  const duration = L / peak + ramp;
  const at = (time) => {
    const t = clamp(time, 0, duration);
    if (t < ramp) return { s: 0.5 * amax * t * t, v: amax * t, a: amax };
    if (t > duration - ramp) {
      const r = duration - t;
      return { s: L - 0.5 * amax * r * r, v: amax * r, a: -amax };
    }
    return { s: peak * (t - ramp / 2), v: peak, a: 0 };
  };
  return { duration, at };
}

const still = (q) => ({ q: [...q], qd: new Array(6).fill(0) });

export function planJoint(from, to, { speed = 1, robot = ROBOT } = {}) {
  const delta = to.map((v, i) => v - from[i]);
  let vs = Infinity, as = Infinity, limitedBy = null, slowest = 0;
  delta.forEach((d, i) => {
    const size = Math.abs(d);
    if (size < 1e-9) return;
    const v = (robot.vmax[i] * speed) / size;
    const a = robot.amax[i] / size;
    vs = Math.min(vs, v);
    as = Math.min(as, a);
    const alone = trapezoid(1, v, a).duration;
    if (alone > slowest) {
      slowest = alone;
      limitedBy = `J${i + 1}`;
    }
  });
  if (limitedBy === null) return { type: 'joint', duration: 0, limitedBy, sample: () => still(to), end: [...to] };
  const profile = trapezoid(1, vs, as);
  return {
    type: 'joint',
    duration: profile.duration,
    limitedBy,
    end: [...to],
    sample(t) {
      const { s, v } = profile.at(t);
      return { q: from.map((q, i) => q + delta[i] * s), qd: delta.map((d) => d * v) };
    },
  };
}

export function planLinear(from, target, { speed = 1, robot = ROBOT } = {}) {
  const start = fk(from, robot).tcp;
  const move = sub(target.p, start.p);
  const turn = rotLog(mul(transpose(start.R), target.R)); // in the starting tool frame
  const spin = apply(start.R, turn); // the same rotation in the base frame
  const length = norm(move);
  const angle = norm(turn);
  if (length < 1e-9 && angle < 1e-9) {
    return { type: 'linear', duration: 0, limitedBy: null, saturation: 1, sample: () => still(from), end: [...from] };
  }
  const twist = [...move, ...spin]; // tool velocity per unit of s
  const poseAt = (s) => ({ p: lerp(start.p, target.p, s), R: mul(start.R, rotExp(scale(turn, s))) });

  // Sample the path, staying on one joint configuration.
  const jointsAt = (s, near) => {
    const solutions = ikAnalytic(poseAt(s), { seed: near, robot });
    if (!solutions.length) return { error: whyUnreachable(solutions, robot) };
    // Follow the branch nearest the last point even when it has left the joint
    // limits, so that a limit is reported as a limit and not as a failed flip.
    const followed = solutions.map((sol) => sol.q.map((v, j) => near[j] + wrapAngle(v - near[j])));
    return { q: followed.reduce((a, b) => (jointDistance(b, near) < jointDistance(a, near) ? b : a)) };
  };
  // q'(s) on the path, from J q' = twist. Null at a singularity.
  const slopeAt = (point) => solve(jacobian(point, robot), twist);

  // The grid starts even and is halved wherever the joints are not smooth on
  // it: next to a singularity q' can change many times over within a millimetre,
  // and limits checked only at the grid points would be broken in between.
  const count = Math.max(40, Math.ceil(length / 0.004), Math.ceil(angle / DEGREE));
  const first = slopeAt(from);
  if (!first) return { type: 'linear', error: 'the line passes through a singularity' };
  const s = [0];
  const q = [[...from]];
  const d1 = [first];
  const pending = [];
  for (let i = count; i >= 1; i--) pending.push(i / count);
  while (pending.length) {
    const next = pending.at(-1);
    const result = jointsAt(next, q.at(-1));
    const percent = Math.round(next * 100);
    if (result.error) return { type: 'linear', error: `${result.error} at ${percent} % of the line` };
    const slope = slopeAt(result.q);
    const jump = Math.max(...result.q.map((v, j) => Math.abs(v - q.at(-1)[j])));
    // Steep but continuous joint motion smooths out as the step shrinks; a flip does not.
    const rough = !slope || jump > 3 * DEGREE || slope.some((v, j) => {
      const before = d1.at(-1)[j];
      return Math.abs(v - before) > Math.max(SMOOTH_FLOOR, SMOOTH_SHARE * Math.max(Math.abs(v), Math.abs(before)));
    });
    if (rough) {
      if (next - s.at(-1) < 1e-6 || s.length > 20000) {
        return { type: 'linear', error: `the line passes through a singularity at ${percent} %` };
      }
      pending.push((next + s.at(-1)) / 2);
      continue;
    }
    const over = whyUnreachable([{ q: result.q }], robot);
    if (over) return { type: 'linear', error: `${over} at ${percent} % of the line` };
    pending.pop();
    s.push(next);
    q.push(result.q);
    d1.push(slope);
  }

  // The motion between grid points is a cubic (see sample), which can poke past
  // a limit that both of its ends respect.
  for (let i = 0; i + 1 < s.length; i++) {
    const ds = s[i + 1] - s[i];
    for (let j = 0; j < 6; j++) {
      const [lo, hi] = robot.limits[j];
      const [a, b] = [q[i][j], q[i + 1][j]];
      const [da, db] = [ds * d1[i][j], ds * d1[i + 1][j]];
      // A cubic strays from its ends by at most this much.
      const bulge = (Math.abs(da) + Math.abs(db)) / 4;
      if (Math.min(a, b) - bulge >= lo && Math.max(a, b) + bulge <= hi) continue;
      const [min, max] = cubicRange(a, da, b, db);
      if (min < lo - 1e-9 || max > hi + 1e-9) {
        return { type: 'linear', error: `joint limit on J${j + 1} at ${Math.round(s[i + 1] * 100)} % of the line` };
      }
    }
  }

  // q''(s), by differencing q' along itself.
  const d2 = q.map((point, i) => {
    const h = 1e-6 / Math.max(1, ...d1[i].map(Math.abs));
    const at = (sign) => slopeAt(point.map((v, j) => v + sign * h * d1[i][j]));
    const plus = at(1), minus = at(-1);
    return plus && minus ? plus.map((v, j) => (v - minus[j]) / (2 * h)) : new Array(6).fill(0);
  });

  const n = s.length;
  const vmax = robot.vmax.map((v) => v * speed);
  const cartesian = length > 1e-9 ? (robot.tcpVmax * speed) / length : Infinity;
  const tcpAccel = length > 1e-9 ? robot.tcpAmax / length : Infinity;

  // Largest allowed x = sdot² at each point from speed limits alone.
  const xCap = d1.map((slope) => {
    let cap = cartesian ** 2;
    slope.forEach((v, j) => {
      if (Math.abs(v) > 1e-12) cap = Math.min(cap, (vmax[j] / v) ** 2);
    });
    return cap;
  });

  /** Range of u = sddot allowed on segment i for a given x at its start. */
  function uRange(i, x, xNextMax) {
    const ds = s[i + 1] - s[i];
    let lo = Math.max(-tcpAccel, -x / (2 * ds));
    let hi = Math.min(tcpAccel, (xNextMax - x) / (2 * ds));
    for (let j = 0; j < 6; j++) {
      const A = robot.amax[j];
      // |a u + b x| <= A, at the start and at the end of the segment.
      for (const [a, b] of [[d1[i][j], d2[i][j]], [d1[i + 1][j] + 2 * ds * d2[i + 1][j], d2[i + 1][j]]]) {
        if (Math.abs(a) < 1e-12) {
          if (Math.abs(b * x) > A) return null;
          continue;
        }
        const one = (-A - b * x) / a, two = (A - b * x) / a;
        lo = Math.max(lo, Math.min(one, two));
        hi = Math.min(hi, Math.max(one, two));
      }
    }
    return lo <= hi + 1e-9 ? [lo, Math.max(lo, hi)] : null;
  }

  // Backward pass. The feasible (x, u) set is convex and holds (0, 0), so the
  // feasible x values form an interval from 0 and bisection finds its end.
  const reach = new Array(n).fill(0);
  for (let i = n - 2; i >= 0; i--) {
    let lo = 0, hi = xCap[i];
    if (uRange(i, hi, reach[i + 1])) lo = hi;
    else {
      for (let k = 0; k < 40; k++) {
        const mid = (lo + hi) / 2;
        if (uRange(i, mid, reach[i + 1])) lo = mid;
        else hi = mid;
      }
    }
    reach[i] = lo;
  }

  // Forward pass.
  const x = [0];
  const u = [];
  const time = [0];
  for (let i = 0; i < n - 1; i++) {
    const ds = s[i + 1] - s[i];
    const range = uRange(i, x[i], reach[i + 1]);
    const accel = range ? range[1] : -x[i] / (2 * ds);
    x.push(clamp(x[i] + 2 * ds * accel, 0, reach[i + 1]));
    u.push((x[i + 1] - x[i]) / (2 * ds));
    const rate = Math.sqrt(x[i]) + Math.sqrt(x[i + 1]);
    if (rate <= 0) return { type: 'linear', error: 'the path cannot be timed within the limits' };
    time.push(time[i] + (2 * ds) / rate);
  }

  const { limitedBy, saturation } = activeLimits({ s, x, u, d1, d2, time, vmax, robot, cartesian, tcpAccel });
  const duration = time[n - 1];

  return {
    type: 'linear',
    duration,
    limitedBy,
    saturation,
    end: [...q[n - 1]],
    sample(t) {
      const clock = clamp(t, 0, duration);
      let lo = 0, hi = n - 2;
      while (lo < hi) {
        const mid = (lo + hi + 1) >> 1;
        if (time[mid] <= clock) lo = mid;
        else hi = mid - 1;
      }
      const i = lo, tau = clock - time[i], ds = s[i + 1] - s[i];
      const rate = Math.sqrt(x[i]);
      const f = clamp((rate * tau + 0.5 * u[i] * tau * tau) / ds, 0, 1);
      const sdot = Math.max(0, rate + u[i] * tau);
      // Cubic Hermite between samples, using the exact slopes.
      const f2 = f * f, f3 = f2 * f;
      const h00 = 2 * f3 - 3 * f2 + 1, h10 = f3 - 2 * f2 + f, h01 = -2 * f3 + 3 * f2, h11 = f3 - f2;
      const g00 = 6 * f2 - 6 * f, g10 = 3 * f2 - 4 * f + 1, g01 = -6 * f2 + 6 * f, g11 = 3 * f2 - 2 * f;
      return {
        q: q[i].map((v, j) => h00 * v + h10 * ds * d1[i][j] + h01 * q[i + 1][j] + h11 * ds * d1[i + 1][j]),
        qd: q[i].map((v, j) =>
          ((g00 * v + g01 * q[i + 1][j]) / ds + g10 * d1[i][j] + g11 * d1[i + 1][j]) * sdot),
      };
    },
  };
}

/** Smallest and largest value on 0..1 of the cubic with these end values and slopes. */
function cubicRange(a, da, b, db) {
  const c3 = 2 * a + da - 2 * b + db, c2 = -3 * a - 2 * da + 3 * b - db;
  const values = [a, b];
  // Roots of the derivative 3 c3 f^2 + 2 c2 f + da.
  const roots = [];
  if (Math.abs(c3) < 1e-14) {
    if (c2) roots.push(-da / (2 * c2));
  } else {
    const inner = c2 * c2 - 3 * c3 * da;
    if (inner >= 0) roots.push((-c2 + Math.sqrt(inner)) / (3 * c3), (-c2 - Math.sqrt(inner)) / (3 * c3));
  }
  for (const f of roots) if (f > 0 && f < 1) values.push(((c3 * f + c2) * f + da) * f + a);
  return [Math.min(...values), Math.max(...values)];
}

/** Which limit held the motion back for the longest time, and how often any did. */
function activeLimits({ s, x, u, d1, d2, time, vmax, robot, cartesian, tcpAccel }) {
  const share = new Map();
  let active = 0;
  const duration = time.at(-1);
  for (let i = 0; i < u.length; i++) {
    let best = 0, name = null;
    const consider = (ratio, label) => {
      if (ratio > best) {
        best = ratio;
        name = label;
      }
    };
    for (const k of [i, i + 1]) {
      const rate = Math.sqrt(x[k]);
      for (let j = 0; j < 6; j++) {
        consider(Math.abs(d1[k][j]) * rate / vmax[j], `J${j + 1} speed`);
        consider(Math.abs(d1[k][j] * u[i] + d2[k][j] * x[k]) / robot.amax[j], `J${j + 1} acceleration`);
      }
      consider(rate / cartesian, 'tool speed');
    }
    consider(Math.abs(u[i]) / tcpAccel, 'tool acceleration');
    const dt = time[i + 1] - time[i];
    if (best > 0.98) {
      active += dt;
      share.set(name, (share.get(name) ?? 0) + dt);
    }
  }
  const top = [...share].sort((a, b) => b[1] - a[1])[0];
  return { limitedBy: top?.[0] ?? null, saturation: duration ? active / duration : 1 };
}
