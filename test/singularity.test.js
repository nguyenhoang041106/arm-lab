import { test } from 'node:test';
import assert from 'node:assert/strict';
import { singularity, LIMITS } from '../src/core/singularity.js';
import { fk, ROBOT } from '../src/core/robot.js';
import { jacobian, solve } from '../src/core/jacobian.js';
import { rng } from './helpers.js';
import { DEG } from '../src/core/math.js';

const q = (...deg) => deg.map((v) => v * DEG);
const PHI = Math.atan2(ROBOT.d4, ROBOT.a3) / DEG;

test('a comfortable pose is reported as ok', () => {
  const s = singularity(q(0, 0, 0, 0, 60, 0));
  assert.equal(s.worst, 'ok');
  assert.equal(s.wrist.level, 'ok');
});

test('axis 5 near zero is a wrist singularity', () => {
  assert.equal(singularity(q(0, 10, 0, 0, 5, 0)).wrist.level, 'warn');
  const s = singularity(q(0, 10, 0, 0, 0, 0));
  assert.equal(s.wrist.level, 'critical');
  assert.ok(s.manipulability < 1e-12);
  assert.ok(s.sigmaMin < 1e-9);
});

test('a stretched elbow is an elbow singularity', () => {
  const s = singularity(q(0, 40, -PHI, 0, 60, 0));
  assert.equal(s.elbow.level, 'critical');
  assert.ok(s.manipulability < 1e-12);
});

test('wrist centre above axis 1 is a shoulder singularity', () => {
  // Find axis 3 so that the wrist centre lands on axis 1 with axis 2 at -20 degrees.
  let lo = -100, hi = -20;
  const radius = (q3) => fk(q(0, -20, q3, 0, 60, 0)).wrist[0];
  assert.ok(radius(lo) * radius(hi) < 0, 'bracket');
  for (let i = 0; i < 80; i++) {
    const mid = (lo + hi) / 2;
    if (radius(lo) * radius(mid) <= 0) hi = mid;
    else lo = mid;
  }
  const s = singularity(q(0, -20, lo, 0, 60, 0));
  assert.equal(s.shoulder.level, 'critical');
  assert.ok(s.manipulability < 1e-10);
});

test('joint speed demand grows as the wrist approaches its singularity', () => {
  const demand = (q5) => singularity(q(0, 20, 0, 0, q5, 0)).speedDemand;
  assert.ok(demand(2) > 4 * demand(20));
  // Away from the singularity an arm joint sets the peak, so it stops falling.
  assert.ok(demand(20) >= demand(60) - 1e-9);
});

test('thresholds are ordered', () => {
  for (const t of Object.values(LIMITS)) assert.ok(t.critical < t.warn);
});

test('the speed demand is the worst over every direction, not only X, Y and Z', () => {
  const pose = q(20, 25, -30, 40, 35, 10);
  const J = jacobian(pose);
  const rand = rng(3);
  let worst = 0;
  for (let n = 0; n < 4000; n++) {
    const d = [0, 1, 2].map(() => rand() - 0.5);
    const length = Math.hypot(...d);
    const dq = solve(J, [...d.map((v) => (0.1 * v) / length), 0, 0, 0]);
    worst = Math.max(worst, ...dq.map((v, j) => Math.abs(v) / ROBOT.vmax[j]));
  }
  const { speedDemand } = singularity(pose);
  assert.ok(speedDemand >= worst - 1e-12, `${speedDemand} is below ${worst}`);
  assert.ok(speedDemand <= worst * 1.01, `${speedDemand} is far above ${worst}`);
});
