import { test } from 'node:test';
import assert from 'node:assert/strict';
import { symmetricEigen, velocityEllipsoid } from '../src/core/ellipsoid.js';
import { jacobian, solve } from '../src/core/jacobian.js';
import { HOME, ROBOT } from '../src/core/robot.js';
import { DEG, dot } from '../src/core/math.js';
import { assertClose, rng } from './helpers.js';

test('symmetric eigen decomposition rebuilds the matrix', () => {
  const rand = rng(5);
  for (let n = 0; n < 100; n++) {
    const [a, b, c, d, e, f] = Array.from({ length: 6 }, () => 2 * rand() - 1);
    const M = [a, d, e, d, b, f, e, f, c];
    const { values, vectors } = symmetricEigen(M);
    const rebuilt = [0, 1, 2].flatMap((r) => [0, 1, 2].map((col) =>
      values.reduce((s, v, k) => s + v * vectors[k][r] * vectors[k][col], 0)));
    assertClose(rebuilt, M, 1e-10);
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) assert.ok(Math.abs(dot(vectors[i], vectors[j]) - (i === j ? 1 : 0)) < 1e-10);
  }
});

test('moving at the ellipsoid surface uses exactly the joint speed budget', () => {
  const q = [20, 25, -15, 30, 50, 10].map((v) => v * DEG);
  const { radii, axes } = velocityEllipsoid(q);
  const J = jacobian(q);
  const rand = rng(6);
  for (let n = 0; n < 50; n++) {
    // A point on the surface, as a tool velocity with no rotation.
    const u = [0, 1, 2].map(() => 2 * rand() - 1);
    const len = Math.hypot(...u);
    const v = [0, 1, 2].map((r) => axes.reduce((s, axis, k) => s + axis[r] * radii[k] * (u[k] / len), 0));
    const dq = solve(J, [...v, 0, 0, 0]);
    const used = Math.hypot(...dq.map((w, j) => w / ROBOT.vmax[j]));
    assert.ok(Math.abs(used - 1) < 1e-9, `used ${used}`);
  }
});

test('the ellipsoid flattens at each kind of singularity', () => {
  const thin = (q) => {
    const { radii } = velocityEllipsoid(q.map((v) => v * DEG));
    return Math.min(...radii) / Math.max(...radii);
  };
  const healthy = thin(HOME.map((v) => v / DEG));
  assert.ok(thin([0, 30, -20, 0, 0.5, 0]) < healthy / 5, 'wrist');
  assert.ok(thin([0, 40, -Math.atan2(ROBOT.d4, ROBOT.a3) / DEG + 0.3, 0, 60, 0]) < healthy / 5, 'elbow');
});
