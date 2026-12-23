import { test } from 'node:test';
import assert from 'node:assert/strict';
import { fk, ROBOT } from '../src/core/robot.js';
import { jacobian, det, singularValues } from '../src/core/jacobian.js';
import { HOME } from '../src/core/robot.js';
import { ikAnalytic, ikNumeric, chooseSolution } from '../src/core/ik.js';
import { fixtures, assertClose, rng, sameAngles, wrap } from './helpers.js';

const randomQ = (rand) => ROBOT.limits.map(([lo, hi]) => lo + (hi - lo) * rand());

test('forward kinematics matches the reference library on 200 poses', () => {
  for (const [n, c] of fixtures.fk.entries()) {
    const { p, R } = fk(c.q).tcp;
    assertClose(p, c.p, 1e-9, `pose ${n} position`);
    assertClose(R, c.R, 1e-9, `pose ${n} rotation`);
  }
});

test('wrist-centre reach equals the published 580 mm', () => {
  const L = Math.hypot(ROBOT.a3, ROBOT.d4);
  assert.ok(Math.abs(ROBOT.a2 + L - 0.580) < 1e-4);
});

test('Jacobian matches the reference library', () => {
  for (const [n, c] of fixtures.fk.entries()) {
    assertClose(jacobian(c.q).flat(), c.J, 1e-9, `pose ${n} jacobian`);
  }
});

test('determinant equals the closed form for a spherical wrist', () => {
  const rand = rng(7);
  const { a2, a3, d4 } = ROBOT;
  const L = Math.hypot(a3, d4), phi = Math.atan2(d4, a3);
  for (let n = 0; n < 200; n++) {
    const q = randomQ(rand);
    const r = a2 * Math.sin(q[1]) + L * Math.sin(q[1] + q[2] + phi);
    const expected = a2 * L * Math.abs(Math.sin(q[2] + phi) * r * Math.sin(q[4]));
    assert.ok(Math.abs(Math.abs(det(jacobian(q))) - expected) < 1e-10);
  }
});

test('product of singular values equals |det|', () => {
  const rand = rng(8);
  for (let n = 0; n < 50; n++) {
    const J = jacobian(randomQ(rand));
    const s = singularValues(J);
    assert.equal(s.length, 6);
    for (let i = 1; i < 6; i++) assert.ok(s[i - 1] >= s[i]);
    assert.ok(Math.abs(s.reduce((a, b) => a * b, 1) - Math.abs(det(J))) < 1e-9);
  }
});

test('analytic IK finds the same 8 solutions as a numeric search', () => {
  for (const [n, target] of fixtures.ik.entries()) {
    const sols = ikAnalytic(target, { seed: [0, 0, 0, 0, 0, 0] });
    assert.equal(sols.length, 8, `target ${n}`);
    for (const ref of target.solutions) {
      assert.ok(sols.some((s) => sameAngles(s.q, ref, 1e-6)), `target ${n}: reference solution missing`);
    }
  }
});

test('every analytic solution reproduces the pose, 500 random poses', () => {
  const rand = rng(2);
  for (let n = 0; n < 500; n++) {
    const q = randomQ(rand);
    const target = fk(q).tcp;
    const sols = ikAnalytic(target, { seed: q });
    for (const s of sols) {
      const got = fk(s.q).tcp;
      assertClose(got.p, target.p, 1e-8, `case ${n} position`);
      assertClose(got.R, target.R, 1e-7, `case ${n} rotation`);
    }
    const best = chooseSolution(sols, q);
    assert.ok(best, `case ${n}: a pose made from legal joints must be solvable`);
    assertClose(best.q, q, 1e-6, `case ${n} seed recovery`);
  }
});

test('solutions within limits are flagged correctly', () => {
  const rand = rng(3);
  for (let n = 0; n < 100; n++) {
    const q = randomQ(rand);
    for (const s of ikAnalytic(fk(q).tcp, { seed: q })) {
      const inside = s.q.every((v, i) => v >= ROBOT.limits[i][0] - 1e-9 && v <= ROBOT.limits[i][1] + 1e-9);
      assert.equal(s.withinLimits, inside);
    }
  }
});

test('axis 6 turns the short way from the seed, using its +/-400 degree range', () => {
  const q = [0.1, 0.2, -0.3, 0.4, 0.8, 6.0];
  const best = chooseSolution(ikAnalytic(fk(q).tcp, { seed: q }), q);
  assertClose(best.q, q, 1e-8);
});

test('unreachable target returns no solution', () => {
  const target = { p: [1.5, 0, 0.3], R: fk([0, 0, 0, 0, 0.5, 0]).tcp.R };
  assert.equal(ikAnalytic(target, { seed: [0, 0, 0, 0, 0, 0] }).length, 0);
});

test('wrist singularity keeps axis 4 at the seed and still reaches the pose', () => {
  const q = [0.2, 0.3, -0.2, 0.7, 0, -0.4];
  const target = fk(q).tcp;
  const sols = ikAnalytic(target, { seed: q });
  assert.ok(sols.some((s) => s.wristSingular));
  const best = chooseSolution(sols, q);
  assertClose(best.q, q, 1e-7);
});

test('numeric IK converges to the analytic answer', () => {
  const rand = rng(4);
  let solved = 0;
  for (let n = 0; n < 40; n++) {
    const q = randomQ(rand);
    q[4] = 0.8;
    const seed = q.map((v) => v + 0.2 * (rand() - 0.5));
    const res = ikNumeric(fk(q).tcp, seed);
    if (!res.converged) continue;
    solved++;
    const got = fk(res.q).tcp, want = fk(q).tcp;
    assertClose(got.p, want.p, 1e-6);
    assertClose(got.R, want.R, 1e-5);
    const analytic = ikAnalytic(want, { seed: res.q });
    assert.ok(analytic.some((s) => s.q.every((v, i) => Math.abs(wrap(v - res.q[i])) < 1e-4)));
  }
  assert.ok(solved >= 36, `only ${solved} of 40 converged`);
});

test('with the wrist centre right over axis 1, joint 1 is free and IK still finds a way', () => {
  const rand = rng(11);
  const L = Math.hypot(ROBOT.a3, ROBOT.d4), phi = Math.atan2(ROBOT.d4, ROBOT.a3);
  let tried = 0, missed = 0;
  while (tried < 300) {
    const q = ROBOT.limits.map(([lo, hi]) => lo + (hi - lo) * rand());
    // Choose q2 so that the wrist centre sits on the base axis.
    const beta = q[2] + phi;
    q[1] = Math.atan2(-L * Math.sin(beta), ROBOT.a2 + L * Math.cos(beta));
    if (q[1] < ROBOT.limits[1][0] || q[1] > ROBOT.limits[1][1]) continue;
    tried++;
    const solutions = ikAnalytic(fk(q).tcp, { seed: HOME });
    const best = chooseSolution(solutions, HOME);
    if (!best) missed++;
    else assertClose(fk(best.q).tcp.p, fk(q).tcp.p, 1e-9, 'position');
  }
  assert.equal(missed, 0);
});
