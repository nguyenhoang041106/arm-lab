import { test } from 'node:test';
import assert from 'node:assert/strict';
import { planJoint, planLinear, trapezoid } from '../src/core/trajectory.js';
import { fk, HOME, ROBOT } from '../src/core/robot.js';
import { chooseSolution, ikAnalytic } from '../src/core/ik.js';
import { DEG, column, cross, fromRpy, mul, norm, rotExp, scale, sub } from '../src/core/math.js';
import { assertClose } from './helpers.js';

const q = (...deg) => deg.map((v) => v * DEG);
const down = (x, y, z) => ({ p: [x, y, z], R: fromRpy(Math.PI, 0, 0) });
const solve = (pose) => chooseSolution(ikAnalytic(pose, { seed: HOME }), HOME).q;

/** Peak |velocity| and |acceleration| of each joint as a share of its limit, by finite differences. */
function peaks(trajectory, dt = 0.001) {
  const v = new Array(6).fill(0), a = new Array(6).fill(0);
  const at = (t) => trajectory.sample(t).q;
  for (let t = dt; t + dt <= trajectory.duration; t += dt) {
    const before = at(t - dt), now = at(t), after = at(t + dt);
    for (let j = 0; j < 6; j++) {
      v[j] = Math.max(v[j], Math.abs(after[j] - before[j]) / (2 * dt) / ROBOT.vmax[j]);
      a[j] = Math.max(a[j], Math.abs(after[j] - 2 * now[j] + before[j]) / dt ** 2 / ROBOT.amax[j]);
    }
  }
  return { v: Math.max(...v), a: Math.max(...a) };
}

test('trapezoid durations match the textbook formulas', () => {
  // Long move: T = L/v + v/a. Short move (never reaches v): T = 2 sqrt(L/a).
  assert.ok(Math.abs(trapezoid(90, 45, 90).duration - 2.5) < 1e-12);
  assert.ok(Math.abs(trapezoid(10, 45, 90).duration - 2 * Math.sqrt(10 / 90)) < 1e-12);
  const p = trapezoid(90, 45, 90);
  assert.equal(p.at(0).s, 0);
  assert.ok(Math.abs(p.at(p.duration).s - 90) < 1e-12);
  assert.ok(Math.abs(p.at(p.duration / 2).v - 45) < 1e-12);
});

test('a single-joint move takes the time its speed and acceleration allow', () => {
  const t = planJoint(q(-75, 0, 0, 0, 90, 0), q(75, 0, 0, 0, 90, 0));
  const [v, a] = [ROBOT.vmax[0], ROBOT.amax[0]];
  assert.ok(Math.abs(t.duration - ((150 * DEG) / v + v / a)) < 1e-9);
  assert.equal(t.limitedBy, 'J1');
});

test('joint moves arrive together and respect every limit', () => {
  const from = q(-60, -10, 10, -90, 60, -200), to = q(80, 40, -60, 100, -50, 150);
  const t = planJoint(from, to);
  assertClose(t.sample(0).q, from, 1e-12);
  assertClose(t.sample(t.duration).q, to, 1e-12);
  const half = t.sample(t.duration / 2).q;
  assertClose(half, from.map((v, i) => (v + to[i]) / 2), 1e-9);
  const p = peaks(t);
  assert.ok(p.v <= 1.001 && p.a <= 1.01, `v ${p.v} a ${p.a}`);
  assert.ok(Math.max(p.v, p.a) > 0.99, 'at least one limit is used fully');
});

test('the speed override slows a move without breaking limits', () => {
  const full = planJoint(HOME, q(90, 30, -30, 0, 45, 0));
  const slow = planJoint(HOME, q(90, 30, -30, 0, 45, 0), { speed: 0.25 });
  // Axis 1 moves furthest: T = L/v + v/a with a quarter of the speed.
  const slowOne = planJoint(q(0, 0, 0, 0, 90, 0), q(90, 0, 0, 0, 90, 0), { speed: 0.25 });
  const v = 0.25 * ROBOT.vmax[0];
  assert.ok(Math.abs(slowOne.duration - ((90 * DEG) / v + v / ROBOT.amax[0])) < 1e-9);
  assert.ok(slow.duration > full.duration * 1.5);
  assert.ok(peaks(slow).v <= 0.2501);
});

test('a zero-length move has zero duration', () => {
  assert.equal(planJoint(HOME, HOME).duration, 0);
  assert.equal(planLinear(HOME, fk(HOME).tcp).duration, 0);
});

test('a straight-line move keeps the tool on the line', () => {
  const start = down(0.35, -0.25, 0.10), end = down(0.42, 0.25, 0.20);
  const t = planLinear(solve(start), end);
  assert.ok(!t.error, t.error);
  assertClose(fk(t.sample(0).q).tcp.p, start.p, 1e-9);
  assertClose(fk(t.sample(t.duration).q).tcp.p, end.p, 1e-9);
  const line = sub(end.p, start.p);
  const unit = scale(line, 1 / norm(line));
  for (let i = 0; i <= 500; i++) {
    const got = fk(t.sample((t.duration * i) / 500).q).tcp;
    assert.ok(norm(cross(sub(got.p, start.p), unit)) < 2e-5, 'off the line');
    assertClose(got.R, start.R, 2e-4);
  }
});

test('when only the tool speed limit binds, the time is the trapezoid on the line', () => {
  const robot = { ...ROBOT, tcpVmax: 0.1, tcpAmax: 0.4 };
  const start = down(0.38, -0.10, 0.15), end = down(0.38, 0.10, 0.15);
  const t = planLinear(solve(start), end, { robot });
  const expected = trapezoid(0.2, 0.1, 0.4).duration;
  assert.ok(Math.abs(t.duration - expected) / expected < 0.005, `${t.duration} vs ${expected}`);
  let top = 0;
  for (let i = 1; i < 1000; i++) {
    const h = t.duration / 1000;
    const a = fk(t.sample((i - 0.5) * h).q).tcp.p, b = fk(t.sample((i + 0.5) * h).q).tcp.p;
    top = Math.max(top, norm(sub(b, a)) / h);
  }
  assert.ok(top <= 0.1 * 1.002 && top > 0.099, `tool speed ${top}`);
});

test('straight-line moves respect joint limits and are close to time-optimal', () => {
  const t = planLinear(solve(down(0.30, -0.30, 0.05)), down(0.45, 0.30, 0.30));
  const p = peaks(t);
  assert.ok(p.v <= 1.01 && p.a <= 1.05, `v ${p.v} a ${p.a}`);
  // Time-optimal motion always has some limit active.
  assert.ok(t.saturation > 0.95, `a limit is active only ${t.saturation} of the path`);
});

test('passing near the wrist singularity slows the tool and names the joint', () => {
  // Start and end either side of a line that passes close to axis-5 straight.
  const from = q(-25, 35, -20, 0, 4, 0);
  const target = fk(from).tcp;
  const end = { R: target.R, p: [target.p[0], target.p[1] + 0.25, target.p[2]] };
  const t = planLinear(from, end);
  assert.ok(!t.error, t.error);
  const free = trapezoid(0.25, ROBOT.tcpVmax, ROBOT.tcpAmax).duration;
  assert.ok(t.duration > 1.15 * free, `${t.duration} vs unconstrained ${free}`);
  assert.match(t.limitedBy, /J[456]/);
  const p = peaks(t, 0.0005);
  assert.ok(p.v <= 1.02 && p.a <= 1.1, `v ${p.v} a ${p.a}`);
});

test('a line that needs a wrist flip is refused', () => {
  // Start exactly at the wrist singularity and turn about the direction the
  // wrist has lost: axis 4 would have to jump by 90 degrees before moving.
  const from = q(0, 30, -20, 0, 0, 0);
  const { frames, tcp } = fk(from);
  const lost = column(frames[3].R, 0);
  const t = planLinear(from, { p: tcp.p, R: mul(rotExp(scale(lost, 20 * DEG)), tcp.R) });
  assert.match(t.error ?? '', /singularity/);
});

test('a line out of reach or past a joint limit is refused with a reason', () => {
  assert.match(planLinear(HOME, down(0.9, 0, 0.2)).error, /reach/);
  const nearLimit = q(160, 30, -20, 0, 60, 0);
  const p = fk(nearLimit).tcp;
  assert.match(planLinear(nearLimit, { R: p.R, p: [p.p[0] - 0.05, -p.p[1] - 0.2, p.p[2]] }).error, /limit|singular|reach/);
});

/** Peak joint speed and acceleration shares, read from the planner's joint velocities. */
function velocityPeaks(trajectory, dt = 2e-5, every = 2e-4) {
  let v = 0, a = 0;
  for (let t = dt; t + dt <= trajectory.duration; t += every) {
    const before = trajectory.sample(t - dt).qd, after = trajectory.sample(t + dt).qd;
    for (let j = 0; j < 6; j++) {
      v = Math.max(v, Math.abs(after[j]) / ROBOT.vmax[j]);
      a = Math.max(a, Math.abs(after[j] - before[j]) / (2 * dt) / ROBOT.amax[j]);
    }
  }
  return { v, a };
}

// Lines that start or pass next to a singularity, where the joint rates change
// many times over within a few millimetres. Found by tools/checks/stress.mjs.
const HARD_LINES = [
  { q: [-0.13850186680440002, 0.7946874304444531, -1.3378448158459282, 1.9298599505021028, 1.0402691107059079, 6.6115792389151435],
    p: [0.5404157826863121, -0.06279681976945398, 0.5751252214068843],
    R: [0.777565503285122, 0.17773183283532262, 0.6031610760799736, -0.6274793052772284, 0.28150055449984357, 0.7259663623509613, -0.04076284521180643, -0.9429574928984221, 0.3304081673278684] },
  { q: [0.7295655125929592, 1.0287920833997481, 0.7968440560683128, -1.231278345828831, 0.0006515720091608834, 0.8801651955434533],
    p: [0.21084505451613345, 0.31058262475026116, 0.06364989457029681],
    R: [0.557199971973694, 0.6255494824925998, -0.546091600544959, 0.5539674108955118, -0.7699369300834928, -0.31672895566924375, -0.6185857247772838, -0.1260355848435171, -0.7755428630674871] },
  { q: [2.473166447404829, 0.7134168964817711, -1.32856302561068, -0.19051243919636285, 1.11277375135617, 4.814564372724983],
    p: [-0.30223987976611416, 0.16251482379721816, 0.6523265218495321],
    R: [-0.6115216505554506, -0.733470751081908, -0.2967523011019115, -0.7744281542757508, 0.4779709291325463, 0.41449345564100837, -0.1621798531476441, 0.4832850589574569, -0.8603099714762675] },
];

test('lines next to a singularity still respect the joint speed and acceleration limits', () => {
  HARD_LINES.forEach(({ q: from, p, R }, n) => {
    const t = planLinear(from, { p, R });
    if (t.error) return assert.match(t.error, /singularity/, `line ${n}`);
    const peak = velocityPeaks(t);
    assert.ok(peak.v <= 1.02 && peak.a <= 1.1, `line ${n}: v ${peak.v.toFixed(3)} a ${peak.a.toFixed(3)}`);
  });
});

test('a line that runs into a joint limit says so, not that there is a singularity', () => {
  const pose = (x, y, z, yaw) => ({ p: [x, y, z], R: fromRpy(Math.PI, 0, yaw) });
  const from = chooseSolution(ikAnalytic(pose(0.3, -0.4, 0.3, Math.PI), { seed: HOME }), HOME).q;
  assert.match(planLinear(from, pose(0.3, 0.4, 0.3, 0)).error ?? '', /joint limit on J6 at 9[45] %/);
});

test('a line that only grazes a joint limit between grid points is refused', () => {
  const from = [-2.0347631326461078, 1.6812681594352288, 1.0484456333353394, -1.5602253665786394, -0.5618573671345837, -6.944405419718651];
  const t = planLinear(from, {
    p: [0.2448561623589558, 0.07919547735099389, 0.05440565436142332],
    R: [0.5784990408602437, 0.14719641677112094, 0.8022917640194996, -0.25623257574558966, -0.9009991499516699, 0.3500648495824008, 0.7743924888908457, -0.4080854649164938, -0.4835106270531504],
  });
  if (t.error) return assert.match(t.error, /joint limit on J5/);
  for (let i = 0; i <= 20000; i++) {
    t.sample((t.duration * i) / 20000).q.forEach((v, j) =>
      assert.ok(v >= ROBOT.limits[j][0] - 1e-9 && v <= ROBOT.limits[j][1] + 1e-9, `J${j + 1} at ${i}`));
  }
});
