import { test } from 'node:test';
import assert from 'node:assert/strict';
import { armShapes, checkTrajectory, collisions } from '../src/core/collision.js';
import { cloneWorld, createWorld } from '../src/core/world.js';
import { planJoint } from '../src/core/trajectory.js';
import { findGrasp } from '../src/core/gripper.js';
import { fk, HOME, ROBOT } from '../src/core/robot.js';
import { chooseSolution, ikAnalytic } from '../src/core/ik.js';
import { DEG, fromRpy, invert, compose } from '../src/core/math.js';
import { assertClose, rng } from './helpers.js';

const q = (...deg) => deg.map((v) => v * DEG);
const down = (x, y, z) => {
  const target = { p: [x, y, z], R: fromRpy(Math.PI, 0, 0) };
  return chooseSolution(ikAnalytic(target, { seed: HOME }), HOME).q;
};

test('the home pose is free', () => {
  assert.deepEqual(collisions(HOME, createWorld()), []);
});

test('the gripper can straddle a part without touching it', () => {
  const world = createWorld();
  const [x, y, z] = world.parts[0].pose.p;
  assert.deepEqual(collisions(down(x, y, z), world, { opening: 0.06 }), []);
});

test('closing narrower than the part counts as touching it', () => {
  const world = createWorld();
  const [x, y, z] = world.parts[0].pose.p;
  const hits = collisions(down(x, y, z), world, { opening: 0.03 });
  assert.ok(hits.some((h) => h.b === 'A'));
});

test('reaching into the table or the barrier is reported', () => {
  const world = createWorld();
  assert.ok(collisions(down(0.35, 0.15, -0.02), world).some((h) => h.b === 'floor'));
  assert.ok(collisions(down(0.40, 0.0, 0.08), world).some((h) => h.b === 'barrier'));
  world.obstacles[0].enabled = false;
  assert.deepEqual(collisions(down(0.40, 0.0, 0.08), world), []);
});

test('a carried part is checked against the barrier', () => {
  const world = createWorld();
  // Tool 50 mm above the barrier top: clear alone, but not with a part below it.
  world.held = { id: 'A', offset: { p: [0, 0, 0.04], R: fromRpy(0, 0, 0) } };
  const pose = down(0.40, 0.0, 0.195);
  assert.ok(collisions(pose, world).some((h) => h.a === 'part' && h.b === 'barrier'));
  world.held = null;
  assert.deepEqual(collisions(pose, world), []);
});

test('folding the arm onto itself is a self-collision', () => {
  const empty = { ...createWorld(), parts: [], obstacles: [] };
  const texts = (pose) => collisions(pose, empty).map((h) => h.text);
  // Folded right back: the gripper meets the upper arm, far above the table.
  assert.ok(texts(q(0, -60, 70, 0, 120, 0)).includes('upper hits gripper'));
  assert.ok(texts(q(0, 60, 70, 0, -120, 0)).includes('base hits forearm'));
});

test('every collision shape moves rigidly with its own link', () => {
  // Which DH frame each shape is fixed to, in the order armShapes lists them.
  const FRAMES = [0, 1, 1, 2, 2, 3, 4, 5, 5, 6, 6, 6];
  const local = (pose) => {
    const { frames } = fk(pose);
    return armShapes(pose, 0.06).flatMap((shape, i) => {
      const back = invert(frames[FRAMES[i]]);
      return (shape.a ? [shape.a, shape.b] : [shape.c]).map(
        (p) => compose(back, { R: [1, 0, 0, 0, 1, 0, 0, 0, 1], p }).p);
    });
  };
  const at0 = local(q(0, 0, 0, 0, 0, 0)).flat();
  assert.equal(armShapes(HOME, 0.06).length, FRAMES.length);
  assertClose(local(q(30, 20, -40, 50, 60, 70)).flat(), at0, 1e-12, 'shape in link frame');
});

test('every self-collision pair that is checked has a pose that triggers it', () => {
  const empty = { ...createWorld(), parts: [], obstacles: [] };
  const rand = rng(5);
  const seen = new Set();
  for (let i = 0; i < 40000; i++) {
    const pose = ROBOT.limits.map(([lo, hi]) => lo + (hi - lo) * rand());
    for (const h of collisions(pose, empty)) if (h.b !== 'floor') seen.add(`${h.a} ${h.b}`);
  }
  // Upper arm against wrist is checked too, but the elbow limit keeps them apart.
  for (const pair of ['base forearm', 'base wrist', 'base tool', 'shoulder wrist', 'shoulder tool',
    'upper tool', 'forearm tool']) assert.ok(seen.has(pair), `${pair} never seen`);
});

test('the wrist bent right back puts the gripper into the forearm', () => {
  const empty = { ...createWorld(), parts: [], obstacles: [] };
  assert.ok(collisions(q(0, 0, 10, 160, 120, 120), empty).some((h) => h.a === 'forearm' && h.b === 'tool'));
});

test('checking does not write anything into the cell', () => {
  const world = createWorld();
  collisions(down(0.40, 0.0, 0.08), world);
  assert.deepEqual(world, createWorld());
});

test('an obstacle enlarged after a check is checked at its new size', () => {
  const world = createWorld();
  const pose = down(0.40, 0.0, 0.30);
  assert.deepEqual(collisions(pose, world), []);
  const bigger = cloneWorld(world);
  bigger.obstacles[0].h = [0.11, 0.012, 0.6];
  assert.ok(collisions(pose, bigger).some((h) => h.b === 'barrier'));
});

test('a move that starts in contact may back out but may not hit anything new', () => {
  const world = createWorld();
  const touching = down(0.38, -0.12, 0.01); // fingertips in the table
  const options = { opening: 0.06, ignoreStart: true };
  assert.ok(collisions(touching, world).some((h) => h.b === 'floor'));
  assert.equal(checkTrajectory(planJoint(touching, down(0.38, -0.12, 0.2)), world, options), null);
  const through = checkTrajectory(planJoint(touching, down(0.38, 0.22, 0.1)), world, options);
  assert.ok(through?.hits.some((h) => h.b === 'barrier'), 'drove through the barrier');
  const stays = checkTrajectory(planJoint(touching, down(0.30, -0.12, 0.01)), world, options);
  assert.ok(stays?.hits.some((h) => h.b === 'floor'), 'ended still in contact');
});

test('consecutive collision samples are never more than the stated step apart', () => {
  // Slow, then very fast, then slow: the step size has to shrink in time.
  const calls = [];
  const path = { duration: 1, sample: (t) => {
    calls.push(t);
    return { q: HOME.map((v, i) => v + (i === 0 ? Math.atan(60 * (t - 0.5)) : 0)) };
  } };
  checkTrajectory(path, createWorld(), { opening: 0.06 });
  const accepted = [];
  for (const t of calls) {
    while (accepted.length && accepted.at(-1) >= t) accepted.pop();
    accepted.push(t);
  }
  const angles = accepted.map((t) => Math.atan(60 * (t - 0.5)));
  const worst = Math.max(...angles.slice(1).map((v, i) => Math.abs(v - angles[i])));
  assert.ok(worst <= 0.0087 + 1e-12, `${worst / DEG} deg`);
});

test('a part with another resting on it cannot be pulled out from underneath', () => {
  const world = createWorld();
  const [x, y, z] = world.parts[0].pose.p;
  world.parts[1].pose.p = [x, y, z + 0.04];
  assert.match(findGrasp(world, down(x, y, z)).error ?? '', /part B is on top of part A/);
  assert.equal(findGrasp(world, down(x, y, z + 0.04)).id, 'B');
});

test('a trajectory through the barrier is stopped at the first contact', () => {
  const world = createWorld();
  const from = down(0.38, -0.22, 0.08), to = down(0.38, 0.22, 0.08);
  const path = { duration: 2, sample: (t) => ({ q: from.map((v, i) => v + (to[i] - v) * (t / 2)) }) };
  const hit = checkTrajectory(path, world, { opening: 0.06 });
  assert.ok(hit && hit.t > 0 && hit.t < 1.2, `t = ${hit?.t}`);
  assert.ok(hit.hits.some((h) => h.b === 'barrier'));
  world.obstacles[0].enabled = false;
  assert.equal(checkTrajectory(path, world, { opening: 0.06 }), null);
});
