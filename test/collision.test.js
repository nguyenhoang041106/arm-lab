import { test } from 'node:test';
import assert from 'node:assert/strict';
import { armShapes, checkTrajectory, collisions } from '../src/core/collision.js';
import { createWorld } from '../src/core/world.js';
import { fk, HOME, ROBOT } from '../src/core/robot.js';
import { chooseSolution, ikAnalytic } from '../src/core/ik.js';
import { DEG, fromRpy } from '../src/core/math.js';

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

test('every collision shape follows forward kinematics', () => {
  const pose = q(30, 20, -40, 50, 60, 70);
  const shapes = armShapes(pose, 0.06);
  const { wrist } = fk(pose);
  assert.ok(shapes.some((s) => s.a && s.a.every((v, i) => Math.abs(v - wrist[i]) < 1e-12)));
  assert.equal(shapes.filter((s) => s.link === 'tool').length, 3);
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
