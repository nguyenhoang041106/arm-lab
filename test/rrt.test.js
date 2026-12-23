import { test } from 'node:test';
import assert from 'node:assert/strict';
import { planAround } from '../src/core/rrt.js';
import { planJoint } from '../src/core/trajectory.js';
import { collisions, checkTrajectory } from '../src/core/collision.js';
import { createWorld } from '../src/core/world.js';
import { findGrasp } from '../src/core/gripper.js';
import { HOME, ROBOT } from '../src/core/robot.js';
import { chooseSolution, ikAnalytic } from '../src/core/ik.js';
import { fromRpy } from '../src/core/math.js';
import { assertClose } from './helpers.js';

const down = (x, y, z) =>
  chooseSolution(ikAnalytic({ p: [x, y, z], R: fromRpy(Math.PI, 0, 0) }, { seed: HOME }), HOME).q;
const from = down(0.38, -0.22, 0.08), to = down(0.38, 0.22, 0.08);

function assertFree(trajectory, world, opening) {
  // Checked much more finely than the planner does it.
  for (let i = 0; i <= 4000; i++) {
    const { q } = trajectory.sample((trajectory.duration * i) / 4000);
    assert.deepEqual(collisions(q, world, { opening }), [], `at sample ${i}`);
    q.forEach((v, j) => assert.ok(v >= ROBOT.limits[j][0] - 1e-9 && v <= ROBOT.limits[j][1] + 1e-9));
  }
}

test('the direct joint move really does hit the barrier', () => {
  assert.ok(checkTrajectory(planJoint(from, to), createWorld(), { opening: 0.06 }));
});

test('the planner finds a free path around the barrier', () => {
  const world = createWorld();
  const path = planAround(from, to, world, { opening: 0.06 });
  assert.ok(!path.error, path.error);
  assertClose(path.sample(0).q, from, 1e-12);
  assertClose(path.sample(path.duration).q, to, 1e-12);
  assertFree(path, world, 0.06);
});

test('it also works while carrying a part', () => {
  const world = createWorld();
  const pick = down(0.38, -0.22, 0.02);
  const grasp = findGrasp(world, pick);
  world.held = { id: grasp.id, offset: grasp.offset };
  const path = planAround(down(0.38, -0.22, 0.08), to, world, { opening: grasp.width });
  assert.ok(!path.error, path.error);
  assertFree(path, world, grasp.width);
});

test('the same request gives the same path', () => {
  const a = planAround(from, to, createWorld(), { opening: 0.06 });
  const b = planAround(from, to, createWorld(), { opening: 0.06 });
  assert.equal(a.duration, b.duration);
  assertClose(a.sample(a.duration / 3).q, b.sample(b.duration / 3).q, 0);
});

test('a free move stays a single direct move', () => {
  const path = planAround(HOME, from, createWorld(), { opening: 0.06 });
  assert.equal(path.waypoints.length, 2);
  assert.equal(path.duration, planJoint(HOME, from).duration);
});

test('a goal inside an obstacle is refused, not searched for', () => {
  const inside = down(0.40, 0.0, 0.08);
  assert.match(planAround(from, inside, createWorld(), { opening: 0.06 }).error, /target.*barrier/);
});

test('velocity limits hold along the whole path', () => {
  const path = planAround(from, to, createWorld(), { opening: 0.06, speed: 0.5 });
  const h = 1e-4;
  for (let t = h; t < path.duration - h; t += 0.005) {
    const a = path.sample(t - h).q, b = path.sample(t + h).q;
    b.forEach((v, j) => assert.ok(Math.abs(v - a[j]) / (2 * h) <= 0.5 * ROBOT.vmax[j] * 1.001));
  }
});
