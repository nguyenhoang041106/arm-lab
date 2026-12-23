import { test } from 'node:test';
import assert from 'node:assert/strict';
import { NAME, parseProgram } from '../src/core/program.js';
import { compile, teach } from '../src/core/interpreter.js';
import { defaultPoints, PROGRAMS } from '../src/core/examples.js';
import { createWorld } from '../src/core/world.js';
import { collisions } from '../src/core/collision.js';
import { findGrasp, release } from '../src/core/gripper.js';
import { fk, HOME } from '../src/core/robot.js';
import { chooseSolution, ikAnalytic } from '../src/core/ik.js';
import { DEG, fromRpy } from '../src/core/math.js';
import { assertClose } from './helpers.js';

const points = defaultPoints();
const run = (name) => {
  const { instructions, errors } = parseProgram(PROGRAMS[name], points);
  assert.deepEqual(errors, []);
  return compile(instructions, points, { q: HOME, world: createWorld() });
};
const where = (world, id) => world.parts.find((p) => p.id === id).pose.p;
const downAt = (p, yaw = 0) =>
  chooseSolution(ikAnalytic({ p, R: fromRpy(Math.PI, 0, yaw) }, { seed: HOME }), HOME).q;

test('pick and place ends with the three parts on the pad', () => {
  const result = run('Pick and place');
  assert.equal(result.error, null);
  assert.deepEqual(result.notes, []);
  assertClose(where(result.world, 'A'), [0.38, 0.22, 0.02], 1e-6, 'A');
  assertClose(where(result.world, 'B'), [0.32, 0.22, 0.02], 1e-6, 'B');
  assertClose(where(result.world, 'C'), [0.44, 0.22, 0.02], 1e-6, 'C');
  assert.equal(result.world.held, null);
  assertClose(result.q, HOME, 1e-9);
});

test('nothing collides at any instant of the pick and place program', () => {
  const result = run('Pick and place');
  for (const segment of result.segments) {
    for (let t = 0; t <= segment.duration; t += 0.01) {
      const { q, opening } = segment.sample(t);
      const hits = collisions(q, segment.world, { opening });
      assert.deepEqual(hits, [], `line ${segment.line} at ${t.toFixed(2)} s`);
    }
  }
});

test('segments join without jumps', () => {
  const { segments } = run('Pick and place');
  let previous = HOME;
  for (const s of segments) {
    assertClose(s.sample(0).q, previous, 1e-6, `start of line ${s.line}`);
    previous = s.sample(s.duration).q;
  }
});

test('the tower example stacks the parts', () => {
  const result = run('Stack a tower');
  assert.equal(result.error, null);
  assertClose(where(result.world, 'A'), [0.38, 0.22, 0.02], 1e-6);
  assertClose(where(result.world, 'B'), [0.38, 0.22, 0.06], 1e-6);
  assertClose(where(result.world, 'C'), [0.38, 0.22, 0.10], 1e-6);
});

test('MOVEAUTO carries a part round the barrier without touching it', () => {
  const result = run('Find a way round');
  assert.equal(result.error, null);
  assertClose(where(result.world, 'A'), [0.38, 0.22, 0.02], 1e-6);
  for (const segment of result.segments) {
    for (let t = 0; t <= segment.duration; t += 0.005) {
      const { q, opening } = segment.sample(t);
      assert.deepEqual(collisions(q, segment.world, { opening }), [], `line ${segment.line} at ${t.toFixed(2)} s`);
    }
  }
});

test('the barrier example is refused at the offending line', () => {
  const result = run('Barrier mistake');
  assert.equal(result.error.line, 3);
  assert.match(result.error.message, /barrier/);
});

test('compiling does not change the cell that was passed in', () => {
  const world = createWorld();
  const before = JSON.stringify(world);
  compile(parseProgram(PROGRAMS['Pick and place'], points).instructions, points, { q: HOME, world });
  assert.equal(JSON.stringify(world), before);
});

test('parser errors carry the line number', () => {
  const { errors } = parseProgram('HOME\nMOVEJ nowhere\nWAIT soon\nJUMP\nMOVEL PICK_A UP\nEND\nSPEED 0', points);
  assert.deepEqual(errors.map((e) => e.line), [2, 3, 4, 5, 6, 7]);
});

test('names that exist on every object are not points', () => {
  assert.equal(parseProgram('MOVEJ constructor', points).errors.length, 1);
});

test('REPEAT runs its block, and must be closed', () => {
  const ok = parseProgram('REPEAT 3\n  WAIT 1\n  REPEAT 2\n    HOME\n  END\nEND', points);
  assert.deepEqual(ok.errors, []);
  assert.equal(ok.instructions.length, 9);
  assert.equal(parseProgram('REPEAT 2\nHOME', points).errors[0].line, 1);
});

test('gripping needs a part, a downward tool and square fingers', () => {
  const world = createWorld();
  const [x, y] = world.parts[0].pose.p;
  assert.match(findGrasp(world, HOME).error, /nothing/);
  assert.match(findGrasp(world, downAt([x, y, 0.02], 45 * DEG)).error, /turned/);
  assert.match(findGrasp(world, downAt([x + 0.02, y, 0.02])).error, /mm from/);
  assert.equal(findGrasp(world, downAt([x, y, 0.02])).id, 'A');
  assert.equal(findGrasp(world, downAt([x, y, 0.02], 90 * DEG)).id, 'A');
});

test('a part released in mid air falls and the drop is reported', () => {
  const world = createWorld();
  const [x, y] = world.parts[0].pose.p;
  const grasp = findGrasp(world, downAt([x, y, 0.02]));
  world.held = { id: grasp.id, offset: grasp.offset };
  const fall = release(world, downAt([0.45, 0.15, 0.12]));
  assert.ok(Math.abs(fall - 0.1) < 1e-6, `fall ${fall}`);
  assertClose(where(world, 'A'), [0.45, 0.15, 0.02], 1e-6);
});

test('a taught point records joints and tool pose', () => {
  const point = teach(HOME);
  assertClose(point.q, HOME, 0);
  assertClose(point.pose.p, fk(HOME).tcp.p, 0);
});

test('a point cannot be called __proto__', () => {
  assert.equal(NAME.test('__proto__'), false);
  assert.equal(NAME.test('_a'), true);
});
