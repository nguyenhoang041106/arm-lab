import { test } from 'node:test';
import assert from 'node:assert/strict';
import { cartesianJog } from '../src/core/jog.js';
import { fk, HOME } from '../src/core/robot.js';
import { DEG, apply, mul, rotZ, rotX } from '../src/core/math.js';
import { assertClose } from './helpers.js';

test('a base-frame step moves the tool exactly that far and keeps its orientation', () => {
  const before = fk(HOME).tcp;
  const { q } = cartesianJog(HOME, { frame: 'base', kind: 'move', axis: 1, amount: 0.02 });
  const after = fk(q).tcp;
  assertClose(after.p, [before.p[0], before.p[1] + 0.02, before.p[2]], 1e-9);
  assertClose(after.R, before.R, 1e-9);
});

test('a tool-frame step follows the tool axes', () => {
  const before = fk(HOME).tcp;
  const { q } = cartesianJog(HOME, { frame: 'tool', kind: 'move', axis: 2, amount: -0.03 });
  const dir = apply(before.R, [0, 0, 1]);
  assertClose(fk(q).tcp.p, before.p.map((v, i) => v - 0.03 * dir[i]), 1e-9);
});

test('turns are applied about base or tool axes', () => {
  const before = fk(HOME).tcp;
  const base = fk(cartesianJog(HOME, { frame: 'base', kind: 'turn', axis: 2, amount: 5 * DEG }).q).tcp;
  assertClose(base.R, mul(rotZ(5 * DEG), before.R), 1e-8);
  assertClose(base.p, before.p, 1e-9);
  const tool = fk(cartesianJog(HOME, { frame: 'tool', kind: 'turn', axis: 0, amount: 5 * DEG }).q).tcp;
  assertClose(tool.R, mul(before.R, rotX(5 * DEG)), 1e-8);
});

test('a step through the wrist singularity is refused with a reason', () => {
  const q = [0, 0.3, 0, 0, 0.0005, 0];
  // Rolling about the lost direction needs axes 4 and 6 to jump.
  const res = cartesianJog(q, { frame: 'base', kind: 'turn', axis: 2, amount: 5 * DEG });
  assert.ok(res.error, 'expected a refusal');
  assert.match(res.error, /J4|J6|singular|limit/);
});

test('a step out of reach says so', () => {
  const res = cartesianJog(HOME, { frame: 'base', kind: 'move', axis: 0, amount: 1 });
  assert.equal(res.error, 'out of reach');
});
