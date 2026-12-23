import { test } from 'node:test';
import assert from 'node:assert/strict';
import { segmentSegment, segmentBox, boxBox, pointBox } from '../src/core/geometry.js';
import { add, lerp, norm, rotExp, sub, apply } from '../src/core/math.js';
import { rng } from './helpers.js';

const rand = rng(11);
const point = (k = 1) => [0, 1, 2].map(() => k * (2 * rand() - 1));
const box = () => ({ c: point(0.5), R: rotExp(point(3)), h: [0, 1, 2].map(() => 0.05 + 0.3 * rand()) });

test('segment-segment distance matches brute-force sampling', () => {
  for (let n = 0; n < 150; n++) {
    const [a, b, c, d] = [point(), point(), point(), point()];
    let best = Infinity;
    for (let i = 0; i <= 120; i++) {
      for (let j = 0; j <= 120; j++) best = Math.min(best, norm(sub(lerp(a, b, i / 120), lerp(c, d, j / 120))));
    }
    const got = segmentSegment(a, b, c, d);
    assert.ok(got <= best + 1e-12, 'never larger than a sampled distance');
    assert.ok(best - got < 0.03, `sampled ${best}, got ${got}`);
  }
});

test('parallel and zero-length segments', () => {
  assert.ok(Math.abs(segmentSegment([0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0]) - 1) < 1e-12);
  assert.ok(Math.abs(segmentSegment([0, 0, 0], [0, 0, 0], [3, 4, 0], [3, 4, 0]) - 5) < 1e-12);
  assert.ok(Math.abs(segmentSegment([0, 0, 0], [1, 0, 0], [2, 0, 0], [3, 0, 0]) - 1) < 1e-12);
});

test('segment-box distance matches brute-force sampling', () => {
  for (let n = 0; n < 200; n++) {
    const b = box(), p = point(), q = point();
    let best = Infinity;
    for (let i = 0; i <= 2000; i++) best = Math.min(best, pointBox(lerp(p, q, i / 2000), b));
    const got = segmentBox(p, q, b);
    assert.ok(got <= best + 1e-9);
    assert.ok(best - got < 0.002, `sampled ${best}, got ${got}`);
  }
});

test('box overlap agrees with sampling points inside both boxes', () => {
  const inside = (p, b, shrink) => pointBox(p, { ...b, h: b.h.map((v) => v - shrink) }) === 0;
  let overlapping = 0, separate = 0;
  for (let n = 0; n < 300; n++) {
    const a = box(), b = box();
    let hit = false;
    for (let i = 0; i <= 24 && !hit; i++) {
      for (let j = 0; j <= 24 && !hit; j++) {
        for (let k = 0; k <= 24 && !hit; k++) {
          const local = [a.h[0] * (i / 12 - 1), a.h[1] * (j / 12 - 1), a.h[2] * (k / 12 - 1)];
          hit = inside(add(a.c, apply(a.R, local)), b, 0);
        }
      }
    }
    if (hit) {
      overlapping++;
      assert.ok(boxBox(a, b, 0), `case ${n}: a shared point exists but no overlap reported`);
    } else if (!boxBox(a, b, 0)) separate++;
  }
  assert.ok(overlapping > 30 && separate > 30, `${overlapping} overlapping, ${separate} separate`);
});

test('boxes that only touch are not a collision', () => {
  const a = { c: [0, 0, 0], R: rotExp([0, 0, 0]), h: [0.5, 0.5, 0.5] };
  assert.equal(boxBox(a, { ...a, c: [1, 0, 0] }, 0.0005), false);
  assert.equal(boxBox(a, { ...a, c: [0.99, 0, 0] }, 0.0005), true);
});
