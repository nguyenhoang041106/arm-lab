import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';

export const fixtures = JSON.parse(
  readFileSync(new URL('./fixtures/kinematics.json', import.meta.url), 'utf8'),
);

export function assertClose(actual, expected, tol, label = 'value') {
  assert.equal(actual.length, expected.length, `${label}: length`);
  for (let i = 0; i < actual.length; i++) {
    assert.ok(
      Math.abs(actual[i] - expected[i]) <= tol,
      `${label}[${i}]: ${actual[i]} differs from ${expected[i]} by more than ${tol}`,
    );
  }
}

/** Deterministic random numbers, so a failing case can be reproduced. */
export function rng(seed = 1) {
  let s = seed >>> 0;
  return () => {
    s = (s + 0x6d2b79f5) >>> 0;
    let t = s;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
export const sameAngles = (a, b, tol) => a.every((v, i) => Math.abs(wrap(v - b[i])) <= tol);
