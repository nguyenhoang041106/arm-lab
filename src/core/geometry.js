// Distance and overlap tests for the two collision shapes: capsules (a segment
// with a radius) and oriented boxes { c: centre, R: axes, h: half sizes }.
import { apply, column, cross, dot, lerp, norm, sub, transpose, clamp } from './math.js';

/** Shortest distance between segments ab and cd. */
export function segmentSegment(a, b, c, d) {
  const u = sub(b, a), v = sub(d, c), w = sub(a, c);
  const A = dot(u, u), E = dot(v, v), F = dot(v, w);
  let s = 0, t = 0;
  if (A < 1e-18 && E < 1e-18) return norm(w);
  if (A < 1e-18) t = clamp(F / E, 0, 1);
  else {
    const C = dot(u, w);
    if (E < 1e-18) s = clamp(-C / A, 0, 1);
    else {
      const B = dot(u, v);
      const denom = A * E - B * B; // zero when parallel: then keep s = 0
      s = denom > 1e-12 * A * E ? clamp((B * F - C * E) / denom, 0, 1) : 0;
      t = (B * s + F) / E;
      if (t < 0) {
        t = 0;
        s = clamp(-C / A, 0, 1);
      } else if (t > 1) {
        t = 1;
        s = clamp((B - C) / A, 0, 1);
      }
    }
  }
  return norm(sub(lerp(a, b, s), lerp(c, d, t)));
}

/** Distance from a point to a box; 0 inside. */
export function pointBox(p, box) {
  const { R, c, h } = box;
  const dx = p[0] - c[0], dy = p[1] - c[1], dz = p[2] - c[2];
  // How far the point lies beyond the box along each of the box's own axes.
  const ex = Math.max(0, Math.abs(R[0] * dx + R[3] * dy + R[6] * dz) - h[0]);
  const ey = Math.max(0, Math.abs(R[1] * dx + R[4] * dy + R[7] * dz) - h[1]);
  const ez = Math.max(0, Math.abs(R[2] * dx + R[5] * dy + R[8] * dz) - h[2]);
  return Math.sqrt(ex * ex + ey * ey + ez * ez);
}

/**
 * Distance from segment ab to a box. The distance to a convex box is a convex
 * function along the segment, so a ternary search finds its minimum.
 */
export function segmentBox(a, b, box) {
  let lo = 0, hi = 1;
  const point = [0, 0, 0];
  const at = (t) => {
    for (let k = 0; k < 3; k++) point[k] = a[k] + (b[k] - a[k]) * t;
    return pointBox(point, box);
  };
  for (let i = 0; i < 50; i++) {
    const m1 = lo + (hi - lo) / 3, m2 = hi - (hi - lo) / 3;
    if (at(m1) <= at(m2)) hi = m2;
    else lo = m1;
  }
  return at((lo + hi) / 2);
}

export function boxCorners(box) {
  const out = [];
  for (const x of [-1, 1]) {
    for (const y of [-1, 1]) {
      for (const z of [-1, 1]) {
        const local = apply(box.R, [x * box.h[0], y * box.h[1], z * box.h[2]]);
        out.push(local.map((v, i) => v + box.c[i]));
      }
    }
  }
  return out;
}

/**
 * Separating axis test. True when the boxes overlap by more than `tolerance`,
 * so surfaces that merely rest on each other do not count.
 */
export function boxBox(a, b, tolerance = 0.0005) {
  const A = [0, 1, 2].map((i) => column(a.R, i));
  const B = [0, 1, 2].map((i) => column(b.R, i));
  const axes = [...A, ...B];
  for (const u of A) for (const v of B) axes.push(cross(u, v));
  const between = sub(b.c, a.c);
  for (const axis of axes) {
    const length = norm(axis);
    if (length < 1e-8) continue; // parallel edges give no new axis
    const reach = (box, E) => box.h.reduce((sum, h, i) => sum + h * Math.abs(dot(E[i], axis)), 0);
    const overlap = (reach(a, A) + reach(b, B) - Math.abs(dot(between, axis))) / length;
    if (overlap <= tolerance) return false;
  }
  return true;
}
