// Finds a collision-free joint-space path when the direct move would hit
// something: RRT-Connect (two trees that grow toward each other), followed by
// shortcutting to remove the zig-zags. Randomness is seeded, so the same
// request always gives the same path.
import { checkTrajectory, collisions } from './collision.js';
import { planJoint } from './trajectory.js';
import { ROBOT } from './robot.js';
import { cloneWorld } from './world.js';

const DEGREE = Math.PI / 180;
const STEP = 12 * DEGREE; // how far a tree grows at a time
const CHECK = 0.5 * DEGREE; // spacing of collision checks along an edge
const ATTEMPTS = 4;

function random(seed) {
  let s = seed >>> 0;
  return () => {
    s = (s + 0x6d2b79f5) >>> 0;
    let t = s;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

const distance = (a, b) => Math.hypot(...a.map((v, i) => v - b[i]));
const between = (a, b, f) => a.map((v, i) => v + (b[i] - v) * f);

function search(from, to, free, edgeFree, rand, robot, iterations) {
  // Sample mostly in the region between start and goal, widening if that fails.
  const sample = (margin) => from.map((v, i) => {
    const lo = Math.max(robot.limits[i][0], Math.min(v, to[i]) - margin);
    const hi = Math.min(robot.limits[i][1], Math.max(v, to[i]) + margin);
    return lo + (hi - lo) * rand();
  });
  const tree = (root) => [{ q: root, parent: null }];
  const nearest = (nodes, q) => nodes.reduce((best, n) => (distance(n.q, q) < distance(best.q, q) ? n : best));
  const extend = (nodes, q) => {
    const base = nearest(nodes, q);
    const d = distance(base.q, q);
    const next = d <= STEP ? q : between(base.q, q, STEP / d);
    if (!free(next) || !edgeFree(base.q, next)) return { node: null };
    const node = { q: next, parent: base };
    nodes.push(node);
    return { node, reached: d <= STEP };
  };
  const branch = (node) => {
    const out = [];
    for (let n = node; n; n = n.parent) out.push(n.q);
    return out;
  };

  let a = tree(from), b = tree(to), forward = true;
  for (let i = 0; i < iterations; i++) {
    const margin = (30 + (150 * i) / iterations) * DEGREE;
    const grown = extend(a, sample(margin));
    if (grown.node) {
      let link = extend(b, grown.node.q);
      while (link.node && !link.reached) link = extend(b, grown.node.q);
      if (link.node) {
        const first = branch(grown.node).reverse();
        const second = branch(link.node).slice(1);
        const path = [...first, ...second];
        return forward ? path : path.reverse();
      }
    }
    [a, b] = [b, a];
    forward = !forward;
  }
  return null;
}

/** Replace detours by straight joint-space edges wherever those are free. */
function shorten(path, edgeFree, rand) {
  let points = [...path];
  // Cut between random points anywhere along the path, not only at its nodes.
  for (let i = 0; i < 150 && points.length > 2; i++) {
    const pick = () => {
      const k = Math.floor(rand() * (points.length - 1));
      return { k, q: between(points[k], points[k + 1], rand()) };
    };
    let [one, two] = [pick(), pick()];
    if (one.k > two.k) [one, two] = [two, one];
    if (two.k <= one.k || !edgeFree(one.q, two.q)) continue;
    const length = (list) => list.slice(1).reduce((sum, q, j) => sum + distance(list[j], q), 0);
    const trial = [...points.slice(0, one.k + 1), one.q, two.q, ...points.slice(two.k + 1)];
    if (length(trial) < length(points) - 1e-3) points = trial;
  }
  // Then drop every node that is not needed.
  for (let i = 1; i < points.length - 1; ) {
    if (edgeFree(points[i - 1], points[i + 1])) points.splice(i, 1);
    else i++;
  }
  return points;
}

/** Joint moves through the waypoints, stopping briefly at each. */
export function chain(waypoints, { speed = 1, robot = ROBOT } = {}) {
  const legs = waypoints.slice(1).map((q, i) => planJoint(waypoints[i], q, { speed, robot }));
  const starts = [0];
  for (const leg of legs) starts.push(starts.at(-1) + leg.duration);
  const duration = starts.at(-1);
  return {
    type: 'path',
    duration,
    waypoints,
    legs,
    limitedBy: null,
    end: [...waypoints.at(-1)],
    sample(t) {
      const clock = Math.max(0, Math.min(duration, t));
      let i = 0;
      while (i < legs.length - 1 && clock > starts[i + 1]) i++;
      return legs[i].sample(clock - starts[i]);
    },
  };
}

/** Returns a trajectory like planJoint's, or { error }. */
export function planAround(from, to, world, {
  opening, speed = 1, robot = ROBOT, seed = 1, iterations = 3000, margin = 0.01,
} = {}) {
  const at = (q, cell) => collisions(q, cell, { opening, robot });
  for (const [q, name] of [[from, 'start'], [to, 'target']]) {
    const hits = at(q, world);
    if (hits.length) return { error: `the ${name} pose is in collision: ${hits[0].text}` };
  }
  // Plan against slightly larger obstacles to keep some distance from them,
  // unless the start or goal is already that close.
  const padded = cloneWorld(world);
  padded.obstacles.forEach((o) => (o.h = o.h.map((v) => v + margin)));
  const cell = at(from, padded).length || at(to, padded).length ? world : padded;
  const free = (q) => at(q, cell).length === 0;
  const edgeFree = (a, b) => {
    const steps = Math.ceil(Math.max(...a.map((v, i) => Math.abs(b[i] - v))) / CHECK);
    for (let i = 1; i <= steps; i++) if (!free(between(a, b, i / steps))) return false;
    return true;
  };
  // The app checks a move again before running it, at other points along it.
  // A path is only returned if it passes that same check.
  const passes = (path) => !checkTrajectory(path, world, { opening, robot });
  if (edgeFree(from, to)) {
    const direct = chain([from, to], { speed, robot });
    if (passes(direct)) return direct;
  }
  for (let attempt = 0; attempt < ATTEMPTS; attempt++) {
    const rand = random(seed + attempt);
    const path = search(from, to, free, edgeFree, rand, robot, iterations);
    if (!path) break;
    const result = chain(shorten(path, edgeFree, rand), { speed, robot });
    if (passes(result)) return result;
  }
  return { error: 'no collision-free path was found' };
}
