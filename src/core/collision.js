// Collision model of the arm and the checks against itself and the cell.
// Links are capsules; the gripper, parts and obstacles are boxes.
import { add, column, compose, scale, transformPoint } from './math.js';
import { fk, ROBOT } from './robot.js';
import { boxBox, boxCorners, segmentBox, segmentSegment } from './geometry.js';
import { partBox } from './world.js';

// Link groups. `visual` names the meshes that are painted red on a hit.
export const GROUPS = {
  base: ['base'],
  shoulder: ['column', 'shoulder'],
  upper: ['upper'],
  forearm: ['elbow', 'offset', 'elbowBall', 'forearm'],
  wrist: ['wrist', 'wristBall', 'hand', 'flange'],
  tool: ['palm', 'fingerL', 'fingerR'],
};

// Neighbours in the chain always touch at their joint, so they are not checked.
const SELF_PAIRS = [
  ['base', 'forearm'], ['base', 'wrist'], ['base', 'tool'],
  ['shoulder', 'forearm'], ['shoulder', 'wrist'], ['shoulder', 'tool'],
  ['upper', 'wrist'], ['upper', 'tool'],
  ['forearm', 'tool'],
];

export function armShapes(q, opening, robot = ROBOT) {
  const { frames, flange } = fk(q, robot);
  const P = frames.map((f) => f.p);
  const axis = (i) => column(frames[i].R, 2);
  const capsule = (link, a, b, r) => ({ link, a, b, r });
  const drum = (link, centre, dir, half, r) =>
    capsule(link, add(centre, scale(dir, -half)), add(centre, scale(dir, half)), r);
  const toolBox = (x, y, z, h) => ({ link: 'tool', c: transformPoint(flange, [x, y, z]), R: flange.R, h });
  const finger = opening / 2 + 0.006;
  return [
    capsule('base', [0, 0, 0.02], [0, 0, 0.07], 0.085),
    capsule('shoulder', [0, 0, 0.11], P[1], 0.062),
    drum('shoulder', P[1], axis(1), 0.045, 0.068),
    capsule('upper', P[1], P[2], 0.050),
    drum('forearm', P[2], axis(2), 0.030, 0.056),
    capsule('forearm', P[2], P[3], 0.047),
    capsule('forearm', P[3], P[4], 0.045),
    drum('wrist', P[4], axis(4), 0.025, 0.036),
    capsule('wrist', P[4], add(flange.p, scale(axis(6), -0.012)), 0.030),
    toolBox(0, 0, 0.020, [0.022, 0.045, 0.020]),
    toolBox(0, finger, 0.0675, [0.010, 0.006, 0.0275]),
    toolBox(0, -finger, 0.0675, [0.010, 0.006, 0.0275]),
  ];
}

/** A sphere around a shape: cheap to compare, and never smaller than the shape. */
function bounds(shape) {
  if (shape.a) {
    const c = [0, 1, 2].map((i) => (shape.a[i] + shape.b[i]) / 2);
    return { c, r: Math.hypot(...shape.a.map((v, i) => v - c[i])) + shape.r };
  }
  return { c: shape.c, r: Math.hypot(...shape.h) };
}

function shapesTouch(a, b, tolerance) {
  const one = (a.bounds ??= bounds(a)), two = (b.bounds ??= bounds(b));
  const gap = Math.hypot(one.c[0] - two.c[0], one.c[1] - two.c[1], one.c[2] - two.c[2]);
  if (gap > one.r + two.r) return false;
  if (a.a && b.a) return segmentSegment(a.a, a.b, b.a, b.b) < a.r + b.r - tolerance;
  if (a.a) return segmentBox(a.a, a.b, b) < a.r - tolerance;
  if (b.a) return segmentBox(b.a, b.b, a) < b.r - tolerance;
  return boxBox(a, b, tolerance);
}

function belowFloor(shape, tolerance) {
  if (shape.a) return Math.min(shape.a[2], shape.b[2]) - shape.r < -tolerance;
  return boxCorners(shape).some((c) => c[2] < -tolerance);
}

/** The carried part as a box in the base frame. */
export function heldBox(world, q, robot = ROBOT) {
  if (!world.held) return null;
  const part = world.parts.find((p) => p.id === world.held.id);
  return { link: 'part', ...partBox(part, compose(fk(q, robot).tcp, world.held.offset)) };
}

/**
 * Everything that overlaps at pose q, as a list of { a, b, text }.
 * `a` and `b` are link groups, 'floor', 'part' or the id of an obstacle or part.
 */
export function collisions(q, world, { opening = 0.06, tolerance = 0.0005, robot = ROBOT } = {}) {
  const arm = armShapes(q, opening, robot);
  const held = heldBox(world, q, robot);
  const hits = new Map();
  const report = (a, b, text) => hits.set(`${a}|${b}`, { a, b, text });
  const label = (link) => (link === 'part' ? `part ${world.held.id}` : link === 'tool' ? 'gripper' : link);

  for (const [one, two] of SELF_PAIRS) {
    const first = arm.filter((s) => s.link === one), second = arm.filter((s) => s.link === two);
    if (first.some((s) => second.some((t) => shapesTouch(s, t, tolerance)))) {
      report(one, two, `${label(one)} hits ${label(two)}`);
    }
  }
  // The carried part is part of the arm, except that the gripper holds it.
  if (held) {
    for (const s of arm) {
      if (s.link !== 'tool' && shapesTouch(held, s, tolerance)) report('part', s.link, `${label('part')} hits ${s.link}`);
    }
  }
  const moving = held ? [...arm, held] : arm;
  const solids = [
    // A copy, so that the bounding sphere is cached on it and not on the cell.
    ...world.obstacles.filter((o) => o.enabled).map((o) => ({ id: o.id, name: o.id, box: { c: o.c, R: o.R, h: o.h } })),
    ...world.parts.filter((p) => p.id !== world.held?.id)
      .map((p) => ({ id: p.id, name: `part ${p.id}`, box: partBox(p) })),
  ];
  for (const s of moving) {
    // The base and shoulder stand on the table and never leave it.
    if (s.link !== 'base' && s.link !== 'shoulder' && belowFloor(s, tolerance)) {
      report(s.link, 'floor', `${label(s.link)} hits the table`);
    }
    for (const solid of solids) {
      if (s.link !== 'base' && shapesTouch(s, solid.box, tolerance)) {
        report(s.link, solid.id, `${label(s.link)} hits ${solid.name}`);
      }
    }
  }
  return [...hits.values()];
}

/**
 * First collision along a trajectory, or null. Samples so that no joint moves
 * more than `maxStep` radians between checks; anything thinner than the motion
 * in one step could be missed.
 *
 * With `ignoreStart`, contacts that exist at the start are allowed until they
 * clear, so that the arm can back out. A new contact, one that comes back, or
 * one still there at the end is reported.
 */
export function checkTrajectory(trajectory, world, { opening, robot = ROBOT, maxStep = 0.0087, ignoreStart = false } = {}) {
  const { duration } = trajectory;
  const pair = (hit) => `${hit.a}|${hit.b}`;
  let t = 0;
  let previous = trajectory.sample(0).q;
  let dt = duration / Math.max(1, Math.ceil(duration / 0.01));
  let tolerated = new Set(ignoreStart ? collisions(previous, world, { opening, robot }).map(pair) : []);
  for (;;) {
    const found = collisions(previous, world, { opening, robot });
    const fresh = found.filter((hit) => !tolerated.has(pair(hit)));
    if (fresh.length) return { t, q: previous, hits: fresh };
    if (t >= duration) return found.length ? { t, q: previous, hits: found } : null;
    tolerated = new Set(found.map(pair));
    let next = Math.min(duration, t + dt);
    let q = trajectory.sample(next).q;
    const change = () => Math.max(...q.map((v, i) => Math.abs(v - previous[i])));
    for (let tries = 0; change() > maxStep && tries < 40; tries++) {
      next = t + (next - t) * Math.min(0.5, (0.9 * maxStep) / change());
      q = trajectory.sample(next).q;
    }
    dt = Math.min((next - t) * 1.5, 0.02);
    t = next;
    previous = q;
  }
}
