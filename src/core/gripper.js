// What closing and opening the gripper does to the parts in the cell.
import { add, column, compose, dot, invert, norm, rotZ, sub } from './math.js';
import { fk, ROBOT } from './robot.js';
import { boxBox, boxCorners } from './geometry.js';
import { GRIPPER, partBox } from './world.js';

const WITHIN = { across: 0.008, height: 0.012, tilt: 5, yaw: 10 }; // metres and degrees
const degrees = (cosine) => (Math.acos(Math.max(-1, Math.min(1, cosine))) * 180) / Math.PI;

/**
 * The part that would be picked up at pose q: { id, offset, width }, or
 * { error } saying why the grip fails.
 */
export function findGrasp(world, q, robot = ROBOT) {
  const tcp = fk(q, robot).tcp;
  let nearest = null;
  for (const part of world.parts) {
    const d = sub(part.pose.p, tcp.p);
    const distance = norm(d);
    if (!nearest || distance < nearest.distance) nearest = { part, d, distance };
  }
  if (!nearest || nearest.distance > 0.04) return { error: 'there is nothing between the fingers' };
  const { part, d } = nearest;
  if (degrees(-column(tcp.R, 2)[2]) > WITHIN.tilt) return { error: 'the gripper must point straight down' };
  if (Math.hypot(d[0], d[1]) > WITHIN.across || Math.abs(d[2]) > WITHIN.height) {
    return { error: `the grip point is ${(1000 * norm(d)).toFixed(0)} mm from the centre of part ${part.id}` };
  }
  // The finger axis must be square to one of the part's side faces.
  const finger = column(tcp.R, 1);
  const along = Math.max(Math.abs(dot(finger, column(part.pose.R, 0))), Math.abs(dot(finger, column(part.pose.R, 1))));
  if (degrees(along) > WITHIN.yaw) return { error: `the fingers are turned ${degrees(along).toFixed(0)}° from the faces of part ${part.id}` };
  // Pulling a part from under another would leave the upper one in the air.
  const above = {
    c: add(part.pose.p, [0, 0, part.size[2] / 2 + 0.002]), R: part.pose.R,
    h: [part.size[0] / 2, part.size[1] / 2, 0.002],
  };
  const resting = world.parts.find((other) => other !== part
    && other.pose.p[2] > part.pose.p[2] && boxBox(above, partBox(other), 0.0005));
  if (resting) return { error: `part ${resting.id} is on top of part ${part.id}` };
  return { id: part.id, offset: compose(invert(tcp), part.pose), width: part.size[1] };
}

/**
 * Open the gripper at pose q. The carried part falls straight down onto the
 * highest surface under it and ends level. Returns the fall height in metres.
 */
export function release(world, q, robot = ROBOT) {
  if (!world.held) return 0;
  const part = world.parts.find((p) => p.id === world.held.id);
  const pose = compose(fk(q, robot).tcp, world.held.offset);
  const x = column(pose.R, 0);
  const R = rotZ(Math.atan2(x[1], x[0]));
  const half = part.size[2] / 2;
  const supports = [
    ...world.parts.filter((p) => p !== part).map((p) => partBox(p)),
    ...world.obstacles.filter((o) => o.enabled),
  ];
  // Top of whatever overlaps the part's footprint, starting from the table.
  let floor = 0;
  for (const box of supports) {
    const corners = boxCorners(box).map((c) => c[2]);
    const top = Math.max(...corners), bottom = Math.min(...corners);
    const slab = { c: [pose.p[0], pose.p[1], (top + bottom) / 2], R, h: [part.size[0] / 2, part.size[1] / 2, (top - bottom) / 2] };
    if (top > floor && bottom < pose.p[2] && boxBox(slab, box, 0.002)) floor = top;
  }
  const fall = pose.p[2] - half - floor;
  part.pose = { R, p: [pose.p[0], pose.p[1], floor + half] };
  world.held = null;
  return fall;
}

