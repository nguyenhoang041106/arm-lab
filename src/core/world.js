// The work cell: a table surface at z = 0, an optional barrier, and parts that
// the gripper can carry.
import { IDENTITY } from './math.js';

export const GRIPPER = { open: 0.060 }; // clear distance between open fingers, metres

export function createWorld() {
  const cube = (id, x, y, color) => ({
    id, color, size: [0.04, 0.04, 0.04], pose: { R: IDENTITY, p: [x, y, 0.02] },
  });
  return {
    parts: [cube('A', 0.38, -0.22, 0x3ccf7f), cube('B', 0.30, -0.28, 0x55c2ff), cube('C', 0.46, -0.28, 0xffc247)],
    pads: [{ id: 'drop', p: [0.38, 0.22, 0], size: [0.20, 0.14] }],
    obstacles: [{ id: 'barrier', c: [0.40, 0, 0.07], h: [0.11, 0.012, 0.07], R: IDENTITY, enabled: true }],
    held: null, // { id, offset }: the carried part and its pose in the tool frame
  };
}

export const cloneWorld = (world) => structuredClone(world);
export const partBox = (part, pose = part.pose) => ({ c: pose.p, R: pose.R, h: part.size.map((v) => v / 2) });
