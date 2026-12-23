// The arm: a generic 6-axis robot with a spherical wrist. Link lengths, joint
// ranges and joint speeds follow ABB's published figures for the IRB 120.
// Accelerations are not published there; the values below are assumptions.
import { DEG, IDENTITY, column } from './math.js';

export const ROBOT = {
  d1: 0.290, // floor to shoulder axis
  a2: 0.270, // upper arm
  a3: 0.070, // elbow offset
  d4: 0.302, // elbow to wrist centre
  d6: 0.072, // wrist centre to flange
  tool: 0.080, // flange to the grip point between the fingers
  limits: [[-165, 165], [-110, 110], [-110, 70], [-160, 160], [-120, 120], [-400, 400]]
    .map(([lo, hi]) => [lo * DEG, hi * DEG]),
  vmax: [250, 250, 250, 320, 320, 420].map((v) => v * DEG), // rad/s
  amax: [600, 500, 600, 1200, 1200, 1500].map((v) => v * DEG), // rad/s^2, assumed
  tcpVmax: 1.0, // m/s, assumed limit for straight-line moves
  tcpAmax: 3.0, // m/s^2, assumed
};

export const HOME = [0, 0, 0, 0, 90, 0].map((v) => v * DEG);

/** Standard Denavit-Hartenberg rows [theta, d, a, alpha] for joint values q. */
export function dhRows(q, robot = ROBOT) {
  const H = Math.PI / 2;
  return [
    [q[0], robot.d1, 0, -H],
    [q[1] - H, 0, robot.a2, 0],
    [q[2], 0, robot.a3, -H],
    [q[3], robot.d4, 0, H],
    [q[4], 0, 0, -H],
    [q[5], robot.d6, 0, 0],
  ];
}

/** One DH link: Rz(theta) Tz(d) Tx(a) Rx(alpha), applied after `frame`. */
function step(frame, [theta, d, a, alpha]) {
  const ct = Math.cos(theta), st = Math.sin(theta);
  const ca = Math.cos(alpha), sa = Math.sin(alpha);
  const L = [ct, -st * ca, st * sa, st, ct * ca, -ct * sa, 0, sa, ca];
  const t = [a * ct, a * st, d];
  const R = frame.R;
  const out = new Array(9);
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      out[3 * r + c] = R[3 * r] * L[c] + R[3 * r + 1] * L[3 + c] + R[3 * r + 2] * L[6 + c];
    }
  }
  const p = [0, 1, 2].map(
    (r) => frame.p[r] + R[3 * r] * t[0] + R[3 * r + 1] * t[1] + R[3 * r + 2] * t[2],
  );
  return { R: out, p };
}

/**
 * Forward kinematics. Returns the base frame plus the frame after each joint
 * (frames[0..6], frames[6] is the flange) and the tool centre point pose.
 */
export function fk(q, robot = ROBOT) {
  const frames = [{ R: IDENTITY, p: [0, 0, 0] }];
  for (const row of dhRows(q, robot)) frames.push(step(frames.at(-1), row));
  const flange = frames[6];
  const z = column(flange.R, 2);
  const tcp = { R: flange.R, p: flange.p.map((v, i) => v + z[i] * robot.tool) };
  return { frames, flange, tcp, wrist: frames[4].p };
}
