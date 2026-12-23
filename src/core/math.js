// Small vector and matrix helpers. Vectors are [x, y, z]; 3x3 matrices are
// row-major arrays of 9; a pose is { R, p }.

export const DEG = Math.PI / 180;

export const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const scale = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
export const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
export const norm = (a) => Math.hypot(...a);
export const lerp = (a, b, t) => a.map((v, i) => v + (b[i] - v) * t);
export const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
export const wrapAngle = (a) => Math.atan2(Math.sin(a), Math.cos(a));

export const IDENTITY = [1, 0, 0, 0, 1, 0, 0, 0, 1];

export function mul(A, B) {
  const C = new Array(9);
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      C[3 * r + c] = A[3 * r] * B[c] + A[3 * r + 1] * B[3 + c] + A[3 * r + 2] * B[6 + c];
    }
  }
  return C;
}

export const transpose = (A) => [A[0], A[3], A[6], A[1], A[4], A[7], A[2], A[5], A[8]];
export const apply = (R, v) => [
  R[0] * v[0] + R[1] * v[1] + R[2] * v[2],
  R[3] * v[0] + R[4] * v[1] + R[5] * v[2],
  R[6] * v[0] + R[7] * v[1] + R[8] * v[2],
];
export const column = (R, c) => [R[c], R[3 + c], R[6 + c]];

export function rotX(a) {
  const c = Math.cos(a), s = Math.sin(a);
  return [1, 0, 0, 0, c, -s, 0, s, c];
}
export function rotY(a) {
  const c = Math.cos(a), s = Math.sin(a);
  return [c, 0, s, 0, 1, 0, -s, 0, c];
}
export function rotZ(a) {
  const c = Math.cos(a), s = Math.sin(a);
  return [c, -s, 0, s, c, 0, 0, 0, 1];
}

/** Roll, pitch, yaw about fixed X, Y, Z: R = Rz(yaw) Ry(pitch) Rx(roll). */
export const fromRpy = (roll, pitch, yaw) => mul(rotZ(yaw), mul(rotY(pitch), rotX(roll)));

export function toRpy(R) {
  const cp = Math.hypot(R[0], R[3]);
  const pitch = Math.atan2(-R[6], cp);
  if (cp > 1e-9) return [Math.atan2(R[7], R[8]), pitch, Math.atan2(R[3], R[0])];
  // Gimbal lock: only roll -/+ yaw is defined, so put it all in roll.
  return [Math.atan2(-R[5], R[4]), pitch, 0];
}

/** Rotation matrix to rotation vector (axis times angle). */
export function rotLog(R) {
  const c = clamp((R[0] + R[4] + R[8] - 1) / 2, -1, 1);
  const w = [(R[7] - R[5]) / 2, (R[2] - R[6]) / 2, (R[3] - R[1]) / 2];
  const s = norm(w);
  const angle = Math.atan2(s, c);
  if (s > 1e-6) return scale(w, angle / s);
  if (c > 0) return w;
  // Near 180 degrees the skew part vanishes; read the axis from the symmetric part.
  const d = [(R[0] + 1) / 2, (R[4] + 1) / 2, (R[8] + 1) / 2];
  const k = d.indexOf(Math.max(...d));
  const axis = [0, 1, 2].map((i) => (R[3 * k + i] + R[3 * i + k]) / 4 + (i === k ? 0.5 : 0));
  const n = norm(axis);
  const sign = dot(axis, w) < 0 ? -1 : 1;
  return scale(axis, (sign * angle) / n);
}

/** Rotation vector to rotation matrix (Rodrigues). */
export function rotExp(v) {
  const a = norm(v);
  if (a < 1e-12) return [1, -v[2], v[1], v[2], 1, -v[0], -v[1], v[0], 1];
  const [x, y, z] = scale(v, 1 / a);
  const c = Math.cos(a), s = Math.sin(a), t = 1 - c;
  return [
    t * x * x + c, t * x * y - s * z, t * x * z + s * y,
    t * x * y + s * z, t * y * y + c, t * y * z - s * x,
    t * x * z - s * y, t * y * z + s * x, t * z * z + c,
  ];
}

/** Compose two poses: first b, expressed in a. */
export const compose = (a, b) => ({ R: mul(a.R, b.R), p: add(a.p, apply(a.R, b.p)) });
export const invert = (a) => {
  const Rt = transpose(a.R);
  return { R: Rt, p: scale(apply(Rt, a.p), -1) };
};
export const transformPoint = (pose, v) => add(pose.p, apply(pose.R, v));
