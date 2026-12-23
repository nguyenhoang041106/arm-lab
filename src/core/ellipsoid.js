// The velocity ellipsoid: every tool velocity (without rotating the tool) that
// the joints can produce when the root sum of squares of their speeds, each as
// a share of its limit, is 1. It flattens as the arm nears a singularity.
import { jacobian, solve } from './jacobian.js';
import { ROBOT } from './robot.js';

/** Eigenvalues and unit eigenvectors of a symmetric 3x3 matrix (Jacobi rotations). */
export function symmetricEigen(M) {
  const A = [[M[0], M[1], M[2]], [M[3], M[4], M[5]], [M[6], M[7], M[8]]];
  const V = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  for (let sweep = 0; sweep < 50; sweep++) {
    let off = Math.abs(A[0][1]) + Math.abs(A[0][2]) + Math.abs(A[1][2]);
    if (off <= 1e-15 * (Math.abs(A[0][0]) + Math.abs(A[1][1]) + Math.abs(A[2][2]))) break;
    for (const [p, q] of [[0, 1], [0, 2], [1, 2]]) {
      if (A[p][q] === 0) continue;
      const theta = (A[q][q] - A[p][p]) / (2 * A[p][q]);
      const t = Math.sign(theta || 1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
      const c = 1 / Math.sqrt(t * t + 1), s = t * c;
      for (let k = 0; k < 3; k++) {
        const akp = A[k][p], akq = A[k][q];
        A[k][p] = c * akp - s * akq;
        A[k][q] = s * akp + c * akq;
      }
      for (let k = 0; k < 3; k++) {
        const apk = A[p][k], aqk = A[q][k];
        A[p][k] = c * apk - s * aqk;
        A[q][k] = s * apk + c * aqk;
        const vkp = V[k][p], vkq = V[k][q];
        V[k][p] = c * vkp - s * vkq;
        V[k][q] = s * vkp + c * vkq;
      }
    }
  }
  return {
    values: [A[0][0], A[1][1], A[2][2]],
    vectors: [0, 1, 2].map((c) => [V[0][c], V[1][c], V[2][c]]),
  };
}

/** { radii (m/s), axes (unit vectors) }, or null exactly at a singularity. */
export function velocityEllipsoid(q, robot = ROBOT) {
  const J = jacobian(q, robot);
  // Joint speeds, as shares of their limits, for 1 m/s along X, Y and Z.
  const columns = [0, 1, 2].map((axis) => {
    const twist = [0, 0, 0, 0, 0, 0];
    twist[axis] = 1;
    const dq = solve(J, twist);
    return dq?.map((v, j) => v / robot.vmax[j]);
  });
  if (columns.some((c) => !c || c.some((v) => !Number.isFinite(v)))) return null;
  const M = columns.flatMap((a) => columns.map((b) => a.reduce((s, v, k) => s + v * b[k], 0)));
  const { values, vectors } = symmetricEigen(M);
  return { radii: values.map((v) => 1 / Math.sqrt(Math.max(v, 1e-12))), axes: vectors };
}
