// Geometric Jacobian of the tool centre point, and the linear algebra needed
// to read it: determinant, linear solve and singular values.
import { column, cross, sub } from './math.js';
import { fk, ROBOT } from './robot.js';

/** 6x6, rows are [vx, vy, vz, wx, wy, wz] in the base frame, columns are joints. */
export function jacobian(q, robot = ROBOT) {
  const { frames, tcp } = fk(q, robot);
  const J = Array.from({ length: 6 }, () => new Array(6).fill(0));
  for (let i = 0; i < 6; i++) {
    const axis = column(frames[i].R, 2);
    const linear = cross(axis, sub(tcp.p, frames[i].p));
    for (let r = 0; r < 3; r++) {
      J[r][i] = linear[r];
      J[r + 3][i] = axis[r];
    }
  }
  return J;
}

/** Gaussian elimination with partial pivoting. Returns { det, x } for A x = b. */
function eliminate(A, b) {
  const n = A.length;
  const M = A.map((row, i) => [...row, b ? b[i] : 0]);
  let det = 1;
  for (let c = 0; c < n; c++) {
    let pivot = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[pivot][c])) pivot = r;
    if (M[pivot][c] === 0) return { det: 0, x: null };
    if (pivot !== c) {
      [M[pivot], M[c]] = [M[c], M[pivot]];
      det = -det;
    }
    det *= M[c][c];
    for (let r = c + 1; r < n; r++) {
      const f = M[r][c] / M[c][c];
      for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k];
    }
  }
  const x = new Array(n).fill(0);
  for (let r = n - 1; r >= 0; r--) {
    let s = M[r][n];
    for (let k = r + 1; k < n; k++) s -= M[r][k] * x[k];
    x[r] = s / M[r][r];
  }
  return { det, x };
}

export const det = (A) => eliminate(A).det;
export const solve = (A, b) => eliminate(A, b).x;

/**
 * Singular values, largest first, by one-sided Jacobi rotations. Working on the
 * columns directly keeps small values accurate, which matters near singularities.
 */
export function singularValues(A) {
  const cols = A[0].map((_, c) => A.map((row) => row[c]));
  const n = cols.length;
  for (let sweep = 0; sweep < 60; sweep++) {
    let rotated = false;
    for (let i = 0; i < n - 1; i++) {
      for (let j = i + 1; j < n; j++) {
        let a = 0, b = 0, g = 0;
        for (let k = 0; k < cols[i].length; k++) {
          a += cols[i][k] ** 2;
          b += cols[j][k] ** 2;
          g += cols[i][k] * cols[j][k];
        }
        if (Math.abs(g) <= 1e-15 * Math.sqrt(a * b) || g === 0) continue;
        rotated = true;
        const zeta = (b - a) / (2 * g);
        const t = Math.sign(zeta || 1) / (Math.abs(zeta) + Math.sqrt(1 + zeta * zeta));
        const c = 1 / Math.sqrt(1 + t * t);
        const s = c * t;
        for (let k = 0; k < cols[i].length; k++) {
          const u = cols[i][k], v = cols[j][k];
          cols[i][k] = c * u - s * v;
          cols[j][k] = s * u + c * v;
        }
      }
    }
    if (!rotated) break;
  }
  return cols.map((col) => Math.hypot(...col)).sort((x, y) => y - x);
}
