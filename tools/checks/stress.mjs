// Random straight-line moves and IK round trips, checked from the outside:
// node tools/checks/stress.mjs [lines]
import { planLinear } from '../../src/core/trajectory.js';
import { fk, ROBOT } from '../../src/core/robot.js';
import { chooseSolution, ikAnalytic } from '../../src/core/ik.js';
import { DEG, add, cross, mul, norm, rotExp, scale, sub } from '../../src/core/math.js';
import { rng } from '../../test/helpers.js';

const rand = rng(Number(process.argv[3] ?? 99));
const lines = Number(process.argv[2] ?? 500);
const randomQ = () => ROBOT.limits.map(([lo, hi]) => lo + (hi - lo) * rand());

// Inverse kinematics round trips.
let ikWorst = 0, ikMissed = 0;
for (let n = 0; n < 100000; n++) {
  const q = randomQ();
  const target = fk(q).tcp;
  const best = chooseSolution(ikAnalytic(target, { seed: q }), q);
  if (!best) { ikMissed++; continue; }
  const got = fk(best.q).tcp;
  ikWorst = Math.max(ikWorst, norm(sub(got.p, target.p)), ...got.R.map((v, i) => Math.abs(v - target.R[i])));
}
console.log(`IK: 100000 reachable poses, ${ikMissed} not solved, worst error ${ikWorst.toExponential(1)} (m or matrix entry)`);

// Straight lines.
const refused = new Map();
let planned = 0, offLine = 0, overV = 0, overA = 0, overLimit = 0, endError = 0;
const share = [], aShare = [];
for (let n = 0; n < lines; n++) {
  const q = randomQ();
  const start = fk(q).tcp;
  const step = [0, 1, 2].map(() => 0.4 * (rand() - 0.5));
  const turn = [0, 1, 2].map(() => 60 * DEG * (rand() - 0.5));
  const end = { p: add(start.p, step), R: mul(rotExp(turn), start.R) };
  const t = planLinear(q, end);
  if (t.error) {
    const kind = t.error.replace(/ at .*| on .*/, '');
    refused.set(kind, (refused.get(kind) ?? 0) + 1);
    continue;
  }
  planned++;
  const unit = scale(step, 1 / norm(step));
  const dt = 0.0005;
  let v = 0, a = 0;
  for (let time = dt; time + dt <= t.duration; time += dt) {
    const [p, c, x] = [t.sample(time - dt).q, t.sample(time).q, t.sample(time + dt).q];
    for (let j = 0; j < 6; j++) {
      v = Math.max(v, Math.abs(x[j] - p[j]) / (2 * dt) / ROBOT.vmax[j]);
      a = Math.max(a, Math.abs(x[j] - 2 * c[j] + p[j]) / dt ** 2 / ROBOT.amax[j]);
      overLimit = Math.max(overLimit, ROBOT.limits[j][0] - c[j], c[j] - ROBOT.limits[j][1]);
    }
    offLine = Math.max(offLine, norm(cross(sub(fk(c).tcp.p, start.p), unit)));
  }
  share.push(v);
  aShare.push(a);
  overV = Math.max(overV, v);
  overA = Math.max(overA, a);
  endError = Math.max(endError, norm(sub(fk(t.sample(t.duration).q).tcp.p, end.p)));
}
const pct = (list, p) => [...list].sort((x, y) => x - y)[Math.floor(p * (list.length - 1))];
console.log(`Lines: ${lines}, planned ${planned}, refused`, Object.fromEntries(refused));
console.log(`  furthest from the line ${(offLine * 1000).toFixed(4)} mm, end error ${(endError * 1000).toExponential(1)} mm, past a joint limit by ${(overLimit / DEG).toFixed(4)} deg`);
console.log(`  peak joint speed / limit: median ${pct(share, 0.5).toFixed(3)}, 99th ${pct(share, 0.99).toFixed(3)}, worst ${overV.toFixed(3)}`);
console.log(`  peak joint accel / limit: median ${pct(aShare, 0.5).toFixed(3)}, 99th ${pct(aShare, 0.99).toFixed(3)}, worst ${overA.toFixed(3)}`);
