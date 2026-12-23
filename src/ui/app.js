// Wires the panels to the robot core and the 3D view.
import { DEG, fromRpy, toRpy } from '../core/math.js';
import { dhRows, fk, HOME, ROBOT } from '../core/robot.js';
import { chooseSolution, ikAnalytic } from '../core/ik.js';
import { cartesianJog, whyUnreachable } from '../core/jog.js';
import { LIMITS, singularity } from '../core/singularity.js';
import { planJoint, planLinear } from '../core/trajectory.js';
import { armShapes, checkTrajectory, collisions, GROUPS, heldBox } from '../core/collision.js';
import { createWorld } from '../core/world.js';
import { velocityEllipsoid } from '../core/ellipsoid.js';
import { planAround } from '../core/rrt.js';
import { $, $$, el } from './dom.js';
import { Scene } from './scene.js';
import { Player } from './player.js';
import { legend, lineChart } from './plot.js';
import { initPendant } from './pendant.js';

const scene = new Scene($('#viewport'));
let pendant = null;
const player = new Player();
const state = { q: [...HOME], opening: 0.06, world: createWorld() };
const speed = () => Number($('#speed').value) / 100;
// Rounding first avoids "-0.0".
const fixed = (v, digits) => (Math.round(v * 10 ** digits) / 10 ** digits + 0).toFixed(digits);
const deg = (v, digits = 1) => fixed(v / DEG, digits);
const mm = (v) => fixed(v * 1000, 1);

// ---------------------------------------------------------------- messages
let messageTimer;
function say(text, kind = 'error') {
  const box = $('#message');
  box.hidden = !text;
  box.textContent = text ?? '';
  box.classList.toggle('info', kind === 'info');
  clearTimeout(messageTimer);
  if (text) messageTimer = setTimeout(() => (box.hidden = true), 6000);
}

// ---------------------------------------------------------------- tabs
$$('#tabs button').forEach((button) => button.addEventListener('click', () => {
  $$('#tabs button').forEach((b) => b.setAttribute('aria-selected', b === button));
  $$('.tab').forEach((t) => (t.hidden = t.id !== `tab-${button.dataset.tab}`));
  $('#panel').scrollTop = 0;
  say(null);
  if (button.dataset.tab !== 'target') leaveTarget();
  else refreshSolutions();
}));
$$('[data-view]').forEach((b) => b.addEventListener('click', () => scene.view(b.dataset.view)));

// ---------------------------------------------------------------- joints
const jointRows = ROBOT.limits.map((limit, i) => {
  const [lo, hi] = limit.map((v) => Math.round(v / DEG) * DEG);
  const slider = el('input', { type: 'range', min: deg(lo, 0), max: deg(hi, 0), step: 0.1, 'aria-label': `Joint ${i + 1}` });
  const number = el('input', { type: 'number', min: deg(lo, 0), max: deg(hi, 0), step: 1, 'aria-label': `Joint ${i + 1} degrees` });
  const set = (value) => {
    interrupt();
    const degrees = Math.min(hi / DEG, Math.max(lo / DEG, Number(value) || 0));
    const q = [...state.q];
    q[i] = degrees * DEG;
    setQ(q);
  };
  slider.addEventListener('input', () => set(slider.value));
  number.addEventListener('change', () => {
    if (number.value !== '') set(number.value);
    number.value = deg(state.q[i]); // show the angle after limits, or the old one
  });
  $('#joints').append(
    el('div', { class: 'joint' },
      el('strong', {}, `J${i + 1}`), slider, number,
      el('span', { class: 'range' }, el('span', {}, `${deg(lo, 0)}°`), el('span', {}, `${deg(hi, 0)}°`))),
  );
  return { slider, number };
});
$('#goHome').addEventListener('click', () => move(planJoint(state.q, HOME, { speed: speed() })));
$('#goZero').addEventListener('click', () => move(planJoint(state.q, [0, 0, 0, 0, 0, 0], { speed: speed() })));

// ---------------------------------------------------------------- Cartesian jog
const STEPS = { 1: [0.001, 1], 10: [0.01, 5], 50: [0.05, 15] };
for (const [kind, names] of [['move', ['X', 'Y', 'Z']], ['turn', ['Rx', 'Ry', 'Rz']]]) {
  for (const sign of [1, -1]) {
    // Row order: all plus buttons, then all minus buttons.
    names.forEach((name, axis) => {
      const button = el('button', { 'data-kind': kind, 'data-axis': axis, 'data-sign': sign },
        `${name}${sign > 0 ? '+' : '−'}`);
      button.addEventListener('click', () => {
        const [metres, degrees] = STEPS[$('#jogStep').value];
        const amount = sign * (kind === 'move' ? metres : degrees * DEG);
        interrupt();
        const result = cartesianJog(state.q, { frame: $('#jogFrame').value, kind, axis, amount });
        if (result.error) say(`Cannot jog: ${result.error}.`);
        else {
          say(null);
          setQ(result.q);
        }
      });
      $('#jogPad').append(button);
    });
  }
}

// ---------------------------------------------------------------- target and solutions
const fields = ['X mm', 'Y mm', 'Z mm', 'Roll °', 'Pitch °', 'Yaw °'].map((label) => {
  const input = el('input', { type: 'number', step: 1 });
  input.addEventListener('change', () => {
    showTarget(readTarget());
    refreshSolutions();
  });
  $('#targetInputs').append(el('label', {}, label, input));
  return input;
});
let solutions = [];
let selected = -1;
let targetPose = fk(HOME).tcp;

const readTarget = () => {
  const v = fields.map((f) => Number(f.value) || 0);
  return { p: v.slice(0, 3).map((n) => n / 1000), R: fromRpy(v[3] * DEG, v[4] * DEG, v[5] * DEG) };
};
function showTarget(pose, { fill = false } = {}) {
  targetPose = pose;
  scene.setTarget(pose);
  if (fill) [...pose.p.map(mm), ...toRpy(pose.R).map((a) => deg(a))].forEach((v, i) => (fields[i].value = v));
}
function describe(s) {
  return `${s.shoulder} · elbow ${s.elbow} · ${s.wrist}`;
}
function refreshSolutions() {
  solutions = ikAnalytic(targetPose, { seed: state.q });
  const best = chooseSolution(solutions, state.q);
  selected = best ? solutions.indexOf(best) : -1;
  renderSolutions();
}
function renderSolutions() {
  const list = $('#solutions');
  list.replaceChildren();
  if (!solutions.length) list.append(el('li', {}, 'No solution: the target is out of reach.'));
  solutions.forEach((s, i) => {
    const tags = [];
    if (s.withinLimits) tags.push(el('span', { class: 'tag ok' }, 'within limits'));
    else tags.push(el('span', { class: 'tag bad' }, whyUnreachable([s])));
    if (s.wristSingular || s.elbowSingular || s.shoulderSingular) tags.push(el('span', { class: 'tag warn' }, 'singular'));
    const button = el('button', { 'aria-pressed': String(i === selected), onclick: () => { selected = i; renderSolutions(); } },
      `${i + 1}. ${describe(s)}`, ...tags,
      el('span', { class: 'angles' }, s.q.map((v, j) => `J${j + 1} ${deg(v, 0)}°`).join('  ')));
    list.append(el('li', {}, button));
  });
  const chosen = solutions[selected];
  const moved = chosen && chosen.q.some((v, i) => Math.abs(v - state.q[i]) > 0.5 * DEG);
  scene.setGhost($('#tab-target').hidden || !moved ? null : chosen.q, state.opening);
  $('#moveJoint').disabled = $('#moveAuto').disabled = !chosen?.withinLimits;
}
function leaveTarget() {
  $('#dragMove').checked = $('#dragTurn').checked = false;
  scene.enableGizmo(null);
  scene.setGhost(null);
}
$('#fromCurrent').addEventListener('click', () => {
  showTarget(fk(state.q).tcp, { fill: true });
  refreshSolutions();
});
for (const [id, mode, other] of [['#dragMove', 'translate', '#dragTurn'], ['#dragTurn', 'rotate', '#dragMove']]) {
  $(id).addEventListener('change', () => {
    if ($(id).checked) $(other).checked = false;
    showTarget(targetPose);
    scene.enableGizmo($(id).checked ? mode : null, (pose) => {
      showTarget(pose, { fill: true });
      refreshSolutions();
    });
  });
}
$('#moveJoint').addEventListener('click', () => {
  if (solutions[selected]) move(planJoint(state.q, solutions[selected].q, { speed: speed() }));
});
$('#moveLine').addEventListener('click', () => move(planLinear(state.q, targetPose, { speed: speed() })));
$('#moveAuto').addEventListener('click', () => {
  const goal = solutions[selected];
  if (!goal?.withinLimits) return say('Select a solution that is within the joint limits.');
  move(planAround(state.q, goal.q, state.world, { opening: state.opening, speed: speed() }));
});
$('#stopMove').addEventListener('click', () => player.stop());
$('#speed').addEventListener('input', () => ($('#speedValue').textContent = `${$('#speed').value} %`));
$('#barrier').addEventListener('change', () => {
  interrupt();
  state.world.obstacles[0].enabled = $('#barrier').checked;
  scene.setCell(state.world);
  setQ(state.q);
});
for (const id of ['#showShapes', '#showEllipsoid', '#showFrames']) {
  $(id).addEventListener('change', () => setQ(state.q));
}

// ---------------------------------------------------------------- planned moves
/** Stop any motion before the user moves the arm by hand. */
function interrupt() {
  player.stop();
  scene.setPath([]);
  pendant?.forget();
}

const toolPath = (trajectory, count = 160) =>
  Array.from({ length: count + 1 }, (_, i) => fk(trajectory.sample((trajectory.duration * i) / count).q).tcp.p);

/** Check a planned move for collisions, then run it. */
async function move(trajectory) {
  interrupt();
  if (trajectory.error) {
    say(`Cannot plan this move: ${trajectory.error}.`);
    return false;
  }
  showPlan(trajectory);
  // A move that starts in contact may back out of it, but nothing more.
  const touching = collisions(state.q, state.world, { opening: state.opening });
  const contact = checkTrajectory(trajectory, state.world, { opening: state.opening, ignoreStart: true });
  if (contact) {
    say(`Move blocked: ${contact.hits.map((h) => h.text).join(', ')} at ${contact.t.toFixed(2)} s.`);
    if (trajectory.duration) {
      scene.setPath(toolPath(trajectory), 0xff5c52);
      scene.setGhost(contact.q, state.opening);
    }
    return false;
  }
  say(touching.length ? `Backing out: the arm started in contact (${touching[0].text}).` : null, 'info');
  scene.setGhost(null);
  scene.setPath(toolPath(trajectory));
  return player.play(trajectory.duration, (t) => setQ(trajectory.sample(t).q));
}

function showPlan(trajectory) {
  const summary = $('#planSummary');
  const charts = $('#planCharts');
  charts.replaceChildren();
  if (!trajectory.duration) {
    summary.replaceChildren(el('p', { class: 'hint' }, 'Already there.'));
    return;
  }
  const count = 240;
  const times = Array.from({ length: count + 1 }, (_, i) => (trajectory.duration * i) / count);
  const samples = times.map((t) => trajectory.sample(t));
  const share = ROBOT.vmax.map((v, j) => samples.map((s) => (100 * s.qd[j]) / v));
  const angle = ROBOT.vmax.map((_, j) => samples.map((s) => s.q[j] / DEG));
  const kind = {
    joint: 'Joint move',
    linear: 'Straight line',
    path: `Path around obstacles in ${trajectory.legs?.length} joint move(s)`,
  }[trajectory.type];
  summary.replaceChildren(
    el('p', {}, `${kind}, ${trajectory.duration.toFixed(2)} s. `
      + (trajectory.limitedBy ? `Longest-active limit: ${trajectory.limitedBy}.` : '')),
    el('table', { class: 'summary' },
      el('tr', {}, ...['Joint', 'Start °', 'End °', 'Peak speed'].map((h) => el('th', {}, h))),
      ...ROBOT.vmax.map((_, j) => el('tr', {}, ...[
        `J${j + 1}`, deg(samples[0].q[j]), deg(samples.at(-1).q[j]),
        `${Math.round(Math.max(...share[j].map(Math.abs)))} %`,
      ].map((v) => el('td', {}, v))))),
  );
  charts.append(
    legend(),
    lineChart({ title: 'Joint speed, % of each joint\'s limit', unit: '%', data: { times, series: share }, limits: [100, -100].filter((l) => share.flat().some((v) => Math.abs(v - l) < 40)) }),
    lineChart({ title: 'Joint angle, degrees', unit: '°', data: { times, series: angle } }),
  );
}

// ---------------------------------------------------------------- readouts
function updateReadouts() {
  const { tcp } = fk(state.q);
  const rpy = toRpy(tcp.R);
  $('#pose').textContent =
    `X ${mm(tcp.p[0]).padStart(7)} mm   R ${deg(rpy[0]).padStart(7)}°\n` +
    `Y ${mm(tcp.p[1]).padStart(7)} mm   P ${deg(rpy[1]).padStart(7)}°\n` +
    `Z ${mm(tcp.p[2]).padStart(7)} mm   W ${deg(rpy[2]).padStart(7)}°`;

  jointRows.forEach(({ slider, number }, i) => {
    slider.value = state.q[i] / DEG;
    if (document.activeElement !== number) number.value = deg(state.q[i]);
  });

  const s = singularity(state.q);
  const chips = [];
  for (const name of ['wrist', 'elbow', 'shoulder']) {
    if (s[name].level !== 'ok') chips.push(el('span', { class: `chip ${s[name].level}` },
      `${name} singularity ${s[name].level === 'critical' ? '!' : 'near'}`));
  }
  if (!chips.length) chips.push(el('span', { class: 'chip ok' }, 'clear of singularities'));
  const hits = collisions(state.q, state.world, { opening: state.opening });
  if (hits.length) chips.unshift(el('span', { class: 'chip critical' }, `collision: ${hits[0].text}`));
  $('#chips').replaceChildren(...chips);
  $('#hits').replaceChildren(...(hits.length
    ? hits.map((h) => el('li', { class: 'critical' }, h.text))
    : [el('li', {}, 'Nothing is touching.')]));
  const painted = new Set(hits.flatMap((h) => [h.a, h.b]).flatMap((group) => GROUPS[group] ?? []));
  scene.arm.highlight(painted);
  const held = heldBox(state.world, state.q);
  scene.setShapes($('#showShapes').checked
    ? [...armShapes(state.q, state.opening), ...(held ? [held] : [])] : null);
  scene.setJointFrames($('#showFrames').checked ? state.q : null);
  scene.setEllipsoid($('#showEllipsoid').checked ? velocityEllipsoid(state.q) : null, fk(state.q).tcp.p);
  updateSafety(s);
}

const METERS = [
  ['wrist', 'Wrist: axis 5 from straight', (v) => `${deg(v)}°`, 45 * DEG],
  ['elbow', 'Elbow: from fully stretched', (v) => `${deg(v)}°`, 45 * DEG],
  ['shoulder', 'Shoulder: wrist from axis 1', (v) => `${mm(v)} mm`, 0.25],
];
const HINTS = {
  wrist: 'Axes 4 and 6 are nearly in line, so they cannot turn the tool about one direction without huge joint speeds.',
  elbow: 'The arm is nearly straight, so the tool can hardly move outward or inward.',
  shoulder: 'The wrist is nearly above the base axis, so turning axis 1 barely moves it.',
};
function updateSafety(s) {
  $('#meters').replaceChildren(
    ...METERS.map(([key, label, format, full]) =>
      el('div', { class: `meter ${s[key].level}` },
        el('div', { class: 'head' }, el('span', {}, label), el('span', { class: 'value' }, format(s[key].value))),
        el('div', { class: 'track' },
          el('div', { class: 'fill', style: `width:${Math.min(100, (100 * s[key].value) / full)}%` })))),
    el('p', { class: 'hint' }, `Manipulability |det J| = ${s.manipulability.toExponential(2)}, `
      + `smallest singular value ${s.sigmaMin.toExponential(2)}.`),
    el('p', { class: 'hint' }, Number.isFinite(s.speedDemand)
      ? `Moving the tool at 100 mm/s here needs up to ${Math.round(100 * s.speedDemand)} % of a joint's top speed.`
      : 'The tool cannot move in every direction from here.'),
  );
  $('#singularityHint').textContent = Object.keys(LIMITS)
    .filter((k) => s[k].level !== 'ok').map((k) => HINTS[k]).join(' ');
  $('#dh').replaceChildren(
    el('tr', {}, ...['i', 'θ °', 'd mm', 'a mm', 'α °'].map((h) => el('th', {}, h))),
    ...dhRows(state.q).map(([theta, d, a, alpha], i) =>
      el('tr', {}, ...[i + 1, deg(theta), (d * 1000).toFixed(0), (a * 1000).toFixed(0), deg(alpha, 0)]
        .map((v) => el('td', {}, String(v))))),
  );
}

function setQ(q) {
  state.q = q;
  scene.placeParts(state.world, q);
  scene.setArm(q, state.opening);
  updateReadouts();
}

pendant = initPendant({ scene, player, state, setQ, say, move, interrupt, speed });
scene.setCell(state.world);
showTarget(fk(HOME).tcp, { fill: true });
setQ(state.q);
window.armLab = { scene, state, setQ, player, pendant };
