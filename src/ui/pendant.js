// The teach pendant: taught points, the program editor, and running programs.
import { fk, HOME, ROBOT } from '../core/robot.js';
import { NAME, parseProgram } from '../core/program.js';
import { compile, teach } from '../core/interpreter.js';
import { defaultPoints, PROGRAMS } from '../core/examples.js';
import { findGrasp, release } from '../core/gripper.js';
import { createWorld, GRIPPER } from '../core/world.js';
import { planJoint } from '../core/trajectory.js';
import { $, $$, el } from './dom.js';

const STORE = 'arm-lab-program-v1';

/** Accept only well-formed points from storage or a file. */
export function readPoints(list) {
  const points = {};
  if (!Array.isArray(list) || list.length > 200) return null;
  for (const item of list) {
    const ok = item && NAME.test(item.name) && Array.isArray(item.q) && item.q.length === 6
      && item.q.every((v, i) => Number.isFinite(v)
        && v >= ROBOT.limits[i][0] - 1e-6 && v <= ROBOT.limits[i][1] + 1e-6);
    if (!ok) return null;
    points[item.name] = teach(item.q);
  }
  return points;
}

export function initPendant({ scene, player, state, setQ, say, move, interrupt, speed }) {
  const editor = $('#program');
  let points = defaultPoints();
  let session = null; // a compiled program part-way through: { result, index }
  let running = false;

  const serialise = () => ({
    program: editor.value,
    points: Object.entries(points).map(([name, p]) => ({ name, q: p.q })),
  });
  function save() {
    try {
      localStorage.setItem(STORE, JSON.stringify(serialise()));
    } catch { /* private window or blocked storage: keep working without it */ }
  }
  function restore(data) {
    const loaded = readPoints(data?.points);
    if (!loaded || typeof data.program !== 'string' || data.program.length > 20000) return false;
    points = loaded;
    editor.value = data.program;
    return true;
  }

  // ------------------------------------------------------------- status and listing
  function status(text, bad = false) {
    $('#programStatus').textContent = text;
    $('#programStatus').classList.toggle('error', bad);
  }
  function listing({ current = 0, error = 0 } = {}) {
    const rows = editor.value.replace(/\n+$/, '').split('\n').map((text, i) => {
      const line = i + 1;
      const mark = line === error ? 'error' : line === current ? 'current' : line < current ? 'done' : '';
      return el('li', { class: mark }, el('span', {}, String(line)), text);
    });
    $('#listing').replaceChildren(...(current || error ? rows : []));
    const marked = $('#listing').querySelector('.current, .error');
    if (marked) $('#listing').scrollTop = marked.offsetTop - $('#listing').offsetTop - 60;
  }
  function forget() {
    if (running || session) status('Ready.');
    session = null;
    running = false;
    listing();
  }

  // ------------------------------------------------------------- running
  function prepare() {
    const { instructions, errors } = parseProgram(editor.value, points);
    if (errors.length) {
      status(`Line ${errors[0].line}: ${errors[0].message}.`, true);
      listing({ error: errors[0].line });
      return null;
    }
    const result = compile(instructions, points, {
      q: state.q, world: state.world, opening: state.opening, override: speed(),
    });
    if (result.error) {
      status(`Line ${result.error.line}: ${result.error.message}. Nothing was moved.`, true);
      listing({ error: result.error.line });
      return null;
    }
    return { result, index: 0 };
  }

  async function playSegment(segment) {
    state.world = structuredClone(segment.world);
    listing({ current: segment.line });
    if (segment.trajectory) {
      const t = segment.trajectory;
      scene.setPath(Array.from({ length: 81 }, (_, i) => fk(t.sample((t.duration * i) / 80).q).tcp.p));
    } else scene.setPath([]);
    const finished = await player.play(segment.duration, (t) => {
      const { q, opening } = segment.sample(t);
      state.opening = opening;
      setQ(q);
    });
    if (finished && segment.after) {
      state.world = structuredClone(segment.after);
      setQ(state.q);
    }
    return finished;
  }

  function finish() {
    const { result } = session;
    const notes = result.notes.map((n) => `line ${n.line}: ${n.message}`).join('; ');
    status(notes ? `Finished. Note: ${notes}.` : 'Finished.');
    session = null;
    scene.setPath([]);
  }

  async function run(single) {
    if (running) return;
    player.stop();
    scene.setGhost(null);
    session ??= prepare();
    if (!session) return;
    running = true;
    const mine = session;
    while (mine.index < mine.result.segments.length) {
      const segment = mine.result.segments[mine.index];
      status(`Running line ${segment.line} (${mine.index + 1} of ${mine.result.segments.length}).`);
      const finished = await playSegment(segment);
      if (session !== mine) return; // abandoned while moving
      if (!finished) {
        forget();
        status('Stopped.');
        return;
      }
      mine.index++;
      if (single) break;
    }
    running = false;
    if (mine.index >= mine.result.segments.length) finish();
    else status(`Paused after line ${mine.result.segments[mine.index - 1].line}. Step or Run to continue.`);
  }

  $('#run').addEventListener('click', () => run(false));
  $('#step').addEventListener('click', () => run(true));
  $('#stopProgram').addEventListener('click', () => {
    if (running) player.stop();
    else forget();
  });
  $('#check').addEventListener('click', () => {
    if (running) return;
    const checked = prepare();
    if (!checked) return;
    const seconds = checked.result.segments.reduce((sum, s) => sum + s.duration, 0);
    session = null;
    listing();
    status(`No problems found. Cycle time ${seconds.toFixed(1)} s.`);
  });

  // ------------------------------------------------------------- gripper and cell
  function resetCell() {
    interrupt();
    const barrier = $('#barrier').checked;
    state.world = createWorld();
    state.world.obstacles[0].enabled = barrier;
    state.opening = GRIPPER.open;
    scene.setCell(state.world);
    scene.setGhost(null);
    setQ([...HOME]);
    status('Ready.');
  }
  $('#resetCell').addEventListener('click', resetCell);
  $('#resetCell2').addEventListener('click', resetCell);
  $('#grip').addEventListener('click', () => {
    interrupt();
    if (state.world.held) return say('The gripper is already holding a part.');
    const grasp = findGrasp(state.world, state.q);
    if (grasp.error) return say(`Cannot grip: ${grasp.error}.`);
    state.world.held = { id: grasp.id, offset: grasp.offset };
    state.opening = grasp.width;
    setQ(state.q);
    say(`Holding part ${grasp.id}.`, 'info');
  });
  $('#release').addEventListener('click', () => {
    interrupt();
    const fall = release(state.world, state.q);
    state.opening = GRIPPER.open;
    setQ(state.q);
    say(fall > 0.004 ? `The part dropped ${(1000 * fall).toFixed(0)} mm.` : null, 'info');
  });

  // ------------------------------------------------------------- points
  function renderPoints() {
    const names = Object.keys(points);
    $('#points').replaceChildren(...names.map((name) => {
      const { pose } = points[name];
      return el('li', {},
        el('span', {}, el('strong', {}, name),
          el('small', {}, `X ${(pose.p[0] * 1000).toFixed(0)}  Y ${(pose.p[1] * 1000).toFixed(0)}  Z ${(pose.p[2] * 1000).toFixed(0)}`)),
        el('button', { title: `Move to ${name}`, onclick: () => move(planJoint(state.q, points[name].q, { speed: speed() })) }, 'Go'),
        el('button', { title: `Overwrite ${name} with the current pose`, onclick: () => setPoint(name) }, 'Re-teach'),
        el('button', { title: `Delete ${name}`, 'aria-label': `Delete ${name}`, onclick: () => removePoint(name) }, '✕'));
    }));
    const chosen = $('#insertPoint').value;
    $('#insertPoint').replaceChildren(...names.map((name) => el('option', { value: name }, name)));
    if (names.includes(chosen)) $('#insertPoint').value = chosen;
  }
  function changed() {
    session = null;
    if (running) player.stop();
    running = false;
    listing();
    save();
  }
  function setPoint(name) {
    points[name] = teach(state.q);
    changed();
    renderPoints();
    say(`Taught ${name}.`, 'info');
  }
  function removePoint(name) {
    delete points[name];
    changed();
    renderPoints();
  }
  $('#teach').addEventListener('click', () => {
    let name = $('#pointName').value.trim();
    if (!name) {
      let n = 1;
      while (Object.hasOwn(points, `P${n}`)) n++;
      name = `P${n}`;
    }
    if (!NAME.test(name)) return say('A point name starts with a letter and uses letters, digits or _.');
    if (Object.hasOwn(points, name)) return say(`${name} already exists. Use Re-teach to overwrite it.`);
    $('#pointName').value = '';
    setPoint(name);
  });

  // ------------------------------------------------------------- editor
  $$('[data-insert]').forEach((button) => button.addEventListener('click', () => {
    const op = button.dataset.insert;
    let line = op;
    if (op === 'MOVEJ' || op === 'MOVEL') {
      const name = $('#insertPoint').value;
      if (!name) return say('Teach a point first.');
      const up = Number($('#insertUp').value);
      line = `${op} ${name}${up > 0 ? ` UP ${up}` : ''}`;
    }
    if (op === 'WAIT') line = 'WAIT 1';
    const text = editor.value.replace(/\n*$/, '');
    editor.value = `${text}${text ? '\n' : ''}${line}\n`;
    editor.scrollTop = editor.scrollHeight;
    changed();
  }));
  editor.addEventListener('input', changed);
  for (const name of Object.keys(PROGRAMS)) $('#example').append(el('option', { value: name }, name));
  $('#loadExample').addEventListener('click', () => {
    const name = $('#example').value;
    points = { ...points, ...defaultPoints() };
    editor.value = PROGRAMS[name];
    changed();
    renderPoints();
    status(`Loaded "${name}".`);
  });

  // ------------------------------------------------------------- files
  $('#export').addEventListener('click', () => {
    const url = URL.createObjectURL(new Blob([JSON.stringify(serialise(), null, 2)], { type: 'application/json' }));
    el('a', { href: url, download: 'arm-lab-program.json' }).click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  });
  $('#import').addEventListener('change', async (event) => {
    const [file] = event.target.files;
    event.target.value = '';
    if (!file) return;
    try {
      if (file.size > 100000 || !restore(JSON.parse(await file.text()))) throw new Error('bad file');
      changed();
      renderPoints();
      say('Program loaded.', 'info');
    } catch {
      say('That file is not an Arm Lab program.');
    }
  });

  editor.value = PROGRAMS['Pick and place'];
  try {
    const stored = localStorage.getItem(STORE);
    if (stored) restore(JSON.parse(stored));
  } catch { /* unreadable storage: start from the example */ }
  renderPoints();

  return { forget };
}
