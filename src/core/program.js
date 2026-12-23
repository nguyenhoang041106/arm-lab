// The teach-pendant language, one instruction per line:
//
//   SPEED 50               speed override in percent
//   MOVEJ name [UP mm]     joint move to a taught point, or above it
//   MOVEL name [UP mm]     straight-line move
//   MOVEAUTO name [UP mm]  joint move that finds its own way around obstacles
//   HOME                   joint move to the home position
//   GRIP                   close on the part between the fingers
//   RELEASE                open the gripper
//   WAIT seconds
//   REPEAT n ... END       run the lines in between n times
//   # comment

// __proto__ is not an ordinary object key, so it cannot name a point.
export const NAME = /^(?!__proto__$)[A-Za-z_][A-Za-z0-9_]{0,23}$/;

const FORMS = {
  SPEED: 'SPEED percent', MOVEJ: 'MOVEJ name [UP mm]', MOVEL: 'MOVEL name [UP mm]',
  MOVEAUTO: 'MOVEAUTO name [UP mm]', HOME: 'HOME', GRIP: 'GRIP', RELEASE: 'RELEASE', WAIT: 'WAIT seconds',
  REPEAT: 'REPEAT times', END: 'END',
};

function parseLine(words, points) {
  const op = words[0].toUpperCase();
  const args = words.slice(1);
  const bad = () => ({ error: `write it as ${FORMS[op]}` });
  const number = (text, min, max, what) => {
    const value = Number(text);
    return Number.isFinite(value) && value >= min && value <= max
      ? { value } : { error: `${what} must be between ${min} and ${max}` };
  };
  if (!FORMS[op]) return { error: `unknown instruction "${words[0]}"` };
  if (op === 'MOVEJ' || op === 'MOVEL' || op === 'MOVEAUTO') {
    if (args.length !== 1 && args.length !== 3) return bad();
    if (!Object.hasOwn(points, args[0])) return { error: `no taught point called "${args[0]}"` };
    let up = 0;
    if (args.length === 3) {
      if (args[1].toUpperCase() !== 'UP') return bad();
      const parsed = number(args[2], 0, 500, 'the UP distance');
      if (parsed.error) return parsed;
      up = parsed.value;
    }
    return { op, point: args[0], up: up / 1000 };
  }
  if (op === 'SPEED' || op === 'WAIT' || op === 'REPEAT') {
    if (args.length !== 1) return bad();
    const [min, max, what] = { SPEED: [1, 100, 'speed'], WAIT: [0, 60, 'the wait'], REPEAT: [1, 20, 'the count'] }[op];
    const parsed = number(args[0], min, max, what);
    if (parsed.error) return parsed;
    if (op === 'REPEAT' && !Number.isInteger(parsed.value)) return { error: 'the count must be a whole number' };
    return { op, value: parsed.value };
  }
  return args.length ? bad() : { op };
}

/** Returns { instructions, errors }. Lines are numbered from 1. REPEAT is unrolled. */
export function parseProgram(text, points) {
  const errors = [];
  const stack = [{ count: 1, body: [] }];
  text.split('\n').forEach((raw, index) => {
    const line = index + 1;
    const words = raw.split('#')[0].trim().split(/\s+/).filter(Boolean);
    if (!words.length) return;
    const parsed = parseLine(words, points);
    if (parsed.error) return errors.push({ line, message: parsed.error });
    if (parsed.op === 'REPEAT') {
      if (stack.length > 3) return errors.push({ line, message: 'REPEAT blocks are nested too deeply' });
      stack.push({ count: parsed.value, body: [], line });
    } else if (parsed.op === 'END') {
      if (stack.length === 1) return errors.push({ line, message: 'END without REPEAT' });
      const block = stack.pop();
      for (let i = 0; i < block.count && stack.at(-1).body.length < 2000; i++) stack.at(-1).body.push(...block.body);
    } else stack.at(-1).body.push({ ...parsed, line });
  });
  if (stack.length > 1) errors.push({ line: stack.at(-1).line, message: 'REPEAT without END' });
  const instructions = stack[0].body;
  if (instructions.length > 500) errors.push({ line: 1, message: 'the program is too long (500 steps at most)' });
  return { instructions, errors };
}
