// Starting points and programs shipped with the app.
import { fromRpy } from './math.js';
import { HOME, ROBOT } from './robot.js';
import { chooseSolution, ikAnalytic } from './ik.js';
import { teach } from './interpreter.js';

/** Taught points with the gripper pointing straight down. Millimetres. */
const POSITIONS = {
  PICK_A: [380, -220, 20], PICK_B: [300, -280, 20], PICK_C: [460, -280, 20],
  PLACE_1: [320, 220, 20], PLACE_2: [380, 220, 20], PLACE_3: [440, 220, 20],
};

export function defaultPoints() {
  const points = {};
  for (const [name, p] of Object.entries(POSITIONS)) {
    const target = { p: p.map((v) => v / 1000), R: fromRpy(Math.PI, 0, 0) };
    points[name] = teach(chooseSolution(ikAnalytic(target, { seed: HOME, robot: ROBOT }), HOME).q);
  }
  return points;
}

const transfer = (pick, place, up = 0) => `MOVEJ ${pick} UP 200
MOVEL ${pick}
GRIP
MOVEL ${pick} UP 200
MOVEJ ${place} UP 200
MOVEL ${place}${up ? ` UP ${up}` : ''}
RELEASE
MOVEL ${place} UP 200`;

export const PROGRAMS = {
  'Pick and place': `# Carry three parts over the barrier to the blue pad.
SPEED 60
${transfer('PICK_A', 'PLACE_2')}
${transfer('PICK_B', 'PLACE_1')}
${transfer('PICK_C', 'PLACE_3')}
HOME
`,
  'Stack a tower': `# Stack the three parts on one spot.
SPEED 60
${transfer('PICK_A', 'PLACE_2')}
${transfer('PICK_B', 'PLACE_2', 40)}
${transfer('PICK_C', 'PLACE_2', 80)}
HOME
`,
  'Find a way round': `# MOVEAUTO searches for a free path, so no via points are needed.
SPEED 60
MOVEJ PICK_A UP 40
MOVEL PICK_A
GRIP
MOVEL PICK_A UP 40
MOVEAUTO PLACE_2 UP 40
MOVEL PLACE_2
RELEASE
MOVEL PLACE_2 UP 40
MOVEAUTO PICK_B UP 40
`,
  'Barrier mistake': `# This one is refused: the straight line goes through the barrier.
MOVEJ PICK_A UP 40
MOVEL PLACE_2 UP 40
`,
};
