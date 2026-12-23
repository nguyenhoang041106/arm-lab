// Regenerates the pictures in docs/images/: node tools/checks/screenshots.mjs
import { mkdir } from 'node:fs/promises';
import { fileURLToPath } from 'node:url';
import { open, SIZES } from '../../test/e2e/run.mjs';
import { serve } from '../serve.mjs';

const out = (name) => fileURLToPath(new URL(`../../docs/images/${name}.png`, import.meta.url));
await mkdir(fileURLToPath(new URL('../../docs/images', import.meta.url)), { recursive: true });
const server = await serve(0);
const url = `http://127.0.0.1:${server.address().port}/`;
const idle = (page) => page.waitForFunction(() => !window.armLab.player.busy, null, { timeout: 90000 });
const tab = (page, name) => page.click(`[data-tab="${name}"]`);

async function target(page, values) {
  await tab(page, 'target');
  const inputs = await page.$$('#targetInputs input');
  for (let i = 0; i < 6; i++) {
    await inputs[i].fill(String(values[i]));
    await inputs[i].dispatchEvent('change');
  }
}

for (const [device, size] of Object.entries(SIZES)) {
  const shoot = async (name, steps) => {
    const { browser, page, errors } = await open(size, url);
    await steps(page);
    await page.waitForTimeout(400);
    await page.screenshot({ path: out(`${device}-${name}`) });
    console.log(`${device}-${name}: console errors`, errors);
    await browser.close();
  };

  await shoot('program', async (page) => {
    await tab(page, 'program');
    await page.click('#run');
    // Wait until a part is being carried over to the drop pad.
    await page.waitForFunction(() => window.armLab.state.world.held?.id === 'B'
      && window.armLab.state.q[0] > 0.3, null, { timeout: 90000, polling: 30 });
    await page.click('#stopProgram');
  });
  await shoot('target', (page) => target(page, [380, -220, 100, 180, 0, 0]));
  await shoot('plan', async (page) => {
    await target(page, [380, -220, 100, 180, 0, 0]);
    await page.click('#moveJoint');
    await idle(page);
    await target(page, [380, 220, 100, 180, 0, 0]);
    await page.click('#moveAuto');
    await idle(page);
    await tab(page, 'plan');
  });
  await shoot('safety', async (page) => {
    await page.evaluate(() => window.armLab.setQ([0, 20, -10, 0, 6, 0].map((v) => (v * Math.PI) / 180)));
    await tab(page, 'safety');
    await page.check('#showEllipsoid');
  });
}
server.close();
