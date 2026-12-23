// Browser checks in a real Chrome: node test/e2e/run.mjs [--shots]
import assert from 'node:assert/strict';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright-core';
import { serve } from '../../tools/serve.mjs';

export const SIZES = { desktop: { width: 1440, height: 900 }, phone: { width: 390, height: 844 } };

export async function open(size, url) {
  const browser = await chromium.launch({
    executablePath: process.env.CHROME ?? '/usr/bin/google-chrome',
    args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--no-sandbox'],
  });
  const context = await browser.newContext({ viewport: size, hasTouch: size.width < 600, isMobile: size.width < 600 });
  const page = await context.newPage();
  const errors = [];
  page.on('console', (m) => m.type() === 'error' && errors.push(m.text()));
  page.on('pageerror', (e) => errors.push(e.message));
  await page.goto(url);
  await page.waitForFunction(() => window.armLab);
  return { browser, page, errors };
}

const tab = (page, name) => page.click(`[data-tab="${name}"]`);
const idle = (page) => page.waitForFunction(() => !window.armLab.player.busy, null, { timeout: 90000 });
const text = (page, selector) => page.textContent(selector);
const q = (page) => page.evaluate(() => window.armLab.state.q.map((v) => (v * 180) / Math.PI));
const parts = (page) => page.evaluate(() =>
  window.armLab.state.world.parts.map((p) => p.pose.p.map((v) => Math.round(v * 1000))));
const statusStarts = (page, start) => page.waitForFunction(
  (s) => document.querySelector('#programStatus').textContent.startsWith(s), start, { timeout: 90000 });

async function setTarget(page, values) {
  const inputs = await page.$$('#targetInputs input');
  for (let i = 0; i < 6; i++) {
    await inputs[i].fill(String(values[i]));
    await inputs[i].dispatchEvent('change');
  }
}

const CHECKS = {
  async 'page loads with the home pose and no errors'(page) {
    assert.match(await text(page, '#pose'), /302\.0 mm/);
    assert.match(await text(page, '#chips'), /clear of singularities/);
    const drawn = await page.evaluate(() => window.armLab.scene.renderer.info.render.triangles);
    assert.ok(drawn > 1000, `only ${drawn} triangles drawn`);
  },
  async 'nothing is wider than the screen on any tab'(page) {
    for (const name of ['jog', 'target', 'program', 'plan', 'safety']) {
      await tab(page, name);
      const [doc, win, panel, client] = await page.evaluate(() => [
        document.documentElement.scrollWidth, innerWidth,
        document.querySelector('#panel').scrollWidth, document.querySelector('#panel').clientWidth]);
      assert.ok(doc <= win && panel <= client, `${name}: ${doc}/${win}, ${panel}/${client}`);
    }
  },
  async 'the overlays on the 3D view do not cover each other'(page) {
    const boxes = await page.evaluate(() => ['.top-left h1', '#chips', '.top-right', '#pose', '.bottom-left .check']
      .map((selector) => [selector, document.querySelector(selector).getBoundingClientRect().toJSON()]));
    boxes.forEach(([one, a], i) => boxes.slice(i + 1).forEach(([two, b]) => {
      const apart = a.right <= b.left || b.right <= a.left || a.bottom <= b.top || b.bottom <= a.top;
      assert.ok(apart, `${one} overlaps ${two}`);
    }));
  },
  async 'opening a tab shows it from the top'(page) {
    await tab(page, 'safety');
    await page.evaluate(() => (document.querySelector('#panel').scrollTop = 9999));
    await tab(page, 'program');
    assert.equal(await page.evaluate(() => document.querySelector('#panel').scrollTop), 0);
  },
  async 'joint slider, jog button and zero pose warning work'(page) {
    await page.fill('[aria-label="Joint 1 degrees"]', '30');
    await page.press('[aria-label="Joint 1 degrees"]', 'Enter');
    assert.equal(Math.round((await q(page))[0]), 30);
    const before = await text(page, '#pose');
    await page.click('#jogPad button:has-text("Z+")');
    assert.notEqual(await text(page, '#pose'), before);
    assert.match(await text(page, '#pose'), /Z\s+488\.0 mm/);
    await page.click('#goZero');
    await idle(page);
    assert.match(await text(page, '#chips'), /wrist singularity/);
  },
  async 'target tab lists 8 solutions and moves to the selected one'(page) {
    await tab(page, 'target');
    await setTarget(page, [380, -220, 100, 180, 0, 0]);
    assert.equal(await page.locator('#solutions li').count(), 8);
    assert.equal(await page.locator('#solutions button[aria-pressed="true"]').count(), 1);
    await page.click('#moveJoint');
    await idle(page);
    assert.match(await text(page, '#pose'), /X\s+380\.0 mm/);
    assert.match(await text(page, '#pose'), /Y\s+-220\.0 mm/);
  },
  async 'a move into the barrier is blocked and the arm stays put'(page) {
    await tab(page, 'target');
    await setTarget(page, [380, -220, 100, 180, 0, 0]);
    await page.click('#moveJoint');
    await idle(page);
    const before = await q(page);
    await setTarget(page, [380, 220, 100, 180, 0, 0]);
    await page.click('#moveLine');
    assert.match(await text(page, '#message'), /Move blocked: .*barrier/);
    assert.deepEqual(await q(page), before);
  },
  async 'find a way round reaches the far side of the barrier'(page) {
    await tab(page, 'target');
    await setTarget(page, [380, -220, 100, 180, 0, 0]);
    await page.click('#moveJoint');
    await idle(page);
    await setTarget(page, [380, 220, 100, 180, 0, 0]);
    await page.click('#moveAuto');
    await idle(page);
    assert.match(await text(page, '#pose'), /Y\s+220\.0 mm/);
    await tab(page, 'plan');
    assert.match(await text(page, '#planSummary'), /Path around obstacles/);
  },
  async 'a straight-line move is planned and plotted'(page) {
    await tab(page, 'target');
    await setTarget(page, [350, -100, 300, 180, 0, 0]);
    await page.click('#moveLine');
    await idle(page);
    await tab(page, 'plan');
    assert.match(await text(page, '#planSummary'), /Straight line, \d+\.\d\d s/);
    assert.equal(await page.locator('.chart canvas').count(), 2);
    await page.locator('.chart canvas').first().hover({ position: { x: 120, y: 60 } });
    assert.match(await text(page, '.readout'), /t = .*J6/);
  },
  async 'the pick and place program carries all three parts'(page) {
    await tab(page, 'program');
    await page.click('#run');
    await statusStarts(page, 'Finished');
    assert.deepEqual(await parts(page), [[380, 220, 20], [320, 220, 20], [440, 220, 20]]);
  },
  async 'the barrier program is refused before anything moves'(page) {
    await tab(page, 'program');
    await page.selectOption('#example', 'Barrier mistake');
    await page.click('#loadExample');
    const before = await q(page);
    await page.click('#run');
    assert.match(await text(page, '#programStatus'), /Line 3: .*barrier.*Nothing was moved/);
    assert.deepEqual(await q(page), before);
    assert.equal(await page.locator('#listing li.error').count(), 1);
  },
  async 'step runs one instruction, stop halts, reset restores the cell'(page) {
    await tab(page, 'program');
    await page.fill('#program', 'MOVEJ PICK_A UP 200\nMOVEL PICK_A\nGRIP\nMOVEL PICK_A UP 200');
    await page.click('#step');
    await statusStarts(page, 'Paused after line 1');
    await page.click('#step');
    await statusStarts(page, 'Paused after line 2');
    await page.click('#step');
    await statusStarts(page, 'Paused after line 3');
    assert.equal(await page.evaluate(() => window.armLab.state.world.held.id), 'A');
    await page.click('#run');
    await page.click('#stopProgram');
    await statusStarts(page, 'Stopped');
    await page.click('#resetCell2');
    assert.equal(await page.evaluate(() => window.armLab.state.world.held), null);
    assert.deepEqual((await parts(page))[0], [380, -220, 20]);
  },
  async 'a taught point and the program survive a reload'(page) {
    await tab(page, 'program');
    await page.fill('#pointName', 'here');
    await page.click('#teach');
    await page.fill('#program', 'MOVEJ here\n');
    await page.reload();
    await page.waitForFunction(() => window.armLab);
    await tab(page, 'program');
    assert.equal(await page.inputValue('#program'), 'MOVEJ here\n');
    assert.match(await text(page, '#points'), /here/);
    await page.evaluate(() => localStorage.clear());
  },
  async 'ellipsoid, joint frames and collision shapes can be shown'(page) {
    await tab(page, 'safety');
    await page.check('#showEllipsoid');
    await page.check('#showFrames');
    await page.check('#showShapes');
    const seen = await page.evaluate(() => {
      const s = window.armLab.scene;
      return [s.ellipsoid.visible, s.jointFrames.visible, s.shapes.children.length];
    });
    assert.deepEqual(seen.slice(0, 2), [true, true]);
    assert.equal(seen[2], 12);
    assert.equal(await page.locator('#dh tr').count(), 7);
  },
  async 'the program can be exported and imported'(page) {
    await tab(page, 'program');
    await page.fill('#program', 'HOME\nWAIT 2\n');
    const [download] = await Promise.all([page.waitForEvent('download'), page.click('#export')]);
    const path = await download.path();
    await page.fill('#program', '');
    await page.setInputFiles('#import', path);
    await page.waitForFunction(() => document.querySelector('#program').value === 'HOME\nWAIT 2\n');
    await page.setInputFiles('#import', { name: 'x.json', mimeType: 'application/json', buffer: Buffer.from('{"points":[{"name":"a","q":[9,9,9,9,9,9]}],"program":""}') });
    await page.waitForFunction(() => /not an Arm Lab program/.test(document.querySelector('#message').textContent));
    await page.evaluate(() => localStorage.clear());
  },
};

async function main() {
  const server = await serve(0);
  const url = process.env.ARM_LAB_URL ?? `http://127.0.0.1:${server.address().port}/`;
  const only = process.argv[2];
  let failed = 0, passed = 0;
  for (const [sizeName, size] of Object.entries(SIZES)) {
    for (const [name, check] of Object.entries(CHECKS)) {
      if (only && !name.includes(only)) continue;
      const { browser, page, errors } = await open(size, url);
      try {
        await check(page);
        assert.deepEqual(errors, [], 'console errors');
        passed++;
        console.log(`ok   ${sizeName}: ${name}`);
      } catch (error) {
        failed++;
        console.log(`FAIL ${sizeName}: ${name}\n     ${error.message.split('\n').slice(0, 4).join('\n     ')}`);
      }
      await browser.close();
    }
  }
  server.close();
  console.log(`${passed} passed, ${failed} failed`);
  process.exitCode = failed ? 1 : 0;
}

if (process.argv[1] === fileURLToPath(import.meta.url)) await main();
