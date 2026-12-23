// Browser checks in a real Chrome: node test/e2e/run.mjs [--shots]
import assert from 'node:assert/strict';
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
