import { chromium } from 'playwright';
import fs from 'node:fs';
import path from 'node:path';

const BASE = process.env.AUDIT_URL ?? 'http://localhost:5173';
const OUT = path.resolve('docs/visual-audit');
fs.mkdirSync(OUT, { recursive: true });

const browser = await chromium.launch();
const results = [];

async function shoot(label, viewport, action) {
  const page = await browser.newPage({ viewport });
  const errors = [];
  page.on('pageerror', (error) => errors.push(String(error)));
  await page.goto(BASE, { waitUntil: 'networkidle' });
  await page.waitForTimeout(2500);
  if (action) {
    await action(page);
    await page.waitForTimeout(900);
  }
  const overflow = await page.evaluate(() => document.documentElement.scrollWidth - window.innerWidth);
  await page.screenshot({ path: path.join(OUT, `${label}.png`) });
  results.push({ label, viewport: `${viewport.width}x${viewport.height}`, overflowPx: overflow, pageErrors: errors.length });
  await page.close();
}

await shoot('live-desktop-1440x900-cockpit', { width: 1440, height: 900 });
await shoot('live-desktop-1440x900-porkchop', { width: 1440, height: 900 }, async (page) => {
  await page.keyboard.press('p');
});
await shoot('live-mobile-390x844-docking', { width: 390, height: 844 }, async (page) => {
  await page.keyboard.press('d');
});

await browser.close();
console.log(JSON.stringify(results, null, 2));
