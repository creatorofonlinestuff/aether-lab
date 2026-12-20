import { chromium } from 'playwright';
import fs from 'node:fs';
import path from 'node:path';

const BASE = process.env.AUDIT_URL ?? 'http://localhost:5199';
const OUT = path.resolve('docs/visual-audit');
fs.mkdirSync(OUT, { recursive: true });

const browser = await chromium.launch();
const page = await browser.newPage({ viewport: { width: 1440, height: 900 } });
page.setDefaultTimeout(8000);
page.on('pageerror', (error) => console.log('PAGEERROR', String(error).slice(0, 300)));
await page.goto(BASE, { waitUntil: 'networkidle' });
await page.waitForTimeout(2200);
await page.keyboard.press('g');
await page.waitForTimeout(800);

const ensureSheet = async () => {
  if ((await page.locator('.math-card').count()) === 0) {
    await page.keyboard.press('g');
    await page.waitForTimeout(700);
  }
};

const count = await page.locator('.math-card').count();
for (let index = 0; index < count; index++) {
  await ensureSheet();
  const card = page.locator('.math-card').nth(index);
  try {
    const toggle = card.locator('.math-card-toggle');
    const expanded = await toggle.getAttribute('aria-expanded');
    if (expanded !== 'true') {
      await toggle.evaluate((element) => element.click());
      await page.waitForTimeout(450);
    }
    await card.evaluate((element) => element.scrollIntoView({ block: 'start' }));
    await page.waitForTimeout(350);
    await page.screenshot({ path: path.join(OUT, `desktop-math-0${index + 1}.png`) });

    const svg = card.locator('svg.viz-svg').first();
    if ((await svg.count()) > 0) {
      const box = await svg.evaluate((element) => {
        const rect = element.getBoundingClientRect();
        return { x: rect.x, y: rect.y, width: rect.width, height: rect.height };
      });
      if (box && box.width > 0) {
        await page.mouse.move(box.x + box.width * 0.55, box.y + box.height * 0.5);
        await page.waitForTimeout(300);
        await page.screenshot({ path: path.join(OUT, `desktop-math-0${index + 1}-tooltip.png`) });
      }
    }
    console.log(`card ${index + 1} ok`);
  } catch (error) {
    console.log(`card ${index + 1} failed: ${String(error).slice(0, 160)}`);
  }
}

await ensureSheet();
try {
  await page.locator('.how-trigger').first().evaluate((element) => element.click());
  await page.waitForTimeout(500);
  await page.screenshot({ path: path.join(OUT, 'desktop-math-derivation-popover.png') });
  console.log('popover ok');
} catch (error) {
  console.log(`popover failed: ${String(error).slice(0, 160)}`);
}

await browser.close();
