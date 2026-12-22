import { chromium } from 'playwright';
import fs from 'node:fs';
import path from 'node:path';

const BASE = process.env.AUDIT_URL ?? 'http://localhost:5173';
const OUT = path.resolve('docs/visual-audit');
fs.mkdirSync(OUT, { recursive: true });

const viewports = [
  { label: 'descent6dof-desktop-1440x900', width: 1440, height: 900 },
  { label: 'descent6dof-mobile-390x844', width: 390, height: 844 },
];

const browser = await chromium.launch();
const report = [];

for (const vp of viewports) {
  const page = await browser.newPage({ viewport: { width: vp.width, height: vp.height } });
  const errors = [];
  page.on('pageerror', (error) => errors.push(String(error)));
  await page.goto(BASE, { waitUntil: 'networkidle' });
  await page.waitForTimeout(2600);
  await page.keyboard.press('c');
  await page.waitForTimeout(900);
  const tab = page.getByRole('tab', { name: 'LANDING / SEP', exact: true });
  await tab.first().click();
  await page.waitForTimeout(4000);
  const card = page.locator('.ui-card', { hasText: '6-DOF Coupled Descent' }).first();
  await card.scrollIntoViewIfNeeded();
  await page.waitForTimeout(600);
  await card.screenshot({ path: path.join(OUT, `${vp.label}.png`) });
  const overflow = await page.evaluate(() => document.documentElement.scrollWidth - window.innerWidth);
  const cardCount = await page.getByText('6-DOF Coupled Descent').count();
  const hazardToggle = await page.getByRole('switch', { name: 'Toggle terrain hazard field' }).count();
  report.push({ viewport: vp.label, overflowPx: overflow, pageErrors: errors, sixDofCard: cardCount, hazardToggle });
  await page.close();
}

await browser.close();
console.log(JSON.stringify(report, null, 2));
