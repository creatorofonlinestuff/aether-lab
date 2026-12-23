import { chromium } from 'playwright';
import fs from 'node:fs';
import path from 'node:path';

const BASE = process.env.AUDIT_URL ?? 'http://localhost:5173';
const OUT = path.resolve('docs/visual-audit');
fs.mkdirSync(OUT, { recursive: true });

const viewports = [
  { label: 'desktop-1440x900', width: 1440, height: 900 },
  { label: 'mobile-390x844', width: 390, height: 844 },
];

const sheets = [
  { key: 'o', id: 'orbit', tabs: ['PLAN', 'BURN'] },
  { key: 'd', id: 'docking' },
  { key: 'g', id: 'gnc', tabs: ['ENTRY', 'FAULTS', 'CO-PILOT', 'AUDIO'] },
  { key: 'p', id: 'porkchop' },
  { key: 's', id: 'swarm', tabs: ['CONJUNCTION'] },
  { key: 'c', id: 'cislunar' },
  { key: 'v', id: 'vault' },
];

const browser = await chromium.launch();
const report = [];

for (const vp of viewports) {
  const page = await browser.newPage({ viewport: { width: vp.width, height: vp.height } });
  const errors = [];
  page.on('pageerror', (error) => errors.push(String(error)));
  await page.goto(BASE, { waitUntil: 'networkidle' });
  await page.waitForTimeout(2600);
  await page.screenshot({ path: path.join(OUT, `${vp.label}-00-cockpit.png`) });

  const overflow = await page.evaluate(() => document.documentElement.scrollWidth - window.innerWidth);
  report.push({ viewport: vp.label, overflowPx: overflow, pageErrors: errors.length });

  for (const sheet of sheets) {
    await page.keyboard.press(sheet.key);
    await page.waitForTimeout(700);
    await page.screenshot({ path: path.join(OUT, `${vp.label}-${sheet.id}.png`) });
    if (sheet.tabs) {
      for (const tab of sheet.tabs) {
        const trigger = page.getByRole('tab', { name: tab, exact: true });
        if ((await trigger.count()) > 0) {
          await trigger.first().click();
          await page.waitForTimeout(500);
          await page.screenshot({
            path: path.join(OUT, `${vp.label}-${sheet.id}-${tab.toLowerCase().replace(/\s+/g, '-')}.png`),
          });
        }
      }
    }
    await page.keyboard.press('Escape');
    await page.waitForTimeout(350);
  }
  await page.close();
}

await browser.close();
fs.writeFileSync(path.join(OUT, 'report.json'), JSON.stringify(report, null, 2));
console.log(JSON.stringify(report, null, 2));
