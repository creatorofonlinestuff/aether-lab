import { chromium } from 'playwright';
import { ed25519 } from '@noble/curves/ed25519.js';
import { ml_dsa65 } from '@noble/post-quantum/ml-dsa.js';
import { blake3 } from '@noble/hashes/blake3.js';
import fs from 'node:fs';

const BASE = process.env.AUDIT_URL ?? 'http://localhost:5173';
const encoder = new TextEncoder();
const hex = (bytes) => Buffer.from(bytes).toString('hex');

function verifySignedDocument(doc) {
  const payloadHash = hex(blake3(encoder.encode(doc.payload), { dkLen: 32 }));
  if (payloadHash !== doc.payloadHash) return { valid: false, reason: 'payload hash' };
  const message = encoder.encode(`AETHER-SIG-V1\n${doc.kind}\n${doc.issuedAt}\n${payloadHash}`);
  const ed = ed25519.verify(Uint8Array.from(Buffer.from(doc.signatures.ed25519.signature, 'hex')), message, Uint8Array.from(Buffer.from(doc.signatures.ed25519.publicKey, 'hex')));
  const pq = ml_dsa65.verify(Uint8Array.from(Buffer.from(doc.signatures.mlDsa65.signature, 'hex')), message, Uint8Array.from(Buffer.from(doc.signatures.mlDsa65.publicKey, 'hex')));
  return { valid: ed && pq, ed25519: ed, mlDsa65: pq };
}

const browser = await chromium.launch();
const page = await browser.newPage({ viewport: { width: 1440, height: 900 } });
const errors = [];
page.on('pageerror', (error) => errors.push(String(error)));
await page.goto(BASE, { waitUntil: 'networkidle' });
await page.waitForTimeout(2200);

const results = {};

await page.keyboard.press('v');
await page.waitForTimeout(600);
results.vaultHeading = await page.getByText('Authenticated Space Link').count();
await page.getByRole('button', { name: 'SAVE SNAPSHOT' }).click();
await page.waitForTimeout(500);
results.linkVerified = await page.getByText('VERIFIED').count();
await page.getByRole('button', { name: 'REPLAY TEST' }).click();
await page.waitForTimeout(300);
results.replayRejected = await page.getByText(/REJECTED :: REPLAY/).count();

const downloadPromise = page.waitForEvent('download');
await page.getByRole('button', { name: 'SIGNED TLE' }).click();
const download = await downloadPromise;
const file = await download.path();
const doc = JSON.parse(fs.readFileSync(file, 'utf8'));
results.signedEnvelope = { format: doc.format, kind: doc.kind, edSigHex: doc.signatures.ed25519.signature.length, pqSigHex: doc.signatures.mlDsa65.signature.length };
results.signatureCheck = verifySignedDocument(doc);
await page.keyboard.press('Escape');
await page.waitForTimeout(400);

await page.keyboard.press('g');
await page.waitForTimeout(700);
results.mathCanvases = await page.locator('canvas').count();
results.howTriggers = await page.locator('button.how-trigger').count();
if (results.howTriggers > 0) {
  await page.locator('button.how-trigger').first().click();
  await page.waitForTimeout(350);
  results.howFormulaVisible = await page.locator('.how-formula').isVisible();
  await page.keyboard.press('Escape');
}
await page.keyboard.press('Escape');
await page.waitForTimeout(300);
results.overflowPx = await page.evaluate(() => document.documentElement.scrollWidth - window.innerWidth);
results.pageErrors = errors;
console.log(JSON.stringify(results, null, 2));
await browser.close();
