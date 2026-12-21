import { describe, expect, it } from 'vitest';
import { Pcg64, fnv1a64 } from '../pcg64';

const MASK64 = (1n << 64n) - 1n;

describe('PCG64', () => {
  it('is deterministic for a seed and stream', () => {
    const a = new Pcg64('mission-2026', 7n);
    const b = new Pcg64('mission-2026', 7n);
    for (let k = 0; k < 20; k++) expect(a.nextUint64()).toBe(b.nextUint64());
    const c = new Pcg64('mission-2026', 8n);
    expect(c.nextUint64()).not.toBe(new Pcg64('mission-2026', 7n).nextUint64());
  });

  it('applies the XSL-RR output transform to the state', () => {
    const generator = new Pcg64(1234n);
    const old = generator.peekState();
    const xorshifted = ((old >> 64n) ^ old) & MASK64;
    const rot = Number(old >> 122n);
    const expected = ((xorshifted >> BigInt(rot)) | (xorshifted << BigInt(64 - rot))) & MASK64;
    expect(generator.nextUint64()).toBe(expected);
  });

  it('advances the 128-bit LCG state', () => {
    const generator = new Pcg64(99n);
    const before = generator.peekState();
    generator.nextUint64();
    const after = generator.peekState();
    const mask128 = (1n << 128n) - 1n;
    const multiplier = 0x2360ed051fc65da44385df649fccf645n;
    // state' = state * MULT + inc (mod 2^128); inc is odd, so invert the step.
    const recoveredInc = (after - before * multiplier) & mask128;
    expect(recoveredInc & 1n).toBe(1n);
    const nextState = (after * multiplier + recoveredInc) & mask128;
    generator.nextUint64();
    expect(generator.peekState()).toBe(nextState);
  });

  it('produces uniform doubles and bounded integers', () => {
    const generator = new Pcg64('uniform');
    const buckets = new Array<number>(16).fill(0);
    for (let k = 0; k < 16000; k++) {
      const value = generator.next();
      expect(value).toBeGreaterThanOrEqual(0);
      expect(value).toBeLessThan(1);
      buckets[Math.min(15, Math.floor(value * 16))]++;
    }
    for (const count of buckets) expect(Math.abs(count - 1000)).toBeLessThan(120);
    for (let k = 0; k < 200; k++) {
      const value = generator.nextInt(7);
      expect(Number.isInteger(value)).toBe(true);
      expect(value).toBeGreaterThanOrEqual(0);
      expect(value).toBeLessThan(7);
    }
    expect(() => generator.nextInt(0)).toThrow();
  });

  it('produces a standard normal', () => {
    const generator = new Pcg64('gaussian');
    const n = 20000;
    let sum = 0;
    let sumSq = 0;
    for (let k = 0; k < n; k++) {
      const value = generator.nextGaussian();
      sum += value;
      sumSq += value * value;
    }
    const mean = sum / n;
    const variance = sumSq / n - mean * mean;
    expect(Math.abs(mean)).toBeLessThan(0.03);
    expect(Math.abs(variance - 1)).toBeLessThan(0.04);
  });

  it('forks independent labeled streams', () => {
    const parent = new Pcg64('parent');
    const a = parent.fork('star-tracker');
    const b = parent.fork('thruster');
    const a2 = parent.fork('star-tracker');
    expect(a.nextUint64()).toBe(a2.nextUint64());
    expect(a.nextUint64()).not.toBe(b.nextUint64());
    expect(fnv1a64('star-tracker')).not.toBe(fnv1a64('thruster'));
  });
});
