/// <reference types="node" />
import { readFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import { DispersionRandom, runDispersion, type DispersionConfig } from '../monteCarloDispersion';

const config: DispersionConfig = {
  state0: [7000, 0, 0, 0, 7.546, 0.2],
  mu: 398600.4418,
  burnTimeS: 600,
  durationS: 3600,
  samples: 100,
  dvSigmaKmS: 0.002,
  pointingSigmaRad: 0.0015,
  nominalDv: [0, 0.4, 0.05],
  referenceSpeedKmS: 0.4,
  seed: 2026,
  dtS: 20,
};

describe('dispersion PRNG', () => {
  it('is a deterministic 32-bit LCG', () => {
    const a = new DispersionRandom(42);
    const b = new DispersionRandom(42);
    for (let k = 0; k < 10; k++) expect(a.nextU32()).toBe(b.nextU32());
    const c = new DispersionRandom(43);
    expect(c.nextU32()).not.toBe(new DispersionRandom(42).nextU32());
    // state' = state * 1664525 + 1013904223 (mod 2^32)
    const seed = 123;
    const expected = (Math.imul(seed, 1664525) + 1013904223) >>> 0;
    expect(new DispersionRandom(seed).nextU32()).toBe(expected);
  });

  it('produces standard normal samples', () => {
    const random = new DispersionRandom(7);
    const n = 20000;
    let sum = 0;
    let sumSq = 0;
    for (let k = 0; k < n; k++) {
      const value = random.gaussian();
      sum += value;
      sumSq += value * value;
    }
    const mean = sum / n;
    expect(Math.abs(mean)).toBeLessThan(0.03);
    expect(Math.abs(sumSq / n - mean * mean - 1)).toBeLessThan(0.05);
  });
});

describe('Monte Carlo dispersion', () => {
  const result = runDispersion(config);

  it('runs 100 trajectories and returns a finite cloud', () => {
    expect(result.samples).toBe(100);
    expect(result.finalPositions).toHaveLength(300);
    expect(Array.from(result.finalPositions).every(Number.isFinite)).toBe(true);
    expect(result.mean.every(Number.isFinite)).toBe(true);
    expect(result.covariance.flat().every(Number.isFinite)).toBe(true);
  });

  it('is deterministic for a seed and varies across seeds', () => {
    const again = runDispersion(config);
    expect(Array.from(again.finalPositions)).toEqual(Array.from(result.finalPositions));
    const other = runDispersion({ ...config, seed: 99 });
    expect(Array.from(other.finalPositions)).not.toEqual(Array.from(result.finalPositions));
  });

  it('orders the 1-sigma and 3-sigma ellipses', () => {
    expect(result.sigma3.semiMajorKm).toBeGreaterThan(result.sigma1.semiMajorKm);
    expect(result.sigma3.semiMinorKm).toBeGreaterThan(result.sigma1.semiMinorKm);
    expect(result.sigma1.semiMajorKm).toBeGreaterThanOrEqual(result.sigma1.semiMinorKm);
    expect(Number.isFinite(result.sigma1.angleRad)).toBe(true);
  });

  it('has plausible Gaussian containment fractions', () => {
    expect(result.sigma1.containedFraction).toBeGreaterThan(0.2);
    expect(result.sigma1.containedFraction).toBeLessThan(0.65);
    expect(result.sigma3.containedFraction).toBeGreaterThan(0.95);
    expect(result.sigma3.containedFraction).toBeLessThanOrEqual(1);
  });

  it('grows the ellipse with the injection uncertainty', () => {
    const tight = runDispersion({ ...config, dvSigmaKmS: 0.0005, pointingSigmaRad: 0.0004 });
    const loose = runDispersion({ ...config, dvSigmaKmS: 0.008, pointingSigmaRad: 0.006 });
    expect(loose.sigma3.semiMajorKm).toBeGreaterThan(tight.sigma3.semiMajorKm * 4);
  });

  it('collapses to a point with zero uncertainty', () => {
    const deterministic = runDispersion({ ...config, dvSigmaKmS: 0, pointingSigmaRad: 0 });
    const first = [deterministic.finalPositions[0], deterministic.finalPositions[1], deterministic.finalPositions[2]];
    for (let sample = 1; sample < deterministic.samples; sample++) {
      for (let i = 0; i < 3; i++) expect(deterministic.finalPositions[3 * sample + i]).toBeCloseTo(first[i], 9);
    }
    expect(deterministic.sigma3.semiMajorKm).toBeLessThan(1e-9);
  });

  it('matches the committed Go/TypeScript golden fixture', () => {
    const fixture = JSON.parse(readFileSync('internal/dispersion/testdata/dispersion_golden.json', 'utf8')) as {
      config: DispersionConfig;
      sigma1: { semiMajorKm: number; semiMinorKm: number };
      sigma3: { semiMajorKm: number; semiMinorKm: number };
      firstPositions: number[][];
    };
    const golden = runDispersion(fixture.config);
    expect(golden.sigma1.semiMajorKm).toBeCloseTo(fixture.sigma1.semiMajorKm, 9);
    expect(golden.sigma1.semiMinorKm).toBeCloseTo(fixture.sigma1.semiMinorKm, 9);
    expect(golden.sigma3.semiMajorKm).toBeCloseTo(fixture.sigma3.semiMajorKm, 9);
    expect(golden.sigma3.semiMinorKm).toBeCloseTo(fixture.sigma3.semiMinorKm, 9);
    for (let sample = 0; sample < 3; sample++)
      for (let i = 0; i < 3; i++) expect(golden.finalPositions[3 * sample + i]).toBeCloseTo(fixture.firstPositions[sample][i], 8);
  });
});
