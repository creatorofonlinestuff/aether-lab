import { describe, expect, it } from 'vitest';
import { mulberry32, runMonteCarlo } from '../monteCarlo';

const base = {
  r: [7000, 0, 0] as [number, number, number],
  v: [0, 7.5, 0.8] as [number, number, number],
  sigmaPosKm: 4,
  sigmaVelKmS: 0.0008,
  samples: 500,
  dt: 900,
  seed: 42,
};

describe('Monte Carlo dispersion', () => {
  it('produces a bounded 3-sigma ellipse', () => {
    const result = runMonteCarlo(base);
    expect(result.ellipse.semiMajor3SigmaKm).toBeGreaterThan(0);
    expect(result.ellipse.semiMajor3SigmaKm).toBeGreaterThanOrEqual(result.ellipse.semiMinor3SigmaKm);
    expect(result.ellipse.semiMinor3SigmaKm).toBeGreaterThanOrEqual(0);
    expect(Number.isFinite(result.ellipse.angleDeg)).toBe(true);
    expect(result.ellipse.semiMajor3SigmaKm).toBeLessThan(1000);
  });

  it('contains roughly 3-sigma of the samples inside the ellipse', () => {
    const result = runMonteCarlo(base);
    expect(result.containedFraction).toBeGreaterThan(0.97);
    expect(result.containedFraction).toBeLessThanOrEqual(1);
  });

  it('is deterministic for a fixed seed', () => {
    const a = runMonteCarlo(base);
    const b = runMonteCarlo(base);
    expect(a.mean).toEqual(b.mean);
    expect(a.ellipse).toEqual(b.ellipse);
  });

  it('caps the plotted sample list', () => {
    const result = runMonteCarlo(base);
    expect(result.samples.length).toBeLessThanOrEqual(120);
  });

  it('scales dispersion with input uncertainty', () => {
    const tight = runMonteCarlo({ ...base, sigmaVelKmS: 0.0002 });
    const loose = runMonteCarlo({ ...base, sigmaVelKmS: 0.002 });
    expect(loose.ellipse.semiMajor3SigmaKm).toBeGreaterThan(tight.ellipse.semiMajor3SigmaKm);
  });

  it('ships a deterministic PRNG', () => {
    const a = mulberry32(9);
    const b = mulberry32(9);
    expect([a(), a(), a()]).toEqual([b(), b(), b()]);
  });
});
