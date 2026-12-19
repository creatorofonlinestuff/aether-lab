import { describe, expect, it } from 'vitest';
import {
  biEllipticTransfer,
  hohmannTransfer,
  launchAzimuth,
  optimizeLaunch,
  tsiolkovskyDeltaV,
} from '../launchOptimizer';
import { G0, R_EARTH } from '../constants';

describe('Tsiolkovsky rocket equation', () => {
  it('matches the closed form for a single stage', () => {
    const dv = tsiolkovskyDeltaV({ ispSeconds: 300, wetMassKg: 100, dryMassKg: 10 });
    expect(dv).toBeCloseTo(300 * G0 * Math.log(10), 6);
  });

  it('returns zero for an invalid mass ratio', () => {
    expect(tsiolkovskyDeltaV({ ispSeconds: 300, wetMassKg: 10, dryMassKg: 10 })).toBe(0);
    expect(tsiolkovskyDeltaV({ ispSeconds: 300, wetMassKg: 5, dryMassKg: 10 })).toBe(0);
  });
});

describe('launch azimuth', () => {
  it('is due east for an equatorial orbit from the equator', () => {
    expect(launchAzimuth(0, 0)).toBeCloseTo(90, 9);
  });

  it('is due east when the target inclination equals the site latitude', () => {
    expect(launchAzimuth(28.5, 28.5)).toBeCloseTo(90, 9);
  });

  it('is due north for a polar orbit', () => {
    expect(launchAzimuth(90, 0)).toBeCloseTo(0, 9);
    expect(launchAzimuth(90, 51.6)).toBeCloseTo(0, 9);
  });

  it('returns null when inclination is below site latitude', () => {
    expect(launchAzimuth(10, 28.5)).toBeNull();
  });
});

describe('transfer budgets', () => {
  it('reproduces the classic LEO -> GEO Hohmann delta-v', () => {
    const h = hohmannTransfer(R_EARTH + 200, 42164);
    expect(h.dv1KmS).toBeCloseTo(2.45, 1);
    expect(h.dv2KmS).toBeCloseTo(1.47, 1);
    expect(h.totalKmS).toBeCloseTo(3.92, 1);
    expect(h.transferTimeS).toBeGreaterThan(18000);
  });

  it('bi-elliptic can beat Hohmann for extreme radius ratios', () => {
    const h = hohmannTransfer(7000, 400000);
    const b = biEllipticTransfer(7000, 400000, 1200000);
    expect(b.totalKmS).toBeLessThan(h.totalKmS);
  });

  it('optimizeLaunch reports azimuth, stage dv and feasibility', () => {
    const res = optimizeLaunch({
      inclinationDeg: 51.6,
      latitudeDeg: 28.5,
      targetAltitudeKm: 35786,
      stages: [
        { ispSeconds: 280, wetMassKg: 500000, dryMassKg: 60000 },
        { ispSeconds: 340, wetMassKg: 120000, dryMassKg: 10000 },
      ],
    });
    expect(res.azimuthDeg).not.toBeNull();
    expect(res.stageDeltaVKmS).toHaveLength(2);
    expect(res.totalDeltaVKmS).toBeGreaterThan(res.hohmann.totalKmS);
    expect(res.feasible).toBe(true);
  });
});
