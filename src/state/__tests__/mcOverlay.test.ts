import { describe, expect, it } from 'vitest';
import {
  clearMonteCarloOverlay,
  ellipsePointsKm,
  mcOverlay,
  setMonteCarloOverlay,
} from '../mcOverlay';
import { norm, sub } from '../../sim/vec';

describe('3D Monte Carlo ellipse overlay', () => {
  it('builds a closed planar ellipse around the mean state', () => {
    setMonteCarloOverlay({
      center: [7000, 120, -40],
      u: [1, 0, 0],
      v: [0, 0, 1],
      semiMajorKm: 20,
      semiMinorKm: 8,
    });
    const points = ellipsePointsKm(mcOverlay, 64);
    expect(points).toHaveLength(65);
    expect(norm(sub(points[0], points[64]))).toBeLessThan(1e-9);
    const center = mcOverlay.center as [number, number, number];
    const first = norm(sub(points[0], center));
    expect(first).toBeCloseTo(20 * mcOverlay.magnification, 6);
    for (const p of points) {
      expect(p[1]).toBeCloseTo(center[1], 9);
      expect(Number.isFinite(p[0])).toBe(true);
    }
  });

  it('is antisymmetric across the minor axis', () => {
    const points = ellipsePointsKm(mcOverlay, 4);
    const center = mcOverlay.center as [number, number, number];
    const p0 = sub(points[0], center);
    const p2 = sub(points[2], center);
    expect(p0[0] + p2[0]).toBeCloseTo(0, 9);
    expect(p0[2] + p2[2]).toBeCloseTo(0, 9);
  });

  it('clears the overlay and bumps the version', () => {
    const before = mcOverlay.version;
    clearMonteCarloOverlay();
    expect(mcOverlay.center).toBeNull();
    expect(mcOverlay.version).toBe(before + 1);
    expect(ellipsePointsKm(mcOverlay)).toHaveLength(0);
  });
});
