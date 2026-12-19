import { describe, expect, it } from 'vitest';
import { meanFromEccentric, solveKepler, trueFromEccentric } from '../kepler';
import { elementsAtTime, stateFromElements, stateToElements } from '../orbit';
import { MU_EARTH } from '../constants';
import { norm, sub } from '../vec';

describe('Kepler solver (Newton-Raphson)', () => {
  const eccentricities = [0, 0.0001, 0.1, 0.3, 0.5, 0.7, 0.8, 0.9, 0.95, 0.99];
  const meanAnomalies = [0, 0.1, Math.PI / 3, Math.PI, 4.2, 2 * Math.PI - 0.05];

  for (const e of eccentricities) {
    for (const M of meanAnomalies) {
      it(`satisfies E - e sin E = M for e=${e} M=${M.toFixed(3)}`, () => {
        const E = solveKepler(M, e);
        const residual = meanFromEccentric(E, e) - ((M % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI);
        const wrapped = Math.atan2(Math.sin(residual), Math.cos(residual));
        expect(Math.abs(wrapped)).toBeLessThan(1e-9);
      });
    }
  }

  it('converges for near-parabolic eccentricity', () => {
    const E = solveKepler(1.2, 0.999);
    expect(Number.isFinite(E)).toBe(true);
  });
});

describe('orbital state conversions', () => {
  it('round-trips state vector -> elements -> state vector', () => {
    const orbit = { a: 7200, e: 0.12, i: 0.9, raan: 1.3, argp: 0.4, M: 2.1, epoch: 0 };
    const { r, v } = stateFromElements(orbit);
    const back = stateToElements(r, v, 0);
    const { r: r2, v: v2 } = stateFromElements(back);
    expect(norm(sub(r, r2))).toBeLessThan(1e-5);
    expect(norm(sub(v, v2))).toBeLessThan(1e-8);
  });

  it('conserves specific orbital energy under two-body propagation', () => {
    const orbit = { a: 8000, e: 0.2, i: 0.6, raan: 0.2, argp: 1.1, M: 0.3, epoch: 0 };
    const energy = (t: number) => {
      const el = elementsAtTime(orbit, t);
      const { r, v } = stateFromElements(el);
      return norm(v) ** 2 / 2 - MU_EARTH / norm(r);
    };
    const e0 = energy(0);
    for (const t of [60, 600, 3600, 86400]) {
      expect(Math.abs(energy(t) - e0) / Math.abs(e0)).toBeLessThan(1e-9);
    }
  });

  it('keeps eccentric anomaly consistent between true and eccentric', () => {
    const e = 0.4;
    for (const E of [0.2, 1.2, 2.5, 5.5]) {
      const nu = trueFromEccentric(E, e);
      const recovered = 2 * Math.atan2(Math.sqrt(1 - e) * Math.sin(nu / 2), Math.sqrt(1 + e) * Math.cos(nu / 2));
      expect(Math.abs(Math.atan2(Math.sin(recovered - E), Math.cos(recovered - E)))).toBeLessThan(1e-12);
    }
  });
});
