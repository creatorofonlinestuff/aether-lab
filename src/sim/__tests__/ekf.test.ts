import { describe, expect, it } from 'vitest';
import { OrbitEkf, gaussianPair } from '../ekf';
import { elementsAtTime, stateFromElements } from '../orbit';
import { R_EARTH } from '../constants';
import { dot, norm, sub, type Vec3 } from '../vec';
import { mulberry32 } from '../monteCarlo';

const truthElements = { a: R_EARTH + 400, e: 0.001, i: 0.9, raan: 0.6, argp: 0.3, M: 0.2, epoch: 0 };
const station: Vec3 = [R_EARTH, 0, 0];

function measurement(t: number, noiseScale: number, rand: () => number) {
  const { r, v } = stateFromElements(elementsAtTime(truthElements, t));
  const rel = sub(r, station);
  const rho = norm(rel);
  const rhoDot = dot(rel, v) / rho;
  const [g1, g2] = gaussianPair(rand);
  return { range: rho + g1 * noiseScale, rangeRate: rhoDot + g2 * noiseScale * 0.001, truth: r };
}

describe('EKF orbit determination', () => {
  it('shrinks covariance and improves the estimate with range/Doppler fixes', () => {
    const truth0 = stateFromElements(elementsAtTime(truthElements, 0));
    const initialGuess = [
      truth0.r[0] + 25,
      truth0.r[1] - 18,
      truth0.r[2] + 12,
      truth0.v[0] + 0.01,
      truth0.v[1] - 0.008,
      truth0.v[2] + 0.006,
    ];
    const ekf = new OrbitEkf(initialGuess, undefined, {
      processPosKm: 0.2,
      processVelKmS: 1e-4,
      sigmaRangeKm: 0.8,
      sigmaRangeRateKmS: 0.001,
    });
    const initialSigma = ekf.positionSigma();
    const initialError = norm(sub([initialGuess[0], initialGuess[1], initialGuess[2]], truth0.r));
    const rand = mulberry32(2026);
    let lastSigma = initialSigma;
    let t = 0;
    for (let k = 0; k < 90; k++) {
      ekf.predict(60);
      t += 60;
      const obs = measurement(t, 0.8, rand);
      const result = ekf.update(station, obs.range, obs.rangeRate);
      expect(Number.isFinite(result.positionSigmaKm)).toBe(true);
      lastSigma = result.positionSigmaKm;
    }
    expect(lastSigma).toBeLessThan(initialSigma * 0.6);
    expect(ekf.covarianceTrace()).toBeLessThan(6 * 25);
    const finalError = norm(sub([ekf.x[0], ekf.x[1], ekf.x[2]], stateFromElements(elementsAtTime(truthElements, t)).r));
    expect(finalError).toBeLessThan(initialError);
  });

  it('produces deterministic Gaussian pairs', () => {
    const a = gaussianPair(mulberry32(7));
    const b = gaussianPair(mulberry32(7));
    expect(a).toEqual(b);
    expect(Number.isFinite(a[0])).toBe(true);
  });
});
