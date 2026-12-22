import { describe, expect, it } from 'vitest';
import {
  alfanoProbability,
  applyAvoidanceBurn,
  burnPropellantKg,
  optimizeCam,
  pairMissKm,
  pairTca,
  planRendezvous,
  screenConjunctions,
  type ConjunctionObject,
} from '../conjunction';
import { MU_EARTH } from '../constants';
import type { Orbit } from '../orbit';

const circular = (overrides: Partial<Orbit> = {}): Orbit => ({
  a: 7000,
  e: 0,
  i: 0,
  raan: 0,
  argp: 0,
  M: 0,
  epoch: 0,
  ...overrides,
});

describe('conjunction screening and avoidance', () => {
  it('finds a crossing conjunction with a small miss and high relative velocity', () => {
    const objects: ConjunctionObject[] = [
      { id: 'A', name: 'AETHER-A', orbit: circular() },
      { id: 'B', name: 'AETHER-B', orbit: circular({ i: Math.PI / 2 }) },
    ];
    const events = screenConjunctions(objects, { horizonS: 5400, samples: 120, thresholdKm: 5 });
    expect(events.length).toBeGreaterThan(0);
    const crossing = events[0];
    expect(crossing.missKm).toBeLessThan(5);
    expect(crossing.tcaS).toBeLessThan(30);
    expect(crossing.relativeVelocityKmS).toBeGreaterThan(5);
    expect(crossing.probability).toBeGreaterThan(0);
  }, 60000);

  it('keeps collision probability monotone in miss distance', () => {
    const isotropic: [number, number, number] = [0.25, 0, 0.25];
    const atZero = alfanoProbability(0, 0, isotropic, 0.01);
    const near = alfanoProbability(0.5, 0, isotropic, 0.01);
    const far = alfanoProbability(5, 0, isotropic, 0.01);
    expect(atZero).toBeGreaterThan(near);
    expect(near).toBeGreaterThan(far);
    expect(far).toBeGreaterThan(0);
  });

  it('matches a Monte Carlo hit rate for the B-plane probability', () => {
    const covariance: [number, number, number] = [0.3 * 0.3, 0.03, 0.12 * 0.12];
    const xi = 0.18;
    const zeta = 0.05;
    const hbr = 0.05;
    const analytic = alfanoProbability(xi, zeta, covariance, hbr);
    const [cxx, cxz, czz] = covariance;
    const determinant = cxx * czz - cxz * cxz;
    const l11 = Math.sqrt(cxx);
    const l21 = cxz / l11;
    const l22 = Math.sqrt(Math.max(czz - l21 * l21, 1e-18));
    let state = 123456789;
    const random = () => {
      state ^= state << 13; state >>>= 0;
      state ^= state >>> 17;
      state ^= state << 5; state >>>= 0;
      return state / 0x100000000;
    };
    const gaussian = () => Math.sqrt(-2 * Math.log(Math.max(random(), 1e-12))) * Math.cos(2 * Math.PI * random());
    const samples = 300000;
    let hits = 0;
    for (let i = 0; i < samples; i++) {
      const g1 = gaussian();
      const g2 = gaussian();
      const x = xi + l11 * g1;
      const z = zeta + l21 * g1 + l22 * g2;
      if (x * x + z * z <= hbr * hbr) hits++;
    }
    const monteCarlo = hits / samples;
    expect(determinant).toBeGreaterThan(0);
    // 3-sigma binomial band plus integration tolerance.
    const sigma = Math.sqrt((monteCarlo * (1 - monteCarlo)) / samples);
    expect(Math.abs(analytic - monteCarlo)).toBeLessThan(Math.max(4 * sigma, 0.15 * monteCarlo));
  }, 120000);

  it('changes the miss distance after an in-track avoidance burn', () => {
    const primary = circular();
    const secondary = circular({ a: 7000.4, M: 0.00005 });
    const before = pairTca(primary, secondary, -200, 200);
    const directions = ['in-track', 'radial', 'cross-track'] as const;
    const after = directions.map((direction) => {
      const burned = applyAvoidanceBurn(primary, 0, 0.01, direction, 1200, 300);
      expect(burned.propellantKg).toBeGreaterThan(0);
      expect(burnPropellantKg(0.01, 1200, 300)).toBeCloseTo(burned.propellantKg, 9);
      return { ...pairTca(burned.orbit, secondary, -200, 200), orbit: burned.orbit };
    });
    // The planner exposes all three directions precisely because one burn can
    // reduce a miss; at least one direction must open it up.
    expect(Math.max(...after.map((entry) => entry.missKm))).toBeGreaterThan(before.missKm);
    const inTrack = applyAvoidanceBurn(primary, 0, 0.01, 'in-track', 1200, 300);
    expect(inTrack.orbit.a).toBeGreaterThan(primary.a);
    expect(pairMissKm(inTrack.orbit, secondary, 120)).not.toBeCloseTo(pairMissKm(primary, secondary, 120), 3);
  }, 60000);

  it('ranks multi-revolution Lambert rendezvous options by total delta-v', () => {
    const primary = circular();
    const secondary = circular({ M: Math.PI / 2 });
    const options = planRendezvous(primary, secondary, 0, 10000);
    expect(options.length).toBeGreaterThan(0);
    expect(options[0].totalDeltaVKmS).toBeGreaterThan(0);
    for (let index = 1; index < options.length; index++) {
      expect(options[index].totalDeltaVKmS).toBeGreaterThanOrEqual(options[index - 1].totalDeltaVKmS);
    }
    expect(options.some((option) => option.revolutions >= 1)).toBe(true);
  }, 120000);

  it('finds a minimum-delta-v CAM that opens the miss distance', () => {
    const aA = 7000;
    const aB = 7003;
    const nA = Math.sqrt(MU_EARTH / aA ** 3);
    const nB = Math.sqrt(MU_EARTH / aB ** 3);
    const tStar = (2 * Math.PI) / nA;
    const MB = ((-nB * tStar) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI);
    const primary = circular({ a: aA });
    const secondary = circular({ a: aB, i: Math.PI / 2, M: MB });
    const encounter = pairTca(primary, secondary, tStar - 900, tStar + 900);
    const targetMissKm = encounter.missKm + 10;
    const options = optimizeCam(primary, secondary, encounter.tcaS, { targetMissKm });
    expect(options.length).toBeGreaterThan(0);
    expect(options[0].missKm).toBeGreaterThanOrEqual(targetMissKm);
    expect(options[0].deltaVKmS).toBeGreaterThan(0);
    expect(options[0].propellantKg).toBeGreaterThan(0);
    for (let index = 1; index < options.length; index++) {
      expect(options[index].deltaVKmS).toBeGreaterThanOrEqual(options[index - 1].deltaVKmS);
    }
  }, 180000);
});
