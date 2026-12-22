import { describe, expect, it } from 'vitest';
import {
  applyAvoidanceBurn,
  burnPropellantKg,
  pairMissKm,
  pairTca,
  probabilityOfCollision,
  screenConjunctions,
  type ConjunctionObject,
} from '../conjunction';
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
    const atZero = probabilityOfCollision(0, 0.01, 0.5);
    const near = probabilityOfCollision(0.5, 0.01, 0.5);
    const far = probabilityOfCollision(5, 0.01, 0.5);
    expect(atZero).toBeGreaterThan(near);
    expect(near).toBeGreaterThan(far);
    expect(far).toBeGreaterThan(0);
  });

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
});
