import { describe, expect, it } from 'vitest';
import { generateBreakup, planAvoidanceBurn, simulateCascade } from '../kessler';
import { stateFromElements } from '../orbit';
import { dot, sub } from '../vec';

const ORBIT = { a: 6900, e: 0.0008, i: 0.9, raan: 0.4, argp: 0.2, M: 0, epoch: 0 };

describe('Kessler cascade screening', () => {
  it('sizes the avoidance burn inversely with miss distance', () => {
    const near = planAvoidanceBurn(
      { satId: 'S1', debrisId: 1, missKm: 1, relSpeedKmS: 10, satellitePos: [7000, 0, 0], debrisPos: [6999, 0, 0] },
      600,
    );
    const far = planAvoidanceBurn(
      { satId: 'S1', debrisId: 1, missKm: 8, relSpeedKmS: 10, satellitePos: [7000, 0, 0], debrisPos: [6992, 0, 0] },
      600,
    );
    expect(near.dvMs).toBeGreaterThan(far.dvMs);
    expect(near.propellantKg).toBeGreaterThanOrEqual(0);
    expect(dot(near.direction, sub([7000, 0, 0], [6999, 0, 0]))).toBeGreaterThan(0);
  });

  it('propagates a deterministic fragmentation cloud with a bounded timeline', () => {
    const parent = stateFromElements(ORBIT);
    const options = { fragments: 120, seed: 9, steps: 12, horizonS: 3600, thresholdKm: 40 };
    const a = simulateCascade({ id: 'PARENT', ...parent }, [{ id: 'GUARD', orbit: { ...ORBIT, M: 0.02 } }], 0, options);
    const b = simulateCascade({ id: 'PARENT', ...parent }, [{ id: 'GUARD', orbit: { ...ORBIT, M: 0.02 } }], 0, options);
    expect(a.timeline).toHaveLength(12);
    expect(a.totalDvMs).toBe(b.totalDvMs);
    expect(a.conjunctions).toBe(b.conjunctions);
    expect(a.alive).toBeLessThanOrEqual(a.fragments);
    expect(a.fragments).toBeGreaterThan(80);
    expect(a.totalDvMs).toBeGreaterThanOrEqual(0);
  });

  it('counts conjunctions and avoidance burns for a co-orbiting guard', () => {
    const parent = stateFromElements(ORBIT);
    const report = simulateCascade(
      { id: 'PARENT', ...parent },
      [{ id: 'GUARD', orbit: { ...ORBIT, M: 0.01 } }],
      0,
      { fragments: 150, seed: 3, steps: 20, horizonS: 4800, thresholdKm: 60 },
    );
    expect(report.conjunctions).toBeGreaterThan(0);
    expect(report.burns).toBeGreaterThan(0);
    expect(report.totalDvMs).toBeGreaterThan(0);
  });

  it('keeps the legacy breakup generator momentum-conserving', () => {
    const { r, v } = stateFromElements(ORBIT);
    const debris = generateBreakup('P', r, v, 0, 40, 5);
    expect(debris.length).toBeGreaterThan(20);
    const mean = debris.reduce(
      (acc, d) => {
        const s = stateFromElements(d.orbit);
        return [acc[0] + s.v[0] / debris.length, acc[1] + s.v[1] / debris.length, acc[2] + s.v[2] / debris.length];
      },
      [0, 0, 0],
    );
    expect(Math.hypot(mean[0] - v[0], mean[1] - v[1], mean[2] - v[2])).toBeLessThan(0.08);
  });
});
