import { describe, expect, it } from 'vitest';
import { generateBreakup, propagateDebris } from '../kessler';
import { stateFromElements } from '../orbit';
import { norm, type Vec3 } from '../vec';

const meanVec = (vectors: Vec3[]): Vec3 => {
  const sum: Vec3 = [0, 0, 0];
  for (const v of vectors) {
    sum[0] += v[0] / vectors.length;
    sum[1] += v[1] / vectors.length;
    sum[2] += v[2] / vectors.length;
  }
  return sum;
};

describe('Kessler fragmentation', () => {
  it('conserves linear momentum across the fragment cloud', () => {
    const r: Vec3 = [7000, 100, 0];
    const v: Vec3 = [0, 7.55, 0.1];
    const debris = generateBreakup('PARENT', r, v, 0, 400, 42);
    expect(debris.length).toBeGreaterThan(300);
    const states = debris.map((d) => stateFromElements(d.orbit));
    const meanVelocity = meanVec(states.map((s) => s.v));
    expect(Math.hypot(meanVelocity[0] - v[0], meanVelocity[1] - v[1], meanVelocity[2] - v[2])).toBeLessThan(0.05);
    const meanPosition = meanVec(states.map((s) => s.r));
    expect(Math.hypot(meanPosition[0] - r[0], meanPosition[1] - r[1], meanPosition[2] - r[2])).toBeLessThan(2);
  });

  it('produces deterministic debris for a fixed seed', () => {
    const a = generateBreakup('P', [7000, 0, 0], [0, 7.5, 0.2], 0, 50, 7);
    const b = generateBreakup('P', [7000, 0, 0], [0, 7.5, 0.2], 0, 50, 7);
    expect(a.map((d) => d.orbit.a)).toEqual(b.map((d) => d.orbit.a));
  });

  it('propagates debris positions and drops sub-orbital fragments', () => {
    const debris = generateBreakup('P', [7000, 0, 0], [0, 7.5, 0.2], 0, 10, 3);
    const pos = propagateDebris(debris[0], 120);
    expect(pos).not.toBeNull();
    if (pos) expect(norm(pos)).toBeGreaterThan(6000);
    const doomed = { ...debris[0], orbit: { ...debris[0].orbit, a: 6400, e: 0.001 } };
    expect(propagateDebris(doomed, 0)).toBeNull();
  });
});
