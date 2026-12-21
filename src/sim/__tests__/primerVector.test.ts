import { describe, expect, it } from 'vitest';
import { optimizeImpulses, primerHistory, solveL1Impulses } from '../primerVector';
import { correctHaloStm, propagateCr3bpStm } from '../cr3bp';
import { CISLUNAR_PRESETS, EARTH_MOON_SYSTEM } from '../cislunar';

const identity = (n: number): number[][] =>
  Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => (i === j ? 1 : 0)));

describe('exact L1 impulse solver', () => {
  it('recovers a unique square solution', () => {
    const b = [1, -2, 3, 0.5, -1, 0];
    const solution = solveL1Impulses(identity(6), b);
    expect(solution).not.toBeNull();
    expect(solution!.cost).toBeCloseTo(7.5, 10);
    solution!.u.forEach((value, i) => expect(value).toBeCloseTo(b[i], 10));
    expect(Math.max(...solution!.dual.map(Math.abs))).toBeCloseTo(1, 10);
  });

  it('never exceeds the triangle-inequality bound with redundant columns', () => {
    const A = identity(6).map((row) => [...row, ...row]);
    const b = [1, -2, 3, 0.5, -1, 0.25];
    const solution = solveL1Impulses(A, b);
    expect(solution).not.toBeNull();
    expect(solution!.cost).toBeCloseTo(b.reduce((sum, value) => sum + Math.abs(value), 0), 8);
  });

  it('finds the sparse optimum on a rank-deficient geometry', () => {
    const A = [
      [1, 1, 1],
      [0, 1, 1],
    ];
    const solution = solveL1Impulses(A, [1, 0]);
    expect(solution).not.toBeNull();
    expect(solution!.cost).toBeCloseTo(1, 8);
    expect(Math.abs(solution!.u[0])).toBeCloseTo(1, 8);
  });

  it('returns a primal-feasible point with a valid dual certificate on random problems', () => {
    let seed = 12345;
    const rand = (): number => {
      seed = (seed * 1103515245 + 12345) % 2147483648;
      return seed / 2147483648 - 0.5;
    };
    for (let trial = 0; trial < 12; trial++) {
      const A = Array.from({ length: 6 }, () => Array.from({ length: 8 }, () => rand() * 2));
      const b = Array.from({ length: 6 }, () => rand());
      const solution = solveL1Impulses(A, b);
      expect(solution).not.toBeNull();
      for (let i = 0; i < 6; i++) {
        const value = A[i].reduce((sum, a, j) => sum + a * solution!.u[j], 0);
        expect(Math.abs(value - b[i])).toBeLessThan(1e-7);
      }
      for (let j = 0; j < 8; j++) {
        const projection = A.reduce((sum, row, i) => sum + row[j] * solution!.dual[i], 0);
        expect(Math.abs(projection)).toBeLessThanOrEqual(1 + 1e-6);
      }
    }
  });
});

describe('primer-vector maneuver optimization', () => {
  const mu = EARTH_MOON_SYSTEM.mu;
  const preset = CISLUNAR_PRESETS.find((entry) => entry.id === 'nrho')!;
  const orbit = correctHaloStm(mu, preset.z0, preset.seed)!;
  const T = orbit.periodTU * 0.5;
  const drifted = (() => {
    const prop = propagateCr3bpStm(orbit.initialState, mu, 0, T, { tolerance: 1e-12, maxStep: T / 24 });
    const target = prop.state.slice();
    target[0] += 2e-5;
    target[4] -= 1e-6;
    return target;
  })();

  it('designs a feasible two-impulse plan whose active primer axes are saturated', () => {
    const solution = optimizeImpulses(orbit.initialState, drifted, mu, T, 2, {
      timeIterations: 1,
      goldenTolerance: 1e-2,
    });
    expect(solution).not.toBeNull();
    expect(solution!.totalDv).toBeGreaterThan(0);
    expect(solution!.residual).toBeLessThan(1e-7);
    expect(solution!.times[0]).toBeLessThan(solution!.times[1]);
    solution!.dvs.forEach((dv, index) => {
      solution!.primerVectors[index].forEach((projection, axis) => {
        expect(Math.abs(projection)).toBeLessThanOrEqual(1 + 1e-6);
        if (Math.abs(dv[axis]) > 1e-6) expect(Math.abs(projection)).toBeCloseTo(1, 5);
      });
    });
  });

  it('three impulses cost no more than two', () => {
    const two = optimizeImpulses(orbit.initialState, drifted, mu, T, 2, {
      timeIterations: 1,
      goldenTolerance: 2e-2,
    });
    const three = optimizeImpulses(orbit.initialState, drifted, mu, T, 3, {
      timeIterations: 1,
      goldenTolerance: 2e-2,
    });
    expect(two).not.toBeNull();
    expect(three).not.toBeNull();
    expect(three!.totalDv).toBeLessThanOrEqual(two!.totalDv + 1e-9);
  });

  it('primer history peaks at one near the optimal burns', () => {
    const solution = optimizeImpulses(orbit.initialState, drifted, mu, T, 2, {
      timeIterations: 1,
      goldenTolerance: 2e-2,
    });
    expect(solution).not.toBeNull();
    const history = primerHistory(orbit.initialState, mu, T, solution!.dual, 60);
    expect(history.length).toBeGreaterThan(10);
    expect(history.every((sample) => Number.isFinite(sample.magnitude))).toBe(true);
    // p(T) = lambda_v(T) = y_v, so the history must close on the dual velocity part.
    const terminal = history.reduce((best, sample) => (Math.abs(sample.t - T) < Math.abs(best.t - T) ? sample : best));
    for (let k = 0; k < 3; k++) expect(terminal.primer[k]).toBeCloseTo(solution!.dual[3 + k], 6);
    for (const burn of solution!.times) {
      const nearest = history.reduce((best, sample) => (Math.abs(sample.t - burn) < Math.abs(best.t - burn) ? sample : best));
      expect(nearest.magnitude).toBeLessThanOrEqual(Math.sqrt(3) + 0.05);
    }
  });
});
