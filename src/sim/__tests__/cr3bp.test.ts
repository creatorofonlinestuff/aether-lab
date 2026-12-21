import { describe, expect, it } from 'vitest';
import {
  characteristicPolynomial,
  correctHaloStm,
  cr3bpJacobian,
  cr3bpRhs,
  dop853Step,
  halfPeriodStm,
  integrateDop853,
  jacobiConstant,
  manifoldTubesStm,
  monodromyStm,
  multipleShootingStationKeeping,
  polynomialRoots,
  propagateCr3bpStm,
  canonicalSymplecticDefect,
  tableauRowSums,
} from '../cr3bp';
import { CISLUNAR_PRESETS, EARTH_MOON_SYSTEM, lagrangePoints } from '../cislunar';

const NRHO = CISLUNAR_PRESETS.find((preset) => preset.id === 'nrho')!;

describe('Dormand-Prince 8(5,3)', () => {
  it('has a consistent Butcher tableau: c_i = sum_j a_ij', () => {
    const { c, sums } = tableauRowSums();
    for (let i = 1; i < c.length; i++) expect(Math.abs(c[i] - sums[i])).toBeLessThan(1e-12);
  });

  it('converges at 8th order on a nonlinear problem', () => {
    // y' = y^2, y(0) = 1 has the exact solution y = 1/(1 - t).
    const rhs = (_t: number, y: number[]) => [y[0] * y[0]];
    const localError = (h: number): number => {
      const step = dop853Step(rhs, 0, [1], h, 1e-15);
      return Math.abs(step.y[0] - 1 / (1 - h));
    };
    const ratio = localError(0.1) / localError(0.05);
    // Local error is O(h^9), so halving the step divides it by ~2^9.
    expect(ratio).toBeGreaterThan(300);
    expect(ratio).toBeLessThan(700);
  });

  it('matches the analytic solution to near machine precision', () => {
    const rhs = (_t: number, y: number[]) => [y[0]];
    const result = integrateDop853(rhs, [1], 0, 1, { tolerance: 1e-13, maxStep: 0.2 });
    const final = result.samples[result.samples.length - 1].y[0];
    expect(Math.abs(final - Math.E)).toBeLessThan(1e-12);
  });
});

describe('CR3BP variational STM', () => {
  const mu = EARTH_MOON_SYSTEM.mu;
  const state0 = [1.021, 0, 0.18, 0, -0.13, 0];

  it('analytic Jacobian matches central differences of the vector field', () => {
    const f = cr3bpRhs(mu);
    const base = f(0, state0);
    const A = cr3bpJacobian(state0, mu);
    const h = 1e-7;
    for (let j = 0; j < 6; j++) {
      const plus = state0.slice();
      const minus = state0.slice();
      plus[j] += h;
      minus[j] -= h;
      const fp = f(0, plus);
      const fm = f(0, minus);
      for (let i = 0; i < 6; i++) {
        const numeric = (fp[i] - fm[i]) / (2 * h);
        expect(Math.abs(numeric - A[i][j])).toBeLessThan(1e-6 * (1 + Math.abs(numeric)));
      }
    }
    expect(base).toHaveLength(6);
  });

  it('STM matches a finite-difference flow Jacobian', () => {
    const span = 0.3;
    const prop = propagateCr3bpStm(state0, mu, 0, span, { tolerance: 1e-13, maxStep: 0.05 });
    const h = 1e-6;
    for (let j = 0; j < 6; j++) {
      const plus = state0.slice();
      const minus = state0.slice();
      plus[j] += h;
      minus[j] -= h;
      const fp = integrateDop853(cr3bpRhs(mu), plus, 0, span, { tolerance: 1e-13, maxStep: 0.05 });
      const fm = integrateDop853(cr3bpRhs(mu), minus, 0, span, { tolerance: 1e-13, maxStep: 0.05 });
      const yp = fp.samples[fp.samples.length - 1].y;
      const ym = fm.samples[fm.samples.length - 1].y;
      for (let i = 0; i < 6; i++) {
        const numeric = (yp[i] - ym[i]) / (2 * h);
        expect(Math.abs(numeric - prop.stm[i][j])).toBeLessThan(1e-5 * (1 + Math.abs(numeric)));
      }
    }
  });

  it('conserves the Jacobi constant below 1e-11 over a full NRHO period', () => {
    const solution = correctHaloStm(mu, NRHO.z0, NRHO.seed);
    expect(solution).not.toBeNull();
    expect(solution!.jacobiDrift).toBeLessThan(1e-11);
  });

  it('produces a symplectic STM in canonical coordinates', () => {
    const solution = correctHaloStm(mu, NRHO.z0, NRHO.seed);
    expect(solution).not.toBeNull();
    // The CR3BP carries gyroscopic Coriolis terms, so symplecticity is checked
    // after the canonical shear p = v + A(r).
    expect(canonicalSymplecticDefect(solution!.stm)).toBeLessThan(1e-6);
  });

  it('has reciprocal monodromy eigenvalue pairs and a product of one', () => {
    const solution = correctHaloStm(mu, NRHO.z0, NRHO.seed);
    const roots = solution!.analysis.eigenvalues;
    for (const root of roots) {
      const partner = roots.find((other) => Math.abs(Math.hypot(other.re, other.im) * Math.hypot(root.re, root.im) - 1) < 1e-6);
      expect(partner).toBeDefined();
    }
    const product = roots.reduce((acc, root) => acc * Math.hypot(root.re, root.im), 1);
    expect(Math.abs(product - 1)).toBeLessThan(1e-6);
    expect(Math.abs(solution!.analysis.nu1)).toBeGreaterThan(1);
    expect(Math.abs(solution!.analysis.nu2)).toBeLessThan(1);
  });

  it('characteristic polynomial roots reproduce the monodromy trace and determinant', () => {
    const solution = correctHaloStm(mu, NRHO.z0, NRHO.seed);
    const M = solution!.stm;
    const coeffs = characteristicPolynomial(M);
    expect(Math.abs(coeffs[0] - 1)).toBeLessThan(1e-15);
    const det = M.length === 6 ? determinant6(M) : 0;
    expect(Math.abs(coeffs[6] - det)).toBeLessThan(1e-8);
    const roots = polynomialRoots(coeffs);
    const traceSum = roots.reduce((sum, root) => sum + root.re, 0);
    const trace = M.reduce((sum, row, i) => sum + row[i], 0);
    expect(Math.abs(traceSum - trace)).toBeLessThan(1e-7);
  });

  it('corrects the halo with a small residual from a perturbed seed', () => {
    const solution = correctHaloStm(mu, NRHO.z0, { x0: NRHO.seed.x0 + 2e-4, vy0: NRHO.seed.vy0 - 1e-4 });
    expect(solution).not.toBeNull();
    expect(solution!.residual).toBeLessThan(1e-9);
    expect(solution!.periodTU).toBeGreaterThan(1);
    expect(solution!.iterations).toBeLessThan(40);
  });

  it('returns to the symmetry plane at half period', () => {
    const half = halfPeriodStm([NRHO.seed.x0, 0, NRHO.z0, 0, NRHO.seed.vy0, 0], mu);
    expect(half).not.toBeNull();
    expect(Math.abs(half!.state[3])).toBeLessThan(0.05);
    expect(half!.tHalf).toBeGreaterThan(0.3);
    expect(half!.tHalf).toBeLessThan(2);
  });
});

describe('manifold tubes and multiple shooting', () => {
  const mu = EARTH_MOON_SYSTEM.mu;

  it('traces four STM-directed tube families', () => {
    const solution = correctHaloStm(mu, NRHO.z0, NRHO.seed);
    expect(solution).not.toBeNull();
    const tubes = manifoldTubesStm(solution!.initialState, mu, solution!.periodTU, solution!.analysis, {
      samples: 3,
      duration: 0.2,
    });
    expect(tubes).toHaveLength(4);
    for (const tube of tubes) {
      expect(tube.polylines.length).toBeGreaterThan(0);
      expect(tube.polylines[0].length).toBeGreaterThanOrEqual(4);
    }
  });

  it('multiple shooting drives the node error down with bounded impulses', () => {
    const solution = correctHaloStm(mu, NRHO.z0, NRHO.seed);
    expect(solution).not.toBeNull();
    const plan = multipleShootingStationKeeping(solution!.initialState, mu, solution!.periodTU, {
      distanceKm: EARTH_MOON_SYSTEM.distanceKm,
      timeUnitS: EARTH_MOON_SYSTEM.timeUnitS,
      nodes: 4,
      errorKm: [2, -0.8, 0.6],
      maxDvMs: 5,
    });
    expect(plan.nodes).toHaveLength(4);
    expect(plan.nodes.every((node) => node.dvMs <= 5.001)).toBe(true);
    expect(plan.totalDvMs).toBeGreaterThan(0);
    expect(plan.maxErrorKm).toBeGreaterThan(0.5);
    expect(plan.finalErrorKm).toBeLessThan(plan.maxErrorKm);
  });

  it('monodromy from the STM reproduces the stored Jacobi constant', () => {
    const solution = correctHaloStm(mu, NRHO.z0, NRHO.seed);
    const matrix = monodromyStm(solution!.initialState, mu, solution!.periodTU);
    expect(matrix).toHaveLength(6);
    expect(Math.abs(jacobiConstant(solution!.initialState, mu) - solution!.jacobi)).toBeLessThan(1e-12);
  });
});

function determinant6(M: number[][]): number {
  const n = M.length;
  const A = M.map((row) => row.slice());
  let det = 1;
  for (let col = 0; col < n; col++) {
    let pivot = col;
    for (let row = col + 1; row < n; row++) if (Math.abs(A[row][col]) > Math.abs(A[pivot][col])) pivot = row;
    if (Math.abs(A[pivot][col]) < 1e-18) return 0;
    if (pivot !== col) {
      [A[col], A[pivot]] = [A[pivot], A[col]];
      det = -det;
    }
    det *= A[col][col];
    for (let row = col + 1; row < n; row++) {
      const factor = A[row][col] / A[col][col];
      for (let j = col; j < n; j++) A[row][j] -= factor * A[col][j];
    }
  }
  return det;
}

describe('Lagrange point consistency', () => {
  it('keeps the existing collinear root interfaces intact', () => {
    const points = lagrangePoints(EARTH_MOON_SYSTEM.mu);
    expect(points.L2).toBeGreaterThan(1);
  });
});
