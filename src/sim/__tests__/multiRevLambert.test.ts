import { describe, expect, it } from 'vitest';
import { solveLambert } from '../lambert';
import { solveLambertAll, solveLambertMultiRev, stumpffWithDerivative, tofFunction } from '../multiRevLambert';

const MU = 398600.4418;

const propagate = (r0: number[], v0: number[], duration: number, h = 0.5): number[] => {
  let r = r0.slice();
  let v = v0.slice();
  const accel = (position: number[]): number[] => {
    const rr = Math.hypot(...position);
    const k = -MU / rr ** 3;
    return position.map((value) => value * k);
  };
  const steps = Math.floor(duration / h);
  for (let step = 0; step < steps; step++) {
    const k1r = v;
    const k1v = accel(r);
    const k2r = v.map((value, i) => value + (h / 2) * k1v[i]);
    const k2v = accel(r.map((value, i) => value + (h / 2) * k1r[i]));
    const k3r = v.map((value, i) => value + (h / 2) * k2v[i]);
    const k3v = accel(r.map((value, i) => value + (h / 2) * k2r[i]));
    const k4r = v.map((value, i) => value + h * k3v[i]);
    const k4v = accel(r.map((value, i) => value + h * k3r[i]));
    r = r.map((value, i) => value + (h / 6) * (k1r[i] + 2 * k2r[i] + 2 * k3r[i] + k4r[i]));
    v = v.map((value, i) => value + (h / 6) * (k1v[i] + 2 * k2v[i] + 2 * k3v[i] + k4v[i]));
  }
  return r;
};

describe('Stumpff derivatives', () => {
  it('matches central differences across all regimes', () => {
    for (const z of [-9, -1.2, -1e-4, 0, 1e-4, 0.8, 6, 20]) {
      const h = 1e-5;
      const plus = stumpffWithDerivative(z + h);
      const minus = stumpffWithDerivative(z - h);
      const base = stumpffWithDerivative(z);
      expect(Math.abs((plus.C - minus.C) / (2 * h) - base.dC), `dC at ${z}`).toBeLessThan(1e-5 * (1 + Math.abs(base.dC)));
      expect(Math.abs((plus.S - minus.S) / (2 * h) - base.dS), `dS at ${z}`).toBeLessThan(1e-5 * (1 + Math.abs(base.dS)));
    }
  });
});

describe('multi-revolution Lambert', () => {
  const r1 = [7000, 0, 0] as [number, number, number];
  const r2 = [-3000, 6000, 1000] as [number, number, number];
  const tof = 9000;

  it('reproduces the zero-rev universal solver', () => {
    const reference = solveLambert(r1, r2, tof, MU, true)!;
    const solution = solveLambertMultiRev(r1, r2, tof, MU, { revolutions: 0 })!;
    expect(solution).not.toBeNull();
    for (let i = 0; i < 3; i++) expect(solution.v1[i]).toBeCloseTo(reference.v1[i], 6);
  });

  it('has an analytic TOF derivative matching finite differences', () => {
    const z = 3.2;
    const geometry = { r1: 7000, r2: Math.hypot(...r2), A: Math.sin(1.2) * Math.sqrt((7000 * Math.hypot(...r2)) / (1 - Math.cos(1.2))), sqrtMu: Math.sqrt(MU), transferAngle: 1.2 };
    const base = tofFunction(z, geometry)!;
    const h = 1e-6;
    const plus = tofFunction(z + h, geometry)!;
    const minus = tofFunction(z - h, geometry)!;
    expect(Math.abs((plus.value - minus.value) / (2 * h) - base.derivative)).toBeLessThan(1e-6 * (1 + Math.abs(base.derivative)));
  });

  it('returns arcs that propagate from r1 to r2', () => {
    const solutions = solveLambertAll(r1, r2, tof, MU, { maxRevolutions: 3 });
    expect(solutions.length).toBeGreaterThan(1);
    for (const solution of solutions) {
      const final = propagate(r1, solution.v1, tof, 0.25);
      const error = Math.hypot(final[0] - r2[0], final[1] - r2[1], final[2] - r2[2]);
      expect(error, `rev ${solution.revolutions} ${solution.branch}`).toBeLessThan(5);
    }
  });

  it('labels both branches of a multi-rev pair', () => {
    const left = solveLambertMultiRev(r1, r2, tof, MU, { revolutions: 1, branch: 'left' });
    const right = solveLambertMultiRev(r1, r2, tof, MU, { revolutions: 1, branch: 'right' });
    expect(left).not.toBeNull();
    expect(right).not.toBeNull();
    expect(left!.z).toBeLessThan(right!.z);
    expect(left!.tofDerivative).toBeLessThan(0);
    expect(right!.tofDerivative).toBeGreaterThan(0);
  });

  it('rejects an impossible short time of flight for many revolutions', () => {
    expect(solveLambertMultiRev(r1, r2, 10, MU, { revolutions: 4 })).toBeNull();
  });
});
