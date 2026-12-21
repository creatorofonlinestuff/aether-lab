import { describe, expect, it } from 'vitest';
import {
  keepOutMargin,
  lqrGain,
  propagateTh,
  solveDare,
  thDiscrete,
  thStm,
  simulateFormationLqr,
  type FormationReference,
} from '../formationGnc';
import { cwPropagate } from '../cw';
import { elementsAtTime, stateFromElements } from '../orbit';

const MU = 398600.4418;
const reference = (e: number): FormationReference => ({ mu: MU, a: 10000, e });

describe('Tschauner-Hempel relative motion', () => {
  it('reduces to Clohessy-Wiltshire on a circular reference', () => {
    const stm = thStm(reference(0), 0, 1.1);
    const initial = [12, -7, 4, 0.03, -0.02, 0.01];
    const predicted = stm.map((row) => row.reduce((sum, value, j) => sum + value * initial[j], 0));
    const cw = cwPropagate(initial as [number, number, number, number, number, number], 1.1, 1);
    for (let i = 0; i < 6; i++) expect(Math.abs(predicted[i] - cw[i])).toBeLessThan(1e-8);
  });

  it('matches finite differences of the TH flow', () => {
    const e = 0.3;
    const theta0 = 0.4;
    const theta1 = 1.3;
    const state = [10, -5, 3, 0.02, -0.01, 0.015];
    const stm = thStm(reference(e), theta0, theta1);
    const h = 1e-6;
    for (let j = 0; j < 6; j++) {
      const plus = state.slice();
      const minus = state.slice();
      plus[j] += h;
      minus[j] -= h;
      const fp = propagateTh(reference(e), plus, theta0, theta1);
      const fm = propagateTh(reference(e), minus, theta0, theta1);
      for (let i = 0; i < 6; i++) {
        const numeric = (fp.state[i] - fm.state[i]) / (2 * h);
        expect(Math.abs(numeric - stm[i][j])).toBeLessThan(1e-5 * (1 + Math.abs(numeric)));
      }
    }
  });

  it('agrees with direct nonlinear LVLH relative motion on an eccentric orbit', () => {
    const e = 0.3;
    const a = 10000;
    const elements = { a, e, i: 0, raan: 0, argp: 0, M: 0.7, epoch: 0 };
    const t0 = 0;
    const ref0 = stateFromElements(elementsAtTime(elements, t0));
    const theta0 = Math.atan2(ref0.r[1], ref0.r[0]);
    const offset = [5, -3, 2];
    const r0Mag = Math.hypot(...ref0.r);
    const hVec = [
      ref0.r[1] * ref0.v[2] - ref0.r[2] * ref0.v[1],
      ref0.r[2] * ref0.v[0] - ref0.r[0] * ref0.v[2],
      ref0.r[0] * ref0.v[1] - ref0.r[1] * ref0.v[0],
    ];
    const nuDot = Math.hypot(...hVec) / (r0Mag * r0Mag);
    const ex = ref0.r.map((value) => value / r0Mag);
    const ez = hVec.map((value) => value / Math.hypot(...hVec));
    const ey = [ez[1] * ex[2] - ez[2] * ex[1], ez[2] * ex[0] - ez[0] * ex[2], ez[0] * ex[1] - ez[1] * ex[0]];
    const neighbor0 = ref0.r.map((value, i) => value + offset[0] * ex[i] + offset[1] * ey[i] + offset[2] * ez[i]);
    // Pure position offset at t0: the inertial velocity picks up the frame
    // rotation d/dt(x ex + y ey) = x nuDot ey - y nuDot ex.
    const neighborV = ref0.v.map(
      (value, i) => value - offset[1] * nuDot * ex[i] + offset[0] * nuDot * ey[i],
    );
    // Propagate the neighbor with classic RK4 for a fixed physical time.
    const dt = 300;
    let r = neighbor0.slice();
    let v = neighborV.slice();
    const h = 0.5;
    const accel = (pos: number[]): number[] => {
      const rr = Math.hypot(...pos);
      const k = -MU / rr ** 3;
      return [pos[0] * k, pos[1] * k, pos[2] * k];
    };
    for (let t = 0; t < dt; t += h) {
      const k1r = v.slice();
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
    const ref1 = stateFromElements(elementsAtTime(elements, t0 + dt));
    const theta1 = Math.atan2(ref1.r[1], ref1.r[0]);
    const rMag = Math.hypot(...ref1.r);
    const bx = ref1.r.map((value) => value / rMag);
    const bz = [0, 0, 1];
    const by = [bz[1] * bx[2] - bz[2] * bx[1], bz[2] * bx[0] - bz[0] * bx[2], bz[0] * bx[1] - bz[1] * bx[0]];
    const delta = r.map((value, i) => value - ref1.r[i]);
    const actualLvlh = [
      delta[0] * bx[0] + delta[1] * bx[1] + delta[2] * bx[2],
      delta[0] * by[0] + delta[1] * by[1] + delta[2] * by[2],
      delta[0] * bz[0] + delta[1] * bz[1] + delta[2] * bz[2],
    ];
    const stm = thStm(reference(e), theta0, theta1);
    const predicted = stm.map((row) => row.reduce((sum, value, j) => sum + value * [offset[0], offset[1], offset[2], 0, 0, 0][j], 0));
    // Linearization error is second order in the offset: sub-kilometre here.
    for (let i = 0; i < 3; i++) expect(Math.abs(actualLvlh[i] - predicted[i])).toBeLessThan(0.3);
  });
});

describe('DARE and LQR', () => {
  it('solves the scalar DARE exactly', () => {
    // P^2 = P + 1 for A = B = Q = R = 1.
    const { P } = solveDare([[1]], [[1]], [[1]], [[1]]);
    expect(P[0][0]).toBeCloseTo((1 + Math.sqrt(5)) / 2, 8);
    const gain = lqrGain([[1]], [[1]], [[1]], [[1]]);
    expect(gain.K[0][0]).toBeCloseTo(((1 + Math.sqrt(5)) / 2) / (1 + (1 + Math.sqrt(5)) / 2), 8);
  });

  it('discretizes TH with a consistent control influence', () => {
    const { A, B } = thDiscrete(reference(0.2), 0.3, 0.2);
    expect(A).toHaveLength(6);
    expect(B).toHaveLength(6);
    expect(B.flat().every(Number.isFinite)).toBe(true);
    expect(Math.abs(B[3][0])).toBeGreaterThan(0);
    // The position influence is O(dTheta^2), the velocity influence O(dTheta).
    const tiny = thDiscrete(reference(0.2), 0.3, 1e-5);
    expect(Math.abs(tiny.B[0][0])).toBeLessThan(1e-3);
    expect(Math.abs(tiny.B[3][0])).toBeGreaterThan(Math.abs(tiny.B[0][0]) * 100);
  });

  it('stabilizes a formation offset with bounded control', () => {
    const result = simulateFormationLqr({
      reference: reference(0.3),
      initialState: [-40, 25, -12, 0, 0, 0],
      orbits: 2,
      stepsPerOrbit: 60,
      qPosition: 1,
      qVelocity: 10,
      rControl: 1e-4,
    });
    expect(result.converged).toBe(true);
    expect(result.finalRangeKm).toBeLessThan(result.initialRangeKm * 0.35);
    expect(result.controlEffortMs).toBeGreaterThan(0);
    expect(result.dareResidual).toBeLessThan(1e-6);
    expect(result.samples).toHaveLength(120);
  });

  it('deflects the approach away from a keep-out ellipsoid', () => {
    const ellipsoid = { center: [0, 0, 0] as [number, number, number], axes: [6, 6, 6] as [number, number, number] };
    expect(keepOutMargin([10, 0, 0], ellipsoid)).toBeGreaterThan(0);
    expect(keepOutMargin([1, 0, 0], ellipsoid)).toBeLessThan(0);
    const result = simulateFormationLqr({
      reference: reference(0.1),
      initialState: [20, 8, 0, 0, 0, 0],
      target: [0, 0, 0],
      orbits: 1,
      stepsPerOrbit: 80,
      keepOut: ellipsoid,
      qPosition: 1,
      qVelocity: 10,
      rControl: 1e-4,
    });
    expect(result.minKeepOutMargin).toBeGreaterThan(-0.35);
    expect(result.samples.every((sample) => Number.isFinite(sample.rangeKm))).toBe(true);
  });
});
