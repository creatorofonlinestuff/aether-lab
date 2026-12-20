import { describe, expect, it } from 'vitest';
import { cwPropagate, cwRendezvousVelocity, dockingScore, orbitalRate, type CwState } from '../cw';

const hillDerivative = (state: number[], n: number): number[] => {
  const [x, , z, vx, vy, vz] = state;
  return [vx, vy, vz, 3 * n * n * x + 2 * n * vy, -2 * n * vx, -n * n * z];
};

const rk4 = (state: number[], n: number, dt: number, steps: number): number[] => {
  let s = state.slice();
  const h = dt / steps;
  for (let k = 0; k < steps; k++) {
    const k1 = hillDerivative(s, n);
    const k2 = hillDerivative(s.map((v, i) => v + (h / 2) * k1[i]), n);
    const k3 = hillDerivative(s.map((v, i) => v + (h / 2) * k2[i]), n);
    const k4 = hillDerivative(s.map((v, i) => v + h * k3[i]), n);
    s = s.map((v, i) => v + (h / 6) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]));
  }
  return s;
};

describe('Clohessy-Wiltshire relative motion', () => {
  const n = orbitalRate(400);
  const initial: CwState = [1.2, -3.5, 0.4, 0.0008, -0.0012, 0.0003];

  it('STM matches numerical integration of the Hill equations', () => {
    const t = 600;
    const analytic = cwPropagate(initial, t, n);
    const numeric = rk4(initial, n, t, 600);
    for (let k = 0; k < 6; k++) expect(analytic[k]).toBeCloseTo(numeric[k], 4);
  });

  it('computes the two-impulse rendezvous velocity', () => {
    const r0: [number, number, number] = [2, -4, 0.5];
    const target: [number, number, number] = [0, 0, 0];
    const t = 900;
    const v0 = cwRendezvousVelocity(r0, target, t, n);
    expect(v0).not.toBeNull();
    if (!v0) return;
    const arrival = cwPropagate([r0[0], r0[1], r0[2], v0[0], v0[1], v0[2]], t, n);
    expect(arrival[0]).toBeCloseTo(0, 5);
    expect(arrival[1]).toBeCloseTo(0, 5);
    expect(arrival[2]).toBeCloseTo(0, 5);
  });
});

describe('docking scoring gate', () => {
  it('awards 100 for a perfect approach', () => {
    const result = dockingScore({ closingRateMs: 0.05, lateralM: 0.1, angleDeg: 0.2, angularRateDegS: 0.05 });
    expect(result.score).toBe(100);
    expect(result.passed).toBe(true);
    expect(result.notes).toHaveLength(0);
  });

  it('fails a hard, misaligned approach', () => {
    const result = dockingScore({ closingRateMs: 0.8, lateralM: 3, angleDeg: 8, angularRateDegS: 1.2 });
    expect(result.passed).toBe(false);
    expect(result.score).toBeLessThan(40);
    expect(result.notes.length).toBeGreaterThan(2);
  });

  it('treats the 0.10 m/s and 1.0 deg limits as the boundary', () => {
    expect(dockingScore({ closingRateMs: 0.1, lateralM: 0.5, angleDeg: 1, angularRateDegS: 0.2 }).passed).toBe(true);
    expect(dockingScore({ closingRateMs: 0.101, lateralM: 0.5, angleDeg: 1, angularRateDegS: 0.2 }).passed).toBe(false);
    expect(dockingScore({ closingRateMs: 0.1, lateralM: 0.5, angleDeg: 1.01, angularRateDegS: 0.2 }).passed).toBe(false);
  });
});
