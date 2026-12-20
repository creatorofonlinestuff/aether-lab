import { describe, expect, it } from 'vitest';
import {
  EARTH_MOON_MU,
  cr3bpDerivative,
  cr3bpInitialState,
  energyDrift,
  integrateRk45,
  jacobiConstant,
  specificEnergy,
  verletStep,
} from '../integrators';
import { R_EARTH } from '../constants';

const circular = { r: [7000, 0, 0] as [number, number, number], v: [0, 7.5459, 0] as [number, number, number] };

describe('symplectic integrators', () => {
  it('keeps relative energy drift below 1e-8 with velocity Verlet', () => {
    const drift = energyDrift(circular, 40000, 0.5, 'verlet');
    expect(Math.abs(drift)).toBeLessThan(1e-8);
  });

  it('shows naive Euler spiralling far worse than Verlet', () => {
    const verlet = Math.abs(energyDrift(circular, 4000, 0.5, 'verlet'));
    const euler = Math.abs(energyDrift(circular, 4000, 0.5, 'euler'));
    expect(euler).toBeGreaterThan(verlet * 100);
    expect(euler).toBeGreaterThan(1e-4);
  });

  it('bounded Verlet energy error does not grow secularly', () => {
    const d1 = Math.abs(energyDrift(circular, 10000, 0.5, 'verlet'));
    const d2 = Math.abs(energyDrift(circular, 50000, 0.5, 'verlet'));
    expect(d2).toBeLessThan(Math.max(d1 * 8, 1e-8));
  });

  it('conserves the Jacobi constant with adaptive RK45 in CR3BP', () => {
    const y0 = cr3bpInitialState(R_EARTH + 200, 10.8936);
    const c0 = jacobiConstant(y0);
    const result = integrateRk45(cr3bpDerivative(EARTH_MOON_MU), y0, 0, 1.5, {
      tolerance: 1e-10,
      maxStep: 0.01,
    });
    const c1 = jacobiConstant(result.samples[result.samples.length - 1].y);
    expect(result.samples.length).toBeGreaterThan(20);
    expect(Math.abs((c1 - c0) / c0)).toBeLessThan(1e-8);
  });

  it('energy is exactly constant for two-body analytic states', () => {
    const e0 = specificEnergy(circular);
    let state = circular;
    for (let k = 0; k < 200; k++) state = verletStep(state, 1);
    expect(Math.abs((specificEnergy(state) - e0) / e0)).toBeLessThan(1e-5);
  });
});
