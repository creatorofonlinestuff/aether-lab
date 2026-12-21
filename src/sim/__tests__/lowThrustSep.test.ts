import { describe, expect, it } from 'vitest';
import { planSepSpiral, type SepConfig } from '../lowThrustSep';

const base: SepConfig = {
  mu: 398600.4418,
  r0Km: 6778,
  rfKm: 8000,
  thrustN: 2,
  massKg: 2000,
  ispS: 3000,
  arcs: 5,
  durationDays: 30,
};

describe('SEP low-thrust spiral', () => {
  it('raises the orbit to the target radius', () => {
    const result = planSepSpiral(base);
    expect(result.converged).toBe(true);
    expect(Math.abs(result.finalRadiusKm - base.rfKm) / base.rfKm).toBeLessThan(0.05);
    expect(result.finalEccentricity).toBeLessThan(0.25);
  }, 20000);

  it('respects mass accounting and the rocket equation', () => {
    const result = planSepSpiral(base);
    expect(result.propellantKg).toBeGreaterThan(0);
    expect(result.propellantKg).toBeLessThan(base.massKg * 0.5);
    expect(result.finalMassKg).toBeCloseTo(base.massKg - result.propellantKg, 6);
    const rocketDeltaV = base.ispS * 9.80665e-3 * Math.log(base.massKg / result.finalMassKg);
    expect(result.deltaVKmS).toBeCloseTo(rocketDeltaV, 6);
  }, 20000);

  it('is deterministic and produces a monotonic mass profile', () => {
    const first = planSepSpiral(base);
    const second = planSepSpiral(base);
    expect(first.objective).toBe(second.objective);
    expect(first.finalMassKg).toBe(second.finalMassKg);
    for (let k = 1; k < first.samples.length; k++) expect(first.samples[k].massKg).toBeLessThanOrEqual(first.samples[k - 1].massKg + 1e-12);
  }, 20000);

  it('reports a primer-vector alignment with the indirect steering law', () => {
    const result = planSepSpiral(base);
    expect(result.primerAlignment).toBeGreaterThan(0.35);
    expect(result.primerAlignment).toBeLessThanOrEqual(1.0001);
    expect(result.spiralTurns).toBeGreaterThan(0);
  }, 20000);

  it('clamps arcs into feasible throttle and steering ranges', () => {
    const result = planSepSpiral(base);
    for (const arc of result.arcs) {
      expect(arc.throttle).toBeGreaterThanOrEqual(0);
      expect(arc.throttle).toBeLessThanOrEqual(1);
      expect(Math.abs(arc.angleRad)).toBeLessThanOrEqual(Math.PI / 2 + 1e-9);
    }
  }, 20000);
});
