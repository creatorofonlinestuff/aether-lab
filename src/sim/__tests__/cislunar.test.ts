import { describe, expect, it } from 'vitest';
import {
  CISLUNAR_PRESETS,
  EARTH_MOON_SYSTEM,
  SUN_EARTH_SYSTEM,
  computeHaloOrbit,
  computeManifolds,
  lagrangePoints,
  planStationKeeping,
  type HaloOrbit,
} from '../cislunar';
import { jacobiConstant } from '../integrators';

const presetOrbit = (id: 'nrho' | 'em-l1-halo' | 'se-l2-halo'): HaloOrbit => {
  const preset = CISLUNAR_PRESETS.find((entry) => entry.id === id)!;
  const orbit = computeHaloOrbit(preset.system, preset.lpoint, preset.z0, {
    family: preset.family,
    periodHintTU: preset.periodHintTU,
    seed: preset.seed,
  });
  expect(orbit).not.toBeNull();
  return orbit!;
};

describe('CR3BP cislunar lab', () => {
  it('locates the collinear libration points', () => {
    const em = lagrangePoints(EARTH_MOON_SYSTEM.mu);
    expect(em.L1).toBeGreaterThan(0.8);
    expect(em.L1).toBeLessThan(0.86);
    expect(em.L2).toBeGreaterThan(1.14);
    expect(em.L2).toBeLessThan(1.18);
    expect(em.L3).toBeLessThan(-1);
    const se = lagrangePoints(SUN_EARTH_SYSTEM.mu);
    expect(Math.abs(se.L2 - 1.01007)).toBeLessThan(2e-4);
  });

  it('shoots the Earth-Moon L2 NRHO with a Gateway-like period', () => {
    const orbit = presetOrbit('nrho');
    expect(orbit.periodDays).toBeGreaterThan(5.5);
    expect(orbit.periodDays).toBeLessThan(7.5);
    expect(orbit.periluneAltKm).toBeGreaterThan(200);
    expect(orbit.periluneAltKm).toBeLessThan(6000);
    expect(orbit.apoluneAltKm).toBeGreaterThan(60000);
    expect(orbit.stabilityIndex).toBeGreaterThan(1);
  });

  it('conserves the Jacobi constant along the NRHO', () => {
    const orbit = presetOrbit('nrho');
    const j0 = jacobiConstant(orbit.initialState, EARTH_MOON_SYSTEM.mu);
    expect(Math.abs(j0 - orbit.jacobi)).toBeLessThan(1e-9);
    const last = orbit.points[orbit.points.length - 1];
    expect(Math.hypot(last[0] - orbit.initialState[0], last[1], last[2] - orbit.initialState[2])).toBeLessThan(1e-4);
  });

  it('shoots an Earth-Moon L1 halo for the gateway approach', () => {
    const orbit = presetOrbit('em-l1-halo');
    expect(orbit.lpoint).toBe('L1');
    expect(orbit.periodDays).toBeGreaterThan(8);
    expect(orbit.periodDays).toBeLessThan(15);
    expect(orbit.periluneAltKm).toBeGreaterThan(0);
    expect(orbit.apoluneAltKm).toBeGreaterThan(orbit.periluneAltKm);
  });

  it('shoots the Sun-Earth L2 halo near a 180 day period', () => {
    const orbit = presetOrbit('se-l2-halo');
    expect(orbit.periodDays).toBeGreaterThan(150);
    expect(orbit.periodDays).toBeLessThan(210);
    expect(orbit.apoluneAltKm).toBeGreaterThan(300000);
  });

  it('traces stable and unstable manifold tubes', () => {
    const orbit = presetOrbit('nrho');
    const tubes = computeManifolds(orbit, EARTH_MOON_SYSTEM, { samples: 3, duration: 0.3 });
    expect(tubes).toHaveLength(4);
    for (const tube of tubes) {
      expect(tube.polylines).toHaveLength(3);
      expect(tube.polylines[0].length).toBeGreaterThan(4);
    }
    const unstable = tubes.filter((tube) => tube.kind === 'unstable').flatMap((tube) => tube.polylines.flat());
    const first = orbit.points[0];
    const spread = Math.max(...unstable.map((p) => Math.hypot(p[0] - first[0], p[1] - first[1], p[2] - first[2])));
    expect(spread).toBeGreaterThan(0.01);
  });

  it('schedules low-delta-v station-keeping impulses', () => {
    const orbit = presetOrbit('nrho');
    const plan = planStationKeeping(orbit, EARTH_MOON_SYSTEM, { orbits: 6, maxDvMs: 5 });
    expect(plan.impulses).toHaveLength(6);
    expect(plan.totalDvMs).toBeGreaterThan(0);
    expect(plan.totalDvMs).toBeLessThan(60);
    expect(plan.impulses.every((impulse) => impulse.dvMs >= 0 && impulse.dvMs <= 5.001)).toBe(true);
    expect(plan.annualDvMs).toBeGreaterThan(0);
    expect(Number.isFinite(plan.meanResidualKm)).toBe(true);
  });
});
