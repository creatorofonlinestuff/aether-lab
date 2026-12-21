import { describe, expect, it } from 'vitest';
import { correctHaloStm, cr3bpRhs, integrateDop853 } from '../cr3bp';
import { EARTH_MOON_SYSTEM } from '../cislunar';
import {
  circularReferenceVelocity,
  computePorkchop,
  designCislunarTransfer,
  inertialToRotating,
  lambertSeed,
  rotatingToInertial,
  type CislunarTransferRequest,
} from '../cislunarTransfer';

const system = { mu: EARTH_MOON_SYSTEM.mu, distanceKm: EARTH_MOON_SYSTEM.distanceKm, timeUnitS: EARTH_MOON_SYSTEM.timeUnitS };
const nrho = correctHaloStm(system.mu, 0.18, { x0: 1.0190961989535632, vy0: -0.09679466503305346 })!;
const leoRadius = (6378.137 + 300) / EARTH_MOON_SYSTEM.distanceKm;
const departure = [-system.mu - leoRadius, 0, 0] as [number, number, number];

/** NRHO state at perilune - the natural insertion target. */
const perilune = (() => {
  const orbit = integrateDop853(cr3bpRhs(system.mu), nrho.initialState, 0, nrho.periodTU, {
    tolerance: 1e-12,
    maxStep: nrho.periodTU / 240,
    captureEvery: 1,
  });
  const moon = [1 - system.mu, 0, 0];
  let best = orbit.samples[0].y;
  let bestDistance = Infinity;
  for (const sample of orbit.samples) {
    const distance = Math.hypot(sample.y[0] - moon[0], sample.y[1] - moon[1], sample.y[2] - moon[2]);
    if (distance < bestDistance) {
      bestDistance = distance;
      best = sample.y;
    }
  }
  return best;
})();

const baseRequest = (tofTU: number): CislunarTransferRequest => ({
  system,
  departure,
  departureVelocity: circularReferenceVelocity(departure, system, false),
  target: [perilune[0], perilune[1], perilune[2]],
  targetVelocity: [perilune[3], perilune[4], perilune[5]],
  tofTU,
  prograde: true,
  segments: 4,
});

describe('rotating-frame transforms', () => {
  it('round-trips vectors', () => {
    const vector = [0.3, -0.7, 0.1];
    for (const theta of [0, 0.4, 2.9, -1.3]) {
      const roundTrip = inertialToRotating(rotatingToInertial(vector, theta), theta);
      for (let i = 0; i < 3; i++) expect(roundTrip[i]).toBeCloseTo(vector[i], 12);
    }
  });

  it('produces a transverse circular reference velocity', () => {
    const velocity = circularReferenceVelocity(departure, system, false);
    expect(velocity[2]).toBe(0);
    const relative = [departure[0] + system.mu, departure[1], departure[2]];
    // Convert back to the inertial frame: v_in = v_rot + omega x r.
    const inertial = [velocity[0] - departure[1], velocity[1] + departure[0], 0];
    expect(Math.abs(relative[0] * inertial[0] + relative[1] * inertial[1])).toBeLessThan(1e-9);
    const circular = Math.sqrt((1 - system.mu) / Math.hypot(...relative));
    expect(Math.hypot(inertial[0], inertial[1])).toBeCloseTo(circular, 6);
  });
});

describe('cislunar two-impulse transfer', () => {
  it('seeds a Lambert arc that reaches the target geometry', () => {
    const seed = lambertSeed(baseRequest(1.8));
    expect(seed).not.toBeNull();
    expect(seed!.departureVelocityRot.every(Number.isFinite)).toBe(true);
    expect(Math.hypot(...seed!.departureVelocityRot)).toBeGreaterThan(0.1);
  });

  it('returns null when Lambert cannot connect the geometry', () => {
    expect(lambertSeed(baseRequest(1e-4))).toBeNull();
  });

  it('corrects the Lambert seed with CR3BP multiple shooting', () => {
    const solution = designCislunarTransfer(baseRequest(0.8));
    expect(solution).not.toBeNull();
    expect(solution!.converged).toBe(true);
    expect(solution!.finalPositionErrorKm).toBeLessThan(5);
    expect(solution!.iterations).toBeLessThanOrEqual(14);
    expect(solution!.totalDv).toBeGreaterThan(0);
    expect(solution!.departureDv).toBeGreaterThanOrEqual(0);
    expect(solution!.arrivalDv).toBeGreaterThanOrEqual(0);
    expect(solution!.trajectory.length).toBeGreaterThan(50);
    expect(solution!.segments).toHaveLength(4);
    expect(solution!.segments.every((segment) => Number.isFinite(segment.positionErrorKm))).toBe(true);
    expect(Number.isFinite(solution!.minMoonDistanceKm)).toBe(true);
  });

  it('sweeps a porkchop grid over departure phase and time of flight', () => {
    const orbitPoints = Array.from({ length: 36 }, (_, k) => {
      const angle = (k / 36) * 2 * Math.PI;
      return [nrho.initialState[0] + 0.02 * Math.cos(angle), 0.02 * Math.sin(angle), 0.18] as [number, number, number];
    });
    const grid = computePorkchop(baseRequest(0.8), orbitPoints, [0.5, 1.4], 8);
    expect(grid.departures.length).toBe(12);
    expect(grid.tofs).toHaveLength(8);
    expect(grid.values).toHaveLength(12);
    expect(grid.values.flat().some((value) => value !== null && Number.isFinite(value))).toBe(true);
    expect(grid.best).not.toBeNull();
    expect(grid.best!.value).toBeGreaterThan(0);
  });
});
