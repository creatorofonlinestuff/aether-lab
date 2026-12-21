import { describe, expect, it } from 'vitest';
import { EARTH_MOON_SYSTEM } from '../cislunar';
import { propagateCr3bpStm } from '../cr3bp';
import { landingConfigFromCr3bp, moonRelativeFromCr3bp } from '../descentHandoff';
import { solveLunarLandingFixedTime } from '../lunarLandingGnc';

const SYSTEM = EARTH_MOON_SYSTEM;
// 2.2 km above the lunar surface, descending at 30 m/s.
const ALTITUDE_KM = 2.2;
const RHO = (ALTITUDE_KM + SYSTEM.secondaryRadiusKm) / SYSTEM.distanceKm;
const DESCENT_KM_S = 0.03;
const W = (DESCENT_KM_S * SYSTEM.timeUnitS) / SYSTEM.distanceKm;
const STATE = [1 - SYSTEM.mu + RHO, 0, 0, -W, -RHO, 0];

describe('CR3BP descent handoff', () => {
  it('converts the Moon-relative state into an ENU landing frame', () => {
    const handoff = moonRelativeFromCr3bp(STATE, SYSTEM);
    expect(handoff.altitudeKm).toBeCloseTo(ALTITUDE_KM, 9);
    expect(handoff.positionKm[0]).toBe(0);
    expect(handoff.positionKm[1]).toBe(0);
    expect(handoff.positionKm[2]).toBeCloseTo(ALTITUDE_KM, 9);
    expect(handoff.velocityKmS[0]).toBeCloseTo(0, 12);
    expect(handoff.velocityKmS[1]).toBeCloseTo(0, 12);
    expect(handoff.velocityKmS[2]).toBeCloseTo(-DESCENT_KM_S, 12);
    const { east, north, up } = handoff.frame;
    for (const vector of [east, north, up]) expect(Math.hypot(...vector)).toBeCloseTo(1, 12);
    expect(east[0] * north[0] + east[1] * north[1] + east[2] * north[2]).toBeCloseTo(0, 12);
  });

  it('preserves the Jacobi constant through DOP853 STM propagation', () => {
    const before = moonRelativeFromCr3bp(STATE, SYSTEM).jacobi;
    // 0.0005 TU is ~188 s, the descent-relevant horizon; longer spans impact.
    const propagated = propagateCr3bpStm(STATE, SYSTEM.mu, 0, 0.0005, { tolerance: 1e-12, maxStep: 5e-5 });
    const after = moonRelativeFromCr3bp(propagated.state, SYSTEM).jacobi;
    expect(propagated.jacobiDrift).toBeLessThan(1e-11);
    expect(Math.abs(after - before)).toBeLessThan(1e-11);
  });

  it('produces a landing configuration the guidance solver converges from', () => {
    const { config, timeOfFlightHintS } = landingConfigFromCr3bp(STATE, SYSTEM, { nodes: 16 });
    expect(timeOfFlightHintS).toBeGreaterThan(120);
    expect(config.initialState.positionM[2]).toBeCloseTo(2200, 6);
    const result = solveLunarLandingFixedTime(
      { ...config, admmIterations: 600, polishIterations: 3000, glideslopeFromVerticalDeg: 85, rhoPosition: 10 },
      300,
    );
    expect(result.terminalPositionErrorM).toBeLessThan(0.5);
    expect(result.terminalVelocityMS).toBeLessThan(0.1);
  }, 60000);
});
