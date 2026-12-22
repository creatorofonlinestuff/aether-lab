import { describe, expect, it } from 'vitest';
import {
  dragAccelerationAt,
  dynamicPressureAt,
  rigidBodyDerivative,
  solvePoweredDescent6Dof,
  stateToVector,
  type AeroModel,
  type AtmosphereModel,
  type DescentPlantParams,
} from '../poweredDescent6dof';
import { DESCENT_BODIES } from '../descentPlanets';
import { DESCENT_6DOF_CONFIG } from './descentFixture';

const ATMOSPHERE: AtmosphereModel = { densityKgM3: 0.02, scaleHeightM: 11100, speedOfSoundMS: 240 };
const AERO: AeroModel = {
  dragCoefficient: 1.6,
  areaM2: 15,
  pitchMomentNmPa: 2e-4,
  gridFinAuthorityNmPa: 10,
  windMS: [0, 0, 0],
  gustAmplitudeMS: 0,
  gustFrequencyRadS: 0.1,
};

describe('multi-body descent environment', () => {
  it('opposes the relative wind and decays with altitude', () => {
    const low = dragAccelerationAt([0, 0, 1000], [120, 20, -60], 2000, ATMOSPHERE, AERO);
    const high = dragAccelerationAt([0, 0, 8000], [120, 20, -60], 2000, ATMOSPHERE, AERO);
    expect(low[0] * 120 + low[1] * 20 + low[2] * -60).toBeLessThan(0);
    expect(Math.hypot(...low)).toBeGreaterThan(Math.hypot(...high));
    // A wind matching the horizontal velocity removes the horizontal drag.
    const withWind = dragAccelerationAt([0, 0, 1000], [120, 20, -60], 2000, ATMOSPHERE, { ...AERO, windMS: [120, 20, 0] });
    expect(Math.abs(withWind[0])).toBeLessThan(1e-12);
    expect(Math.abs(withWind[1])).toBeLessThan(1e-12);
  });

  it('reports dynamic pressure that falls with altitude', () => {
    const low = dynamicPressureAt([0, 0, 500], [150, 0, -40], ATMOSPHERE, AERO);
    const high = dynamicPressureAt([0, 0, 9000], [150, 0, -40], ATMOSPHERE, AERO);
    expect(low).toBeGreaterThan(high);
    expect(high).toBeGreaterThan(0);
  });

  it('gives grid fins additional control torque at dynamic pressure', () => {
    const plant = (gridFinAuthorityNmPa: number): DescentPlantParams => ({
      inertia: [5200, 5600, 3800],
      gimbalLeverM: 0.05,
      ispS: 320,
      gravity: 3.721,
      dryMassKg: 1400,
      torqueMaxNm: 6000,
      slosh: DESCENT_6DOF_CONFIG.slosh,
      rateGuardRadS: 1,
      atmosphere: ATMOSPHERE,
      aero: { ...AERO, gridFinAuthorityNmPa, windMS: [6, 2, 0] },
    });
    const state = stateToVector(DESCENT_6DOF_CONFIG.initialState);
    const control = [0, 0, 5, 5, 100, 0, 0];
    const noFins = Math.abs(rigidBodyDerivative(state, control, plant(0))[10]);
    const withFins = Math.abs(rigidBodyDerivative(state, control, plant(10))[10]);
    expect(withFins).toBeGreaterThan(noFins);
  });

  it('solves every planet preset with finite metrics', () => {
    for (const body of DESCENT_BODIES) {
      for (const site of body.sites) {
        const solution = solvePoweredDescent6Dof(site.config);
        const finite = [
          solution.terminalPositionErrorM,
          solution.terminalVelocityMS,
          solution.maxTiltDeg,
          solution.maxRateRadS,
          solution.propellantKg,
        ].every((value) => Number.isFinite(value));
        console.log(`[planet] ${body.id}/${site.id} miss=${solution.terminalMissCm.toFixed(2)}cm vel=${solution.terminalVelocityMS.toFixed(3)} tilt=${solution.maxTiltDeg.toFixed(1)} gate=${solution.pinpointGatePassed}`);
        expect(finite, `${body.id}/${site.id}`).toBe(true);
        expect(solution.terminalPositionErrorM).toBeLessThan(1e6);
        expect(solution.pinpointGatePassed, `${body.id}/${site.id}`).toBe(true);
      }
    }
  }, 600000);
});
