import { describe, expect, it } from 'vitest';
import {
  solveLunarLanding,
  solveLunarLandingFixedTime,
  projectThrustCap,
  projectGlideslope,
  type LunarLandingConfig,
} from '../lunarLandingGnc';

const CONFIG: LunarLandingConfig = {
  initialState: { positionM: [6000, 3000, 2200], velocityMS: [-45, -25, -30], massKg: 1500 },
  dryMassKg: 700,
  thrustMaxN: 16000,
  thrustMinN: 1000,
  ispS: 311,
  nodes: 40,
  timeOfFlightMinS: 120,
  timeOfFlightMaxS: 600,
  admmIterations: 3000,
  admmTolerance: 1e-4,
  rhoPosition: 10,
  glideslopeFromVerticalDeg: 85,
  bisectionSteps: 4,
};

describe('lunar landing guidance', () => {
  it('pinpoints the pad and nulls the touchdown velocity', () => {
    const solution = solveLunarLanding(CONFIG);
    console.log({
      converged: solution.converged,
      tof: solution.timeOfFlightS,
      posErr: solution.terminalPositionErrorM,
      vel: solution.terminalVelocityMS,
      cone: solution.maxConeViolation,
      gs: solution.maxGlideslopeViolationM,
      thrustN: solution.maxThrustViolationN,
      iters: solution.admmIterations,
      primal: solution.primalResidual,
      dual: solution.dualResidual,
      prop: solution.propellantKg,
    });
    expect(solution.converged).toBe(true);
    expect(solution.terminalPositionErrorM).toBeLessThan(0.5);
    expect(solution.terminalVelocityMS).toBeLessThan(0.1);
  }, 60000);

  it('never violates thrust, tilt or glideslope bounds', () => {
    const solution = solveLunarLanding(CONFIG);
    // 1e-3 m/s^2 of cone residual at ~1.3 t is ~1.3 N; 2 N is the numerical zero.
    expect(solution.maxThrustViolationN).toBeLessThan(2);
    expect(solution.maxGlideslopeViolationM).toBeLessThan(1e-3);
    for (const node of solution.nodes.slice(0, -1)) {
      expect(node.thrustMagnitudeN).toBeGreaterThanOrEqual(CONFIG.thrustMinN - 2);
      expect(node.thrustMagnitudeN).toBeLessThanOrEqual(CONFIG.thrustMaxN + 2);
      expect(node.massKg).toBeGreaterThanOrEqual(CONFIG.dryMassKg);
      expect(node.glideslopeSlackM).toBeGreaterThanOrEqual(-1e-3);
    }
  }, 60000);

  it('is deterministic', () => {
    const a = solveLunarLandingFixedTime(CONFIG, 300);
    const b = solveLunarLandingFixedTime(CONFIG, 300);
    expect(a.U).toEqual(b.U);
    expect(a.primalResidual).toBe(b.primalResidual);
  }, 60000);

  it('projects onto the thrust cap and glideslope cone', () => {
    const cap = projectThrustCap([3, 0, 0], 1, Math.cos(Math.PI / 4));
    expect(Math.hypot(...cap)).toBeLessThanOrEqual(1 + 1e-12);
    expect(cap[2]).toBeGreaterThanOrEqual(Math.cos(Math.PI / 4) - 1e-12);
    const inside = projectGlideslope([1, 0, 10], 1);
    expect(inside).toEqual([1, 0, 10]);
    const outside = projectGlideslope([100, 0, 1], 1);
    expect(Math.hypot(outside[0], outside[1])).toBeLessThanOrEqual(outside[2] + 1e-9);
  });
});
