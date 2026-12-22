import { describe, expect, it } from 'vitest';
import { solvePoweredDescent6Dof, type Descent6DofConfig, type TerrainHazard } from '../src/sim/poweredDescent6dof';
import { DESCENT_6DOF_CONFIG } from '../src/sim/__tests__/descentFixture';

/** Deterministic xorshift32 so the dispersion suite is reproducible. */
function rng32(seed: number): () => number {
  let state = seed >>> 0 || 1;
  return () => {
    state ^= state << 13;
    state >>>= 0;
    state ^= state >>> 17;
    state ^= state << 5;
    state >>>= 0;
    return state / 0x100000000;
  };
}

const uniform = (rng: () => number, lo: number, hi: number): number => lo + (hi - lo) * rng();

function perturbHazards(rng: () => number, hazards: TerrainHazard[]): TerrainHazard[] {
  return hazards.map((hazard) => {
    let centerX = hazard.centerXy[0] + uniform(rng, -120, 120);
    let centerY = hazard.centerXy[1] + uniform(rng, -120, 120);
    const radius = hazard.kind === 'cylinder'
      ? hazard.radiusM * uniform(rng, 0.9, 1.1)
      : hazard.baseRadiusM * uniform(rng, 0.9, 1.1);
    // Never let a perturbation swallow the landing pad.
    const distance = Math.hypot(centerX, centerY);
    if (distance < radius + 40) {
      const scale = (radius + 40) / Math.max(distance, 1e-6);
      centerX *= scale;
      centerY *= scale;
    }
    return hazard.kind === 'cylinder'
      ? { ...hazard, centerXy: [centerX, centerY], radiusM: radius }
      : { ...hazard, centerXy: [centerX, centerY], baseRadiusM: radius };
  });
}

interface RunResult {
  index: number;
  missM: number;
  velocityMS: number;
  tiltDeg: number;
  clearanceM: number;
  finite: boolean;
  success: boolean;
}

describe('100-run adversarial powered-descent dispersion', () => {
  it('keeps >= 98% pinpoint landings under state, mass, thrust, Isp, slosh and hazard perturbations', () => {
    const rng = rng32(0x5eed);
    const runs: RunResult[] = [];
    const tiltLimit = DESCENT_6DOF_CONFIG.limits.tiltMaxDeg;
    for (let index = 0; index < 100; index++) {
      const base = DESCENT_6DOF_CONFIG;
      const initial = base.initialState;
      const config: Descent6DofConfig = {
        ...base,
        initialState: {
          ...initial,
          positionM: [
            initial.positionM[0] + uniform(rng, -150, 150),
            initial.positionM[1] + uniform(rng, -150, 150),
            initial.positionM[2] + uniform(rng, -150, 150),
          ],
          velocityMS: [
            initial.velocityMS[0] + uniform(rng, -15, 15),
            initial.velocityMS[1] + uniform(rng, -15, 15),
            initial.velocityMS[2] + uniform(rng, -15, 15),
          ],
          massKg: initial.massKg * uniform(rng, 0.95, 1.05),
        },
        inertia: {
          ...base.inertia,
          ispS: base.inertia.ispS * uniform(rng, 0.95, 1.05),
        },
        limits: {
          ...base.limits,
          thrustMaxN: base.limits.thrustMaxN * uniform(rng, 0.95, 1.05),
        },
        slosh: {
          ...base.slosh,
          frequencyRadS: base.slosh.frequencyRadS * uniform(rng, 0.9, 1.1),
          dampingRatio: base.slosh.dampingRatio * uniform(rng, 0.8, 1.2),
        },
        hazards: perturbHazards(rng, base.hazards),
      };
      const solution = solvePoweredDescent6Dof(config);
      const finite = [
        solution.terminalPositionErrorM,
        solution.terminalVelocityMS,
        solution.maxTiltDeg,
        solution.minHazardClearanceM,
        solution.propellantKg,
      ].every((value) => Number.isFinite(value));
      const success =
        finite &&
        solution.terminalPositionErrorM < 0.25 &&
        solution.maxTiltDeg <= tiltLimit + 1e-6 &&
        solution.minHazardClearanceM > 0;
      runs.push({
        index,
        missM: solution.terminalPositionErrorM,
        velocityMS: solution.terminalVelocityMS,
        tiltDeg: solution.maxTiltDeg,
        clearanceM: solution.minHazardClearanceM,
        finite,
        success,
      });
    }
    const failures = runs.filter((run) => !run.success);
    const successRate = (runs.length - failures.length) / runs.length;
    // Printed so a regression report always carries the dispersion summary.
    console.log(`[monte-carlo] success=${(successRate * 100).toFixed(1)}% failures=${failures.length} maxMiss=${Math.max(...runs.map((run) => run.missM)).toFixed(3)}m medianMiss=${runs.map((run) => run.missM).sort((a, b) => a - b)[50].toFixed(4)}m`);
    if (failures.length > 0) console.log('[monte-carlo] failures', JSON.stringify(failures, null, 2));
    expect(successRate).toBeGreaterThanOrEqual(0.98);
    expect(runs.every((run) => run.finite)).toBe(true);
  }, 900000);
});
