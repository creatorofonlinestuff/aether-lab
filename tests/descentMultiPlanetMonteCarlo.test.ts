import { describe, expect, it } from 'vitest';
import { solvePoweredDescent6Dof, type Descent6DofConfig, type TerrainHazard } from '../src/sim/poweredDescent6dof';
import { DESCENT_BODIES } from '../src/sim/descentPlanets';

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
    const distance = Math.hypot(centerX, centerY);
    if (distance < radius + 40) {
      const scale = (radius + 40) / Math.max(distance, 1e-6);
      centerX *= scale;
      centerY *= scale;
    }
    return hazard.kind === 'cylinder'
      ? { ...hazard, centerXy: [centerX, centerY] as [number, number], radiusM: radius }
      : { ...hazard, centerXy: [centerX, centerY] as [number, number], baseRadiusM: radius };
  });
}

interface RunResult {
  index: number;
  body: string;
  site: string;
  missM: number;
  velocityMS: number;
  tiltDeg: number;
  clearanceM: number;
  finite: boolean;
  success: boolean;
}

describe('150-run multi-planet descent dispersion', () => {
  it('keeps >= 98% pinpoint landings across Moon, Mars EDL and Earth VTVL', () => {
    const rng = rng32(0xa37e);
    const runs: RunResult[] = [];
    for (let index = 0; index < 150; index++) {
      const body = DESCENT_BODIES[index % DESCENT_BODIES.length];
      const site = body.sites[Math.floor(rng() * body.sites.length) % body.sites.length];
      const base = site.config;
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
        inertia: { ...base.inertia, ispS: base.inertia.ispS * uniform(rng, 0.95, 1.05) },
        limits: { ...base.limits, thrustMaxN: base.limits.thrustMaxN * uniform(rng, 0.95, 1.05) },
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
        solution.propellantKg,
      ].every((value) => Number.isFinite(value));
      const success =
        finite &&
        solution.terminalPositionErrorM < 0.25 &&
        solution.terminalVelocityMS < 0.5 &&
        solution.maxTiltDeg <= config.limits.tiltMaxDeg + 1e-6 &&
        solution.minHazardClearanceM > 0;
      runs.push({
        index,
        body: body.id,
        site: site.id,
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
    const perBody = DESCENT_BODIES.map((body) => {
      const subset = runs.filter((run) => run.body === body.id);
      return `${body.id}:${((subset.filter((run) => run.success).length / subset.length) * 100).toFixed(0)}%`;
    }).join(' ');
    console.log(`[multi-mc] success=${(successRate * 100).toFixed(1)}% failures=${failures.length} ${perBody} maxMiss=${Math.max(...runs.map((run) => run.missM)).toFixed(3)}m`);
    if (failures.length > 0) console.log('[multi-mc] failures\n' + failures.map((run) => `${run.body}/${run.site} miss=${run.missM.toFixed(2)}m vel=${run.velocityMS.toFixed(2)} clear=${run.clearanceM.toFixed(0)} tilt=${run.tiltDeg.toFixed(1)}`).join('\n'));
    expect(successRate).toBeGreaterThanOrEqual(0.98);
    expect(runs.every((run) => run.finite)).toBe(true);
  }, 900000);
});
