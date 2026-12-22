import { describe, expect, it } from 'vitest';
import { solvePoweredDescent6Dof, type Descent6DofConfig } from '../poweredDescent6dof';
import { LUNAR_SITES } from '../lunarSites';
import { DESCENT_6DOF_CONFIG } from './descentFixture';

const siteConfig = (siteId: string): Descent6DofConfig => {
  const site = LUNAR_SITES.find((entry) => entry.id === siteId) ?? LUNAR_SITES[0];
  return {
    ...DESCENT_6DOF_CONFIG,
    gravityMS2: site.gravityMS2,
    hazards: site.hazards,
    initialState: {
      ...DESCENT_6DOF_CONFIG.initialState,
      positionM: site.startPositionM,
      velocityMS: site.startVelocityMS,
    },
  };
};

describe('pinpoint gate across every landing preset', () => {
  const presets: Array<[string, Descent6DofConfig]> = [
    ['default hazard field', DESCENT_6DOF_CONFIG],
    ['hazard-free corridor', { ...DESCENT_6DOF_CONFIG, hazards: [] }],
    ['light lander (-5% mass)', { ...DESCENT_6DOF_CONFIG, initialState: { ...DESCENT_6DOF_CONFIG.initialState, massKg: DESCENT_6DOF_CONFIG.initialState.massKg * 0.95 } }],
    ['heavy lander (+5% mass)', { ...DESCENT_6DOF_CONFIG, initialState: { ...DESCENT_6DOF_CONFIG.initialState, massKg: DESCENT_6DOF_CONFIG.initialState.massKg * 1.05 } }],
    ...LUNAR_SITES.map((site): [string, Descent6DofConfig] => [site.name, siteConfig(site.id)]),
  ];

  for (const [name, config] of presets) {
    it(`${name} converges below 5 cm with positive hazard clearance`, () => {
      const solution = solvePoweredDescent6Dof(config);
      expect(solution.terminalPositionErrorM).toBeLessThan(0.05);
      expect(solution.terminalVelocityMS).toBeLessThan(0.05);
      expect(solution.minHazardClearanceM).toBeGreaterThan(0);
      expect(solution.maxTiltDeg).toBeLessThanOrEqual(config.limits.tiltMaxDeg + 1e-6);
      expect(solution.pinpointGatePassed).toBe(true);
    }, 180000);
  }
});
