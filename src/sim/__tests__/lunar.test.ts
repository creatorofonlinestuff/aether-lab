import { describe, expect, it } from 'vitest';
import {
  FREE_RETURN_TLI_VY_KM_S,
  LUNAR_DISTANCE_KM,
  MOON_SOI_KM,
  lunarPointAt,
  simulateLunarFreeReturn,
} from '../lunar';
import { norm } from '../vec';

describe('CR3BP lunar free return', () => {
  const mission = simulateLunarFreeReturn(FREE_RETURN_TLI_VY_KM_S, 1e-8);

  it('integrates a returning trajectory that enters the lunar SOI', () => {
    expect(mission).not.toBeNull();
    if (!mission) return;
    expect(mission.metrics.soiEntry).toBe(true);
    expect(mission.metrics.returned).toBe(true);
    expect(mission.metrics.periseleneKm).toBeLessThan(MOON_SOI_KM);
    expect(mission.metrics.corridorDeg).toBeLessThan(0);
    expect(mission.points.length).toBeGreaterThan(100);
  });

  it('conserves the Jacobi constant along the RK45 integration', () => {
    expect(mission).not.toBeNull();
    if (!mission) return;
    expect(mission.jacobiDrift).toBeLessThan(1e-6);
  });

  it('keeps points time-ordered with the Moon at its true distance', () => {
    if (!mission) return;
    for (let k = 1; k < mission.points.length; k++) {
      expect(mission.points[k].t).toBeGreaterThan(mission.points[k - 1].t);
    }
    const moonDistance = norm(mission.points[0].moon);
    expect(moonDistance).toBeCloseTo(LUNAR_DISTANCE_KM, -1);
  });

  it('interpolates positions across the path', () => {
    if (!mission) return;
    const mid = lunarPointAt(mission, mission.points[10].t + 1);
    expect(mid).not.toBeNull();
    const end = lunarPointAt(mission, mission.points[mission.points.length - 1].t * 2);
    expect(end?.t).toBe(mission.points[mission.points.length - 1].t);
  });
});
