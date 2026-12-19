import { describe, expect, it } from 'vitest';
import {
  hasLineOfSight,
  lightTimeMs,
  routeBetween,
  segmentOccludedBySphere,
  type MeshSatellite,
} from '../meshRouter';
import { R_EARTH, C_LIGHT_KM_S } from '../constants';
import type { Vec3 } from '../vec';

const arcSats = (count: number, radius: number): MeshSatellite[] =>
  Array.from({ length: count }, (_, k) => {
    const angle = (25 + (k / (count - 1)) * 130) * (Math.PI / 180);
    const pos: Vec3 = [radius * Math.cos(angle), radius * Math.sin(angle), 0];
    return { id: `S${k}`, pos };
  });

describe('ray-sphere Earth occlusion', () => {
  it('detects a chord straight through the Earth', () => {
    expect(segmentOccludedBySphere([0, 7000, 0], [0, -7000, 0])).toBe(true);
    expect(segmentOccludedBySphere([R_EARTH, 0, 0], [-R_EARTH, 0, 0])).toBe(true);
  });

  it('allows a grazing segment above the limb', () => {
    expect(segmentOccludedBySphere([7000, 7000, 0], [-7000, 7000, 0])).toBe(false);
    expect(hasLineOfSight([7000, 0, 0], [-7000, 2000, 0])).toBe(false);
  });
});

describe('Dijkstra laser mesh routing', () => {
  it('is unreachable across Earth with no relay satellites', () => {
    const route = routeBetween(
      { id: 'A', pos: [R_EARTH, 0, 0] },
      { id: 'B', pos: [-R_EARTH, 0, 0] },
      [],
      { maxRangeKm: 50000 },
    );
    expect(route.reachable).toBe(false);
  });

  it('routes over the limb through relay satellites, never through Earth', () => {
    const sats = arcSats(5, R_EARTH + 900);
    const route = routeBetween(
      { id: 'A', pos: [R_EARTH, 0, 0] },
      { id: 'B', pos: [-R_EARTH, 0, 0] },
      sats,
      { maxRangeKm: 8000 },
    );
    expect(route.reachable).toBe(true);
    expect(route.path.length).toBeGreaterThan(2);
    expect(route.path[0]).toBe('A');
    expect(route.path[route.path.length - 1]).toBe('B');
    const positions = new Map<string, Vec3>([
      ['A', [R_EARTH, 0, 0]],
      ['B', [-R_EARTH, 0, 0]],
      ...sats.map((s) => [s.id, s.pos] as [string, Vec3]),
    ]);
    for (const leg of route.legs) {
      const a = positions.get(leg.from);
      const b = positions.get(leg.to);
      expect(a && b).toBeTruthy();
      if (a && b) expect(segmentOccludedBySphere(a, b)).toBe(false);
    }
  });

  it('computes exact speed-of-light latency', () => {
    const sats: MeshSatellite[] = [{ id: 'S1', pos: [R_EARTH + 1000, 0, 0] }];
    const angle = 20 * Math.PI / 180;
    const route = routeBetween(
      { id: 'A', pos: [R_EARTH * Math.cos(angle), R_EARTH * Math.sin(angle), 0] },
      { id: 'B', pos: [R_EARTH * Math.cos(angle), -R_EARTH * Math.sin(angle), 0] },
      sats,
      { maxRangeKm: 9000 },
    );
    expect(route.reachable).toBe(true);
    expect(route.latencyMs).toBeCloseTo((route.totalKm / C_LIGHT_KM_S) * 1000, 9);
    expect(route.latencyMs).toBeCloseTo(lightTimeMs(route.totalKm), 9);
    const legSum = route.legs.reduce((sum, leg) => sum + leg.distanceKm, 0);
    expect(legSum).toBeCloseTo(route.totalKm, 6);
  });

  it('respects the max link range', () => {
    const sats = arcSats(3, R_EARTH + 900);
    const route = routeBetween(
      { id: 'A', pos: [R_EARTH, 0, 0] },
      { id: 'B', pos: [-R_EARTH, 0, 0] },
      sats,
      { maxRangeKm: 1200 },
    );
    expect(route.reachable).toBe(false);
  });
});
