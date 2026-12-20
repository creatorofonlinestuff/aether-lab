import { describe, expect, it } from 'vitest';
import {
  buildWalkerConstellation,
  coverageCone,
  laserCrosslinks,
  segmentClearsEarth,
  stationAccess,
  summarizeConstellation,
  walkerNotation,
  type WalkerSpec,
} from '../constellationDesigner';
import type { GroundStation } from '../groundStations';
import { R_EARTH } from '../constants';

const SPEC: WalkerSpec = {
  inclinationDeg: 53,
  totalSats: 120,
  planes: 6,
  phaseFactor: 2,
  altitudeKm: 550,
};

const EQUATOR_STATION: GroundStation = {
  id: 'test',
  name: 'Test Site',
  short: 'TST',
  lat: 0,
  lon: 0,
  altKm: 0,
  role: 'station',
  country: 'XX',
};

describe('Walker-Delta constellation designer', () => {
  it('formats the i:T/P/F notation', () => {
    expect(walkerNotation(SPEC)).toBe('53.0\u00b0:120/6/2');
  });

  it('builds T satellites across P planes with F phasing', () => {
    const sats = buildWalkerConstellation(SPEC);
    expect(sats).toHaveLength(120);
    const raans = new Set(sats.map((s) => s.orbit.raan.toFixed(6)));
    expect(raans.size).toBe(6);
    const firstPlane = sats.filter((s) => Math.abs(s.orbit.raan) < 1e-9);
    expect(firstPlane).toHaveLength(20);
    const secondPlane = sats.filter((s) => Math.abs(s.orbit.raan - Math.PI / 3) < 1e-9);
    const offset = secondPlane[0].orbit.M - firstPlane[0].orbit.M;
    expect(offset).toBeCloseTo((2 / 120) * Math.PI * 2, 9);
    expect(sats[0].orbit.a).toBeCloseTo(R_EARTH + 550, 6);
  });

  it('grows the coverage cone with altitude and shrinks it with elevation mask', () => {
    const low = coverageCone(400, 10);
    const high = coverageCone(1200, 10);
    expect(high.footprintRadiusKm).toBeGreaterThan(low.footprintRadiusKm);
    expect(high.footprintAreaMkm2).toBeGreaterThan(low.footprintAreaMkm2);
    const masked = coverageCone(550, 30);
    expect(masked.footprintRadiusKm).toBeLessThan(coverageCone(550, 5).footprintRadiusKm);
    expect(masked.centralAngleDeg).toBeGreaterThan(0);
  });

  it('rejects Earth-crossing chords but accepts grazing links', () => {
    expect(segmentClearsEarth([-7000, 0, 0], [7000, 0, 0])).toBe(false);
    expect(segmentClearsEarth([-7000, 6700, 0], [7000, 6700, 0])).toBe(true);
    expect(segmentClearsEarth([-7000, 500, 0], [7000, 500, 0])).toBe(false);
  });

  it('gates crosslinks by range and Earth occultation', () => {
    const sats = buildWalkerConstellation(SPEC);
    const links = laserCrosslinks(sats, 0, 4200);
    expect(links.length).toBeGreaterThan(0);
    expect(links.every((edge) => edge.distanceKm <= 4200)).toBe(true);
    expect(links.every((edge) => edge.latencyMs > 0)).toBe(true);
    expect(laserCrosslinks(sats, 0, 1)).toHaveLength(0);
  });

  it('detects a station directly beneath a satellite', () => {
    const [sat] = buildWalkerConstellation({
      inclinationDeg: 0,
      totalSats: 1,
      planes: 1,
      phaseFactor: 0,
      altitudeKm: 550,
    });
    const access = stationAccess([sat], [EQUATOR_STATION], 0, 5);
    expect(access[0].visible).toBe(1);
    expect(access[0].bestElevationDeg).toBeGreaterThan(88);
  });

  it('summarizes the shell consistently', () => {
    const sats = buildWalkerConstellation(SPEC);
    const summary = summarizeConstellation(SPEC, sats, [EQUATOR_STATION], 0);
    expect(summary.count).toBe(120);
    expect(summary.planes).toBe(6);
    expect(summary.perPlane).toBe(20);
    expect(summary.periodMin).toBeGreaterThan(90);
    expect(summary.periodMin).toBeLessThan(100);
    expect(summary.crosslinks).toBeGreaterThan(0);
    expect(summary.meanLinkKm).toBeGreaterThan(0);
    expect(summary.stationAccess[0].stationId).toBe('test');
  });
});
