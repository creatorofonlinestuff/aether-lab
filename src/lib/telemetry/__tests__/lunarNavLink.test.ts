import { describe, expect, it } from 'vitest';
import {
  friisPathLossDb,
  linkBudget,
  packNavLinkFrames,
  relayDop,
  unpackNavLinkFrame,
  type LinkBudgetConfig,
  type RelaySite,
} from '../lunarNavLink';

const SQRT3 = Math.sqrt(3);
const TETRAHEDRON: RelaySite[] = [
  { id: 'A', positionKm: [1000 / SQRT3, 1000 / SQRT3, 1000 / SQRT3] },
  { id: 'B', positionKm: [1000 / SQRT3, -1000 / SQRT3, -1000 / SQRT3] },
  { id: 'C', positionKm: [-1000 / SQRT3, 1000 / SQRT3, -1000 / SQRT3] },
  { id: 'D', positionKm: [-1000 / SQRT3, -1000 / SQRT3, 1000 / SQRT3] },
];

const LINK: LinkBudgetConfig = {
  transmitPowerDbW: 10,
  transmitGainDb: 38,
  receiveGainDb: 32,
  frequencyGHz: 26.5,
  rangeKm: 400_000,
  systemLossDb: 3,
  noiseFigureDb: 2.5,
  bandwidthHz: 2e6,
  dataRateBps: 64e3,
  requiredEbN0Db: 4.5,
  ldpcCodingGainDb: 6.2,
  implementationMarginDb: 1.5,
};

describe('relay geometry', () => {
  it('matches the analytic tetrahedron DOP', () => {
    const dop = relayDop([0, 0, 0], TETRAHEDRON, -90);
    expect(dop.visible).toBe(4);
    expect(dop.pdop).toBeCloseTo(1.5, 12);
    expect(dop.gdop).toBeCloseTo(Math.sqrt(2.5), 12);
    expect(dop.tdop).toBeCloseTo(0.5, 12);
  });

  it('rejects under-determined and coplanar geometries', () => {
    expect(relayDop([0, 0, 0], TETRAHEDRON.slice(0, 3), -90).gdop).toBe(Infinity);
    const coplanar: RelaySite[] = [
      { id: 'E', positionKm: [1000, 0, 0] },
      { id: 'W', positionKm: [-1000, 0, 0] },
      { id: 'N', positionKm: [0, 1000, 0] },
      { id: 'S', positionKm: [0, -1000, 0] },
    ];
    expect(relayDop([0, 0, 0], coplanar, -90).gdop).toBe(Infinity);
  });

  it('honours the elevation mask', () => {
    const dop = relayDop([0, 0, 1737.4], TETRAHEDRON, 89.9);
    expect(dop.visible).toBeLessThan(4);
    expect(dop.gdop).toBe(Infinity);
  });
});

describe('Ka-band link budget', () => {
  it('computes Friis path loss exactly', () => {
    const expected = 92.45 + 20 * Math.log10(1000) + 20 * Math.log10(20);
    expect(friisPathLossDb(20, 1000)).toBeCloseTo(expected, 12);
  });

  it('keeps Eb/N0, margin and max rate mutually consistent', () => {
    const result = linkBudget(LINK);
    expect(result.ebN0Db - result.requiredEbN0Db).toBeCloseTo(result.linkMarginDb, 12);
    expect(result.closes).toBe(result.linkMarginDb >= 0);
    const rateAtMargin = 10 ** ((result.ebN0Db - result.requiredEbN0Db) / 10) * LINK.dataRateBps;
    expect(result.maxDataRateKbps).toBeCloseTo(rateAtMargin / 1000, 6);
  });

  it('loses margin as the range grows', () => {
    const near = linkBudget({ ...LINK, rangeKm: 100_000 });
    const far = linkBudget({ ...LINK, rangeKm: 500_000 });
    expect(near.linkMarginDb).toBeGreaterThan(far.linkMarginDb);
  });
});

describe('DOP/link packet', () => {
  it('round-trips frames through the Elias-Fano codec', () => {
    const frames = Array.from({ length: 40 }, (_, k) => ({
      gdop: 2 + k * 0.01,
      pdop: 1.5 + k * 0.01,
      ebN0Db: 8 - k * 0.05,
      maxKbps: 120 - k,
    }));
    const buffer = packNavLinkFrames(frames);
    for (const index of [0, 1, 7, 31, 39]) {
      const decoded = unpackNavLinkFrame(buffer, index);
      expect(Math.abs(decoded.gdop - frames[index].gdop)).toBeLessThanOrEqual(5e-4);
      expect(Math.abs(decoded.pdop - frames[index].pdop)).toBeLessThanOrEqual(5e-4);
      expect(Math.abs(decoded.ebN0Db - frames[index].ebN0Db)).toBeLessThanOrEqual(5e-3);
      expect(Math.abs(decoded.maxKbps - frames[index].maxKbps)).toBeLessThanOrEqual(5e-3);
    }
  });
});
