import { describe, expect, it } from 'vitest';
import {
  DEFAULT_ENTRY,
  atmosphereDensity,
  computeEntryCorridor,
  simulateEntry,
  suttonGravesHeatFluxMW,
} from '../entry';

describe('Sutton-Graves heating', () => {
  it('scales with v³, √ρ and 1/√Rn', () => {
    const base = suttonGravesHeatFluxMW(1e-6, 8, 1);
    expect(suttonGravesHeatFluxMW(1e-6, 16, 1)).toBeCloseTo(base * 8, 6);
    expect(suttonGravesHeatFluxMW(4e-6, 8, 1)).toBeCloseTo(base * 2, 6);
    expect(suttonGravesHeatFluxMW(1e-6, 8, 4)).toBeCloseTo(base / 2, 6);
  });

  it('matches the closed form', () => {
    const rho = 3e-5;
    const v = 7.5;
    const rn = 0.5;
    const expected = (1.7415e-4 * Math.sqrt(rho / rn) * (v * 1000) ** 3) / 1e6;
    expect(suttonGravesHeatFluxMW(rho, v, rn)).toBeCloseTo(expected, 12);
  });
});

describe('exponential atmosphere', () => {
  it('is 1.225 kg/m³ at sea level and decays with altitude', () => {
    expect(atmosphereDensity(0)).toBeCloseTo(1.225, 9);
    expect(atmosphereDensity(50)).toBeLessThan(atmosphereDensity(10));
    expect(atmosphereDensity(120)).toBeLessThan(1e-5);
  });
});

describe('atmospheric entry solver', () => {
  const nominal = simulateEntry(DEFAULT_ENTRY);

  it('captures at the nominal corridor with bounded loads', () => {
    expect(nominal.outcome).toBe('CAPTURED');
    expect(nominal.peakG).toBeGreaterThan(1);
    expect(nominal.peakG).toBeLessThan(20);
    expect(nominal.peakHeatMW).toBeGreaterThan(1);
    expect(nominal.heatLoadMJ).toBeGreaterThan(0);
  });

  it('descends until capture with time-ordered samples', () => {
    expect(nominal.samples.length).toBeGreaterThan(10);
    for (let k = 1; k < nominal.samples.length; k++) {
      expect(nominal.samples[k].t).toBeGreaterThan(nominal.samples[k - 1].t);
    }
    expect(nominal.finalVelocityKmS).toBeLessThanOrEqual(1.6);
  });

  it('skips out on a too-shallow entry', () => {
    const shallow = simulateEntry({ ...DEFAULT_ENTRY, entryAngleDeg: -0.5, liftToDrag: 0.4 });
    expect(shallow.outcome).toBe('SKIPPED');
  });

  it('heats and loads more on a steeper entry', () => {
    const shallow = simulateEntry({ ...DEFAULT_ENTRY, entryAngleDeg: -4, liftToDrag: 0.1 });
    const steep = simulateEntry({ ...DEFAULT_ENTRY, entryAngleDeg: -8, liftToDrag: 0.1 });
    expect(steep.peakG).toBeGreaterThan(shallow.peakG);
    expect(steep.peakHeatMW).toBeGreaterThan(shallow.peakHeatMW);
  });

  it('bank-angle guidance modulates the bank and trims peak heat', () => {
    const guided = simulateEntry({ ...DEFAULT_ENTRY, guidance: 'heat', heatLimitMW: 2, bankAngleDeg: 60 });
    const manual = simulateEntry({ ...DEFAULT_ENTRY, guidance: 'manual', bankAngleDeg: 60 });
    expect(guided.outcome).toBe('CAPTURED');
    expect(guided.peakHeatMW).toBeLessThanOrEqual(manual.peakHeatMW + 1e-9);
    const banks = guided.samples.map((s) => s.bankDeg);
    expect(Math.max(...banks) - Math.min(...banks)).toBeGreaterThan(5);
  });

  it('maps a Chapman entry corridor', () => {
    const corridor = computeEntryCorridor(DEFAULT_ENTRY, 40);
    expect(corridor).not.toBeNull();
    if (corridor) {
      expect(corridor.shallowDeg).toBeGreaterThan(corridor.steepDeg);
      expect(corridor.shallowDeg).toBeLessThanOrEqual(-0.4);
      expect(corridor.steepDeg).toBeGreaterThanOrEqual(-14);
      expect(corridor.capturedCount).toBeGreaterThan(0);
    }
  });
});
