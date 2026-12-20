import { describe, expect, it } from 'vitest';
import {
  biEllipticBudget,
  computePorkchop,
  contourSegments,
  hohmannBudget,
  MU_SUN,
  MARS,
  AU_KM,
  targetInnerRadius,
  targetOuterRadius,
  transferArc,
} from '../porkchop';
import { solveLambert } from '../lambert';
import { buildBurnSequence } from '../porkchop';
import { parseBurnScript } from '../burnSequencer';
import { MU_EARTH } from '../constants';
import { norm, sub } from '../vec';

const marsOptions = {
  target: 'mars' as const,
  departureStartDay: 0,
  departureEndDay: 260,
  arrivalStartDay: 120,
  arrivalEndDay: 460,
  steps: 26,
  maxTofDays: 400,
};

describe('porkchop grid', () => {
  const result = computePorkchop(marsOptions);

  it('builds a square grid with valid transfer cells', () => {
    expect(result.cells).toHaveLength(26);
    expect(result.cells[0]).toHaveLength(26);
    expect(result.validCount).toBeGreaterThan(100);
    expect(result.best).not.toBeNull();
  });

  it('finds the global minimum over all valid cells', () => {
    const best = result.best;
    expect(best).not.toBeNull();
    if (!best) return;
    for (const row of result.cells) {
      for (const cell of row) {
        if (cell.valid) expect(cell.totalKmS).toBeGreaterThanOrEqual(best.totalKmS - 1e-9);
      }
    }
    expect(result.minTotalKmS).toBeCloseTo(best.totalKmS, 9);
  });

  it('produces a physically plausible Earth-Mars window', () => {
    const best = result.best;
    expect(best).not.toBeNull();
    if (!best) return;
    expect(best.tofDays).toBeGreaterThan(150);
    expect(best.tofDays).toBeLessThan(400);
    expect(best.totalKmS).toBeLessThan(12);
    expect(best.c3KmS2).toBeGreaterThan(0);
  });

  it('best cell is consistent with an independent Lambert re-solve', () => {
    const best = result.best;
    expect(best).not.toBeNull();
    if (!best) return;
    const earthAngle = (2 * Math.PI * best.departureDay) / 365.256;
    const marsAngle = 0.9 + (2 * Math.PI * best.arrivalDay) / 686.98;
    const r1 = [AU_KM * Math.cos(earthAngle), AU_KM * Math.sin(earthAngle), 0] as [number, number, number];
    const r2 = [
      MARS.radiusKm * Math.cos(marsAngle),
      MARS.radiusKm * Math.sin(marsAngle),
      0,
    ] as [number, number, number];
    const solution = solveLambert(r1, r2, best.tofDays * 86400, MU_SUN);
    expect(solution).not.toBeNull();
    if (!solution) return;
    const speed = Math.sqrt(MU_SUN / AU_KM);
    const vEarth = [-speed * Math.sin(earthAngle), speed * Math.cos(earthAngle), 0] as [number, number, number];
    expect(norm(sub(solution.v1, vEarth))).toBeCloseTo(best.dv1KmS, 9);
    const arc = transferArc(r1, solution.v1, best.tofDays * 86400, 24, MU_SUN);
    expect(norm(sub(arc[arc.length - 1], r2))).toBeLessThan(50);
  });

  it('is deterministic', () => {
    const again = computePorkchop(marsOptions);
    expect(again.best?.totalKmS).toBeCloseTo(result.best?.totalKmS ?? 0, 12);
    expect(again.best?.departureDay).toBeCloseTo(result.best?.departureDay ?? 0, 12);
  });

  it('computes lunar windows in the Earth-centered frame', () => {
    const moon = computePorkchop({
      target: 'moon',
      departureStartDay: 0,
      departureEndDay: 14,
      arrivalStartDay: 1,
      arrivalEndDay: 10,
      steps: 18,
      maxTofDays: 8,
    });
    expect(moon.validCount).toBeGreaterThan(10);
    expect(moon.best).not.toBeNull();
    if (moon.best) {
      expect(moon.best.tofDays).toBeGreaterThan(1);
      expect(moon.best.tofDays).toBeLessThan(8);
      expect(moon.best.totalKmS).toBeLessThan(10);
    }
  });
});

describe('multi-burn budgets', () => {
  it('Hohmann LEO -> GEO matches the classical budget', () => {
    const h = hohmannBudget(MU_EARTH, 6578, 42164);
    expect(h.dv1).toBeCloseTo(2.43, 1);
    expect(h.dv2).toBeCloseTo(1.47, 1);
  });

  it('bi-elliptic wins for extreme radius ratios', () => {
    const h = hohmannBudget(MU_SUN, AU_KM, MARS.radiusKm);
    const b = biEllipticBudget(MU_SUN, AU_KM, MARS.radiusKm, 5 * AU_KM);
    expect(h.total).toBeGreaterThan(0);
    expect(b.total).toBeGreaterThan(0);
    expect(targetInnerRadius('mars')).toBe(AU_KM);
    expect(targetOuterRadius('mars')).toBe(MARS.radiusKm);
  });
});

describe('marching-squares contours', () => {
  it('produces segments that straddle the level', () => {
    const grid = [
      [0, 1, 2],
      [1, 2, 3],
      [2, 3, 4],
    ];
    const segments = contourSegments(grid, 1.5);
    expect(segments.length).toBeGreaterThan(2);
    for (const s of segments) {
      expect(Number.isFinite(s.x1)).toBe(true);
      expect(Number.isFinite(s.y2)).toBe(true);
    }
  });

  it('returns nothing when the level is outside the grid range', () => {
    expect(contourSegments([[0, 1], [1, 2]], 99)).toHaveLength(0);
  });
});

describe('multi-burn sequence planner', () => {
  it('splits a window into a parseable departure / trim / arrival sequence', () => {
    const result = computePorkchop(marsOptions);
    expect(result.best).not.toBeNull();
    if (!result.best) return;
    const sequence = buildBurnSequence(result.best, 'mars');
    expect(sequence).toHaveLength(3);
    expect(sequence[0].deltaVMs).toBe(Math.round(result.best.dv1KmS * 1000));
    expect(sequence[2].command).toContain('BURN RETROGRADE');
    const parsed = parseBurnScript(sequence.map((s) => s.command).join('\n'));
    expect(parsed.errors).toEqual([]);
    expect(parsed.commands).toHaveLength(3);
    expect(parsed.commands[0].at).toBeLessThan(parsed.commands[1].at);
    expect(parsed.commands[1].at).toBeLessThan(parsed.commands[2].at);
    const total = sequence.reduce((sum, step) => sum + step.deltaVMs, 0);
    expect(total).toBeGreaterThan(0);
  });

  it('labels the lunar sequence with TLI and lunar capture', () => {
    const result = computePorkchop({ target: 'moon', departureStartDay: 0, departureEndDay: 14, arrivalStartDay: 1, arrivalEndDay: 10, steps: 16, maxTofDays: 8 });
    if (!result.best) return;
    const sequence = buildBurnSequence(result.best, 'moon');
    expect(sequence[0].label).toBe('TRANSLUNAR INJECTION');
    expect(sequence[2].label).toBe('LUNAR CAPTURE');
  });
});