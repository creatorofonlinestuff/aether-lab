import { describe, expect, it } from 'vitest';
import { optimalControl, simulateBangBang, switchingCurve, switchingFunction, timeToGoOnCurve } from '../pontryagin';

describe("Pontryagin bang-bang control", () => {
  const cases: [number, number][] = [
    [10, 0],
    [0, 5],
    [-4, -2],
    [3, -6],
    [-2, 4],
  ];

  for (const [x1, x2] of cases) {
    it(`drives (${x1}, ${x2}) to the origin`, () => {
      const solution = simulateBangBang(x1, x2);
      expect(solution.finalError).toBeLessThan(1e-3);
      expect(solution.switches).toBeLessThanOrEqual(2);
      expect(solution.controls.every((u) => u === 1 || u === -1)).toBe(true);
    });
  }

  it('uses the switching parabola x1 = -½ x2 |x2|', () => {
    expect(switchingCurve(2)).toBeCloseTo(-2, 12);
    expect(switchingCurve(-2)).toBeCloseTo(2, 12);
    expect(switchingCurve(0)).toBe(0);
    expect(switchingFunction(switchingCurve(3), 3)).toBeCloseTo(0, 12);
  });

  it('is antisymmetric and picks opposite controls above/below the curve', () => {
    expect(optimalControl(-10, 0)).toBe(1);
    expect(optimalControl(10, 0)).toBe(-1);
    expect(timeToGoOnCurve(-4)).toBe(4);
  });

  it('is optimal in time for a rest-to-rest slew', () => {
    const solution = simulateBangBang(10, 0, 0.001);
    expect(solution.finalTime).toBeGreaterThan(6.2);
    expect(solution.finalTime).toBeLessThan(6.5);
  });
});
