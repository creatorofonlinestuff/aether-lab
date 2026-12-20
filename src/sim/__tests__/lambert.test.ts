import { describe, expect, it } from 'vitest';
import { solveLambert, stumpffC, stumpffS } from '../lambert';
import { elementsAtTime, stateFromElements, stateToElements } from '../orbit';
import { norm, sub, type Vec3 } from '../vec';

const r1: Vec3 = [7000, 0, 0];
const r2: Vec3 = [0, 9000, 0];

describe('Stumpff functions', () => {
  it('are continuous through z = 0', () => {
    expect(stumpffC(0)).toBeCloseTo(0.5, 12);
    expect(stumpffS(0)).toBeCloseTo(1 / 6, 12);
    expect(stumpffC(1e-9)).toBeCloseTo(stumpffC(0), 8);
    expect(stumpffS(1e-9)).toBeCloseTo(stumpffS(0), 8);
  });

  it('match closed forms for elliptic and hyperbolic z', () => {
    expect(stumpffC(4)).toBeCloseTo((1 - Math.cos(2)) / 4, 12);
    expect(stumpffS(4)).toBeCloseTo((2 - Math.sin(2)) / 8, 12);
    const z = -4;
    const s = Math.sqrt(-z);
    expect(stumpffC(z)).toBeCloseTo((Math.cosh(s) - 1) / -z, 12);
    expect(stumpffS(z)).toBeCloseTo((Math.sinh(s) - s) / (s * s * s), 12);
  });
});

describe('universal-variable Lambert solver', () => {
  it('converges to intercept r2 after exactly dt', () => {
    const dt = 2400;
    const solution = solveLambert(r1, r2, dt);
    expect(solution).not.toBeNull();
    if (!solution) return;
    const elements = stateToElements(r1, solution.v1, 0);
    const arrival = stateFromElements(elementsAtTime(elements, dt));
    expect(norm(sub(arrival.r, r2))).toBeLessThan(1e-5);
    expect(solution.iterations).toBeLessThan(120);
  });

  it('returns distinct prograde and retrograde branches', () => {
    const dt = 2400;
    const pro = solveLambert(r1, r2, dt, 398600.4418, true);
    const retro = solveLambert(r1, r2, dt, 398600.4418, false);
    expect(pro).not.toBeNull();
    expect(retro).not.toBeNull();
    if (!pro || !retro) return;
    expect(pro.transferAngleRad).toBeCloseTo(Math.PI / 2, 6);
    expect(retro.transferAngleRad).toBeCloseTo((3 * Math.PI) / 2, 6);
    expect(norm(sub(pro.v1, retro.v1))).toBeGreaterThan(1);
  });

  it('rejects invalid inputs', () => {
    expect(solveLambert(r1, r2, 0)).toBeNull();
    expect(solveLambert(r1, [-7000, 0, 0], 2400)).toBeNull();
  });
});
