import { describe, expect, it } from 'vitest';
import {
  classicalDoppler,
  dopplerTone,
  eclipseFactor,
  initialPower,
  radialVelocityKmS,
  relativisticDoppler,
  stepPower,
} from '../doppler';
import { C_LIGHT_KM_S as C_KM_S, R_EARTH } from '../constants';

describe('Doppler shift', () => {
  it('inverts sign between approaching and receding', () => {
    const emit = 2200e6;
    const approach = relativisticDoppler(emit, -3);
    const recede = relativisticDoppler(emit, 3);
    expect(approach).toBeGreaterThan(emit);
    expect(recede).toBeLessThan(emit);
    expect(relativisticDoppler(emit, 0)).toBeCloseTo(emit, 6);
    expect(recede).toBeLessThan(approach);
  });

  it('agrees with the classical formula at low beta', () => {
    const emit = 1e9;
    const v = 0.5;
    expect(relativisticDoppler(emit, v)).toBeCloseTo(classicalDoppler(emit, v), 1);
  });

  it('matches the closed-form relativistic expression', () => {
    const beta = 4 / C_KM_S;
    expect(relativisticDoppler(100, 4)).toBeCloseTo(100 * Math.sqrt((1 - beta) / (1 + beta)), 12);
  });

  it('computes radial velocity from geometry', () => {
    const observer: [number, number, number] = [7000, 0, 0];
    const target: [number, number, number] = [7000, 1000, 0];
    expect(radialVelocityKmS(observer, target, [0, 5, 0])).toBeCloseTo(5, 6);
    expect(radialVelocityKmS(observer, target, [0, -5, 0])).toBeCloseTo(-5, 6);
  });

  it('maps the RF shift to an audible tone', () => {
    expect(dopplerTone(2200e6, 2200e6 + 400)).toBeGreaterThan(dopplerTone(2200e6, 2200e6));
  });
});

describe('Earth umbra / penumbra eclipse', () => {
  const sun: [number, number, number] = [1, 0, 0];

  it('is fully dark directly behind Earth', () => {
    const state = eclipseFactor([-7000, 0, 0], sun);
    expect(state.umbra).toBe(true);
    expect(state.factor).toBe(0);
  });

  it('is fully lit on the sunward side or outside the shadow cylinder', () => {
    expect(eclipseFactor([7000, 0, 0], sun).factor).toBe(1);
    expect(eclipseFactor([-7000, 9000, 0], sun).factor).toBe(1);
    expect(eclipseFactor([0, 7000, 0], sun).factor).toBe(1);
  });

  it('attenuates partially in the penumbra', () => {
    const state = eclipseFactor([-7000, R_EARTH + 8, 0], sun);
    expect(state.umbra).toBe(false);
    expect(state.penumbra).toBe(true);
    expect(state.factor).toBeGreaterThan(0);
    expect(state.factor).toBeLessThan(1);
  });
});

describe('battery and thermal response', () => {
  const sunlit = eclipseFactor([7000, 0, 0], [1, 0, 0]);
  const dark = eclipseFactor([-7000, 0, 0], [1, 0, 0]);

  it('charges in sunlight and drains in umbra', () => {
    let power = initialPower();
    const start = power.soc;
    for (let k = 0; k < 120; k++) power = stepPower(power, 60, dark);
    expect(power.soc).toBeLessThan(start);
    const drained = power.soc;
    for (let k = 0; k < 240; k++) power = stepPower(power, 60, sunlit);
    expect(power.soc).toBeGreaterThan(drained);
  });

  it('cools during eclipse', () => {
    let power = initialPower();
    for (let k = 0; k < 120; k++) power = stepPower(power, 60, dark);
    expect(power.tempC).toBeLessThan(initialPower().tempC);
    expect(power.solarW).toBe(0);
  });

  it('keeps state of charge physically bounded', () => {
    let power = initialPower();
    for (let k = 0; k < 2000; k++) power = stepPower(power, 60, dark);
    expect(power.soc).toBeGreaterThanOrEqual(0);
    for (let k = 0; k < 2000; k++) power = stepPower(power, 60, sunlit);
    expect(power.soc).toBeLessThanOrEqual(1);
  });
});
