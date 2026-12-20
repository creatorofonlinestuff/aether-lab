import { describe, expect, it } from 'vitest';
import { lyapunovFunction, simulateLyapunov, type AttitudeState } from '../lyapunov';

const inertia: [number, number, number] = [1000, 900, 700];
const initial: AttitudeState = {
  q: [Math.cos(0.30), Math.sin(0.30) * 0.6, Math.sin(0.30) * 0.8, 0],
  omega: [0.012, -0.008, 0.01],
};

describe('Lyapunov attitude control', () => {
  const samples = simulateLyapunov(initial, inertia, 0.0011, 4000, 1, 1.2, 3.5);

  it('starts with a positive Lyapunov function', () => {
    expect(lyapunovFunction(initial, inertia, 1.2)).toBeGreaterThan(0);
  });

  it('decreases the Lyapunov function monotonically (within numerics)', () => {
    let previous = samples[0].V;
    let violations = 0;
    for (const sample of samples) {
      if (sample.V > previous + 1e-9) violations++;
      previous = sample.V;
    }
    expect(violations).toBe(0);
  });

  it('converges the attitude error and body rates to zero', () => {
    const last = samples[samples.length - 1];
    expect(last.V).toBeLessThan(samples[0].V * 1e-6);
    expect(last.qError).toBeLessThan(0.02);
    expect(last.omegaNorm).toBeLessThan(0.001);
  });
});
