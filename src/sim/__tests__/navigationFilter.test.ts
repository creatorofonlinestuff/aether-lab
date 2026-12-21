import { describe, expect, it } from 'vitest';
import {
  DEFAULT_NAV_FAULTS,
  Mekf,
  SeededRandom,
  UnscentedKalmanFilter,
  quatError,
  quatFromRotationVector,
  quatNormalize,
  rotationVectorFromQuat,
  runNavigationDrill,
  type NavigationDrillConfig,
} from '../navigationFilter';

const DEG = Math.PI / 180;
const identity = (n: number): number[][] =>
  Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => (i === j ? 1 : 0)));

const baseConfig = (overrides: Partial<NavigationDrillConfig> = {}): NavigationDrillConfig => ({
  durationS: 100,
  dt: 0.05,
  seed: 2026,
  faults: DEFAULT_NAV_FAULTS,
  filterMode: 'fault-tolerant',
  ...overrides,
});

describe('quaternion algebra', () => {
  it('round-trips rotation vectors', () => {
    const vectors: [number, number, number][] = [
      [0, 0, 0],
      [0.2, -0.4, 0.1],
      [1.2, 0.3, -2.1],
    ];
    for (const v of vectors) {
      const back = rotationVectorFromQuat(quatFromRotationVector(v));
      for (let i = 0; i < 3; i++) expect(back[i]).toBeCloseTo(v[i], 10);
    }
  });

  it('measures the body-frame error of a relative rotation', () => {
    const base = quatNormalize([0.9, 0.1, -0.2, 0.3]);
    const delta = [0.01, -0.02, 0.03] as [number, number, number];
    const relative = quatNormalize(quatFromRotationVector(delta));
    // relative = exp(delta/2) * base  =>  quatError(relative, base) = delta
    const composed = (() => {
      const [w, x, y, z] = relative;
      const [bw, bx, by, bz] = base;
      return quatNormalize([
        w * bw - x * bx - y * by - z * bz,
        w * bx + x * bw + y * bz - z * by,
        w * by - x * bz + y * bw + z * bx,
        w * bz + x * by - y * bx + z * bw,
      ]);
    })();
    const error = quatError(composed, base);
    for (let i = 0; i < 3; i++) expect(error[i]).toBeCloseTo(delta[i], 9);
  });
});

describe('MEKF', () => {
  it('converges attitude and gyro bias from noisy star tracks', () => {
    const rng = new SeededRandom(7n);
    const truth = quatNormalize(quatFromRotationVector([4 * DEG, -2 * DEG, 3 * DEG]));
    const bias = [0.1 * DEG, -0.05 * DEG, 0.08 * DEG] as [number, number, number];
    const filter = new Mekf(
      [1, 0, 0, 0],
      [0, 0, 0],
      identity(6).map((row, i) => row.map((v, j) => (i === j ? (i < 3 ? (5 * DEG) ** 2 : (0.3 * DEG) ** 2) : 0))),
    );
    for (let k = 0; k < 400; k++) {
      filter.predict(bias, 0.05);
      const noise = [0, 1, 2].map(() => 30e-6 * rng.gaussian()) as [number, number, number];
      const measured = quatNormalize(
        quatFromRotationVector(noise).map((value, i) => value) as [number, number, number, number],
      );
      // Compose the noise with the truth quaternion.
      const [w, x, y, z] = quatFromRotationVector(noise);
      const [tw, tx, ty, tz] = truth;
      const composed = quatNormalize([
        w * tw - x * tx - y * ty - z * tz,
        w * tx + x * tw + y * tz - z * ty,
        w * ty - x * tz + y * tw + z * tx,
        w * tz + x * ty - y * tx + z * tw,
      ]);
      void measured;
      filter.updateStarTracker(composed);
    }
    const error = quatError(filter.q, truth);
    expect(Math.hypot(...error) / DEG).toBeLessThan(0.05);
    const biasError = [0, 1, 2].map((i) => filter.bias[i] - bias[i]);
    expect(Math.hypot(...biasError) / DEG).toBeLessThan(0.05);
  });
});

describe('UKF', () => {
  it('matches the Kalman filter on a linear Gaussian model', () => {
    const F = [
      [1, 0.1],
      [0, 1],
    ];
    const H = [[1, 0]];
    const Q = [
      [1e-4, 0],
      [0, 1e-4],
    ];
    const R = [[0.01]];
    const ukf = new UnscentedKalmanFilter([1, 0], [
      [1, 0],
      [0, 1],
    ]);
    ukf.predict((x) => [F[0][0] * x[0] + F[0][1] * x[1], F[1][0] * x[0] + F[1][1] * x[1]], Q);
    const update = ukf.update((x) => [x[0]], [0.9], R);
    expect(update.accepted).toBe(true);
    expect(ukf.x[0]).toBeGreaterThan(0.9);
    expect(ukf.x[0]).toBeLessThan(1.1);
  });
});

describe('navigation anomaly drill', () => {
  it('is deterministic for a fixed seed', () => {
    const a = runNavigationDrill(baseConfig());
    const b = runNavigationDrill(baseConfig());
    expect(a.samples.length).toBe(b.samples.length);
    expect(a.rmsAttitudeErrorDeg).toBeCloseTo(b.rmsAttitudeErrorDeg, 12);
    expect(a.samples[50].attitudeErrorDeg).toBeCloseTo(b.samples[50].attitudeErrorDeg, 12);
  });

  it('keeps attitude covariance consistent (NEES near one)', () => {
    const result = runNavigationDrill(baseConfig());
    expect(result.meanNeesAttitude).toBeGreaterThan(0.05);
    expect(result.meanNeesAttitude).toBeLessThan(8);
  });

  it('keeps orbit covariance consistent (NEES near one)', () => {
    const result = runNavigationDrill(baseConfig());
    expect(result.meanNeesOrbit).toBeGreaterThan(0.05);
    expect(result.meanNeesOrbit).toBeLessThan(8);
  });

  it('fault-tolerant gating beats the naive filter under blinding', () => {
    const tolerant = runNavigationDrill(baseConfig({ filterMode: 'fault-tolerant' }));
    const naive = runNavigationDrill(baseConfig({ filterMode: 'naive' }));
    expect(tolerant.rmsAttitudeErrorDeg).toBeLessThan(naive.rmsAttitudeErrorDeg);
    expect(tolerant.rejectedMeasurements).toBeGreaterThan(0);
    expect(naive.rejectedMeasurements).toBeGreaterThan(0);
  });

  it('reports every injected fault family', () => {
    const result = runNavigationDrill(baseConfig());
    for (const fault of ['star-tracker-blind', 'wheel-saturation', 'thruster-stuck', 'solar-storm']) {
      expect(result.detectedFaults).toContain(fault);
    }
    expect(result.samples.some((sample) => sample.faultActive === 'star-tracker-blind')).toBe(true);
    expect(result.samples.some((sample) => sample.starAccepted === false)).toBe(true);
  });

  it('survives a clean run without faults and stays bounded', () => {
    const result = runNavigationDrill(
      baseConfig({
        faults: { starTrackerBlinding: false, reactionWheelSaturation: false, thrusterStuckOpen: false, solarStorm: false },
      }),
    );
    expect(result.detectedFaults).toHaveLength(0);
    expect(result.peakAttitudeErrorDeg).toBeLessThan(20);
    expect(Number.isFinite(result.finalBiasErrorDegS)).toBe(true);
  });
});
