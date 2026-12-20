import { MU_EARTH } from './constants';
import { norm, type Vec3 } from './vec';

export interface BodyState {
  r: Vec3;
  v: Vec3;
}

export type AccelFn = (r: Vec3) => Vec3;

export const twoBodyAccel: AccelFn = (r, mu = MU_EARTH): Vec3 => {
  const rr = norm(r);
  const k = -mu / (rr * rr * rr);
  return [r[0] * k, r[1] * k, r[2] * k];
};

export const specificEnergy = (state: BodyState, mu = MU_EARTH): number =>
  (norm(state.v) * norm(state.v)) / 2 - mu / norm(state.r);

/** 4th-order symplectic velocity Verlet step - bounded energy error, no spiral drift. */
export function verletStep(state: BodyState, dt: number, accel: AccelFn = twoBodyAccel): BodyState {
  const a0 = accel(state.r);
  const r1: Vec3 = [
    state.r[0] + state.v[0] * dt + 0.5 * a0[0] * dt * dt,
    state.r[1] + state.v[1] * dt + 0.5 * a0[1] * dt * dt,
    state.r[2] + state.v[2] * dt + 0.5 * a0[2] * dt * dt,
  ];
  const a1 = accel(r1);
  const v1: Vec3 = [
    state.v[0] + 0.5 * (a0[0] + a1[0]) * dt,
    state.v[1] + 0.5 * (a0[1] + a1[1]) * dt,
    state.v[2] + 0.5 * (a0[2] + a1[2]) * dt,
  ];
  return { r: r1, v: v1 };
}

/** Naive explicit Euler step - shown in the UI as the drift comparison baseline. */
export function eulerStep(state: BodyState, dt: number, accel: AccelFn = twoBodyAccel): BodyState {
  const a = accel(state.r);
  return {
    r: [state.r[0] + state.v[0] * dt, state.r[1] + state.v[1] * dt, state.r[2] + state.v[2] * dt],
    v: [state.v[0] + a[0] * dt, state.v[1] + a[1] * dt, state.v[2] + a[2] * dt],
  };
}

export type IntegratorKind = 'verlet' | 'euler';

/** Relative energy drift (ΔE / E₀) after `steps` integration steps. */
export function energyDrift(state: BodyState, steps: number, dt: number, kind: IntegratorKind): number {
  const e0 = specificEnergy(state);
  let current = state;
  const step = kind === 'verlet' ? verletStep : eulerStep;
  for (let s = 0; s < steps; s++) current = step(current, dt);
  return (specificEnergy(current) - e0) / Math.abs(e0);
}

// ------------------------- Dormand-Prince RK45 -------------------------

type Rhs = (t: number, y: number[]) => number[];

interface DpTableau {
  c: number[];
  a: number[][];
  b: number[];
  bErr: number[];
}

const DP: DpTableau = {
  c: [0, 1 / 5, 3 / 10, 4 / 5, 8 / 9, 1, 1],
  a: [
    [],
    [1 / 5],
    [3 / 40, 9 / 40],
    [44 / 45, -56 / 15, 32 / 9],
    [19372 / 6561, -25360 / 2187, 64448 / 6561, -212 / 729],
    [9017 / 3168, -355 / 33, 46732 / 5247, 49 / 176, -5103 / 18656],
    [35 / 384, 0, 500 / 1113, 125 / 192, -2187 / 6784, 11 / 84],
  ],
  b: [35 / 384, 0, 500 / 1113, 125 / 192, -2187 / 6784, 11 / 84, 0],
  bErr: [
    35 / 384 - 5179 / 57600,
    0,
    500 / 1113 - 7571 / 16695,
    125 / 192 - 393 / 640,
    -2187 / 6784 + 92097 / 339200,
    11 / 84 - 187 / 2100,
    -1 / 40,
  ],
};

export interface Rk45Step {
  y: number[];
  error: number;
  dtNext: number;
}

export function rk45Step(rhs: Rhs, y: number[], t: number, dt: number, tolerance = 1e-9): Rk45Step {
  const n = y.length;
  const k: number[][] = [];
  for (let stage = 0; stage < 7; stage++) {
    const yi = new Array<number>(n);
    for (let j = 0; j < n; j++) {
      let sum = 0;
      for (let s = 0; s < stage; s++) sum += DP.a[stage][s] * k[s][j];
      yi[j] = y[j] + dt * sum;
    }
    k.push(rhs(t + DP.c[stage] * dt, yi));
  }
  const y5 = new Array<number>(n).fill(0);
  const errVec = new Array<number>(n).fill(0);
  for (let j = 0; j < n; j++) {
    for (let s = 0; s < 7; s++) {
      y5[j] += DP.b[s] * k[s][j];
      errVec[j] += DP.bErr[s] * k[s][j];
    }
    y5[j] = y[j] + dt * y5[j];
  }
  let errSum = 0;
  for (let j = 0; j < n; j++) {
    const scale = tolerance * (1 + Math.abs(y[j]));
    errSum += ((dt * errVec[j]) / scale) ** 2;
  }
  const error = Math.sqrt(errSum / n);
  const factor = error === 0 ? 5 : Math.min(5, Math.max(0.2, 0.9 * error ** -0.2));
  return { y: y5, error, dtNext: dt * factor };
}

export interface IntegrationSample {
  t: number;
  y: number[];
}

export interface IntegrationOptions {
  tolerance?: number;
  maxStep?: number;
  minStep?: number;
  captureEvery?: number;
}

/** Adaptive Dormand-Prince integration from t0 to t1. */
export function integrateRk45(
  rhs: Rhs,
  y0: number[],
  t0: number,
  t1: number,
  options: IntegrationOptions = {},
): { samples: IntegrationSample[]; steps: number; rejected: number } {
  const tolerance = options.tolerance ?? 1e-9;
  const maxStep = options.maxStep ?? (t1 - t0) / 40;
  const minStep = options.minStep ?? 1e-12;
  const captureEvery = options.captureEvery ?? 1;
  const direction = Math.sign(t1 - t0) || 1;
  let t = t0;
  let y = y0.slice();
  let dt = Math.min(Math.abs(maxStep), Math.abs(t1 - t0)) * direction;
  const samples: IntegrationSample[] = [{ t, y }];
  let steps = 0;
  let rejected = 0;
  let accepted = 0;
  while ((t1 - t) * direction > 1e-14 && steps < 500000) {
    if ((t + dt - t1) * direction > 0) dt = t1 - t;
    const attempt = rk45Step(rhs, y, t, dt, tolerance);
    steps++;
    if (attempt.error > 1 && Math.abs(dt) > minStep) {
      rejected++;
      dt = attempt.dtNext;
      continue;
    }
    t += dt;
    y = attempt.y;
    accepted++;
    if (accepted % captureEvery === 0 || (t1 - t) * direction <= 1e-14) samples.push({ t, y });
    dt = attempt.dtNext;
    if ((t1 - t) * direction < Math.abs(dt)) dt = t1 - t;
  }
  return { samples, steps, rejected };
}

// ------------------------- CR3BP Earth-Moon -------------------------

export const EARTH_MOON_MU = 0.0121505856;
export const EARTH_MOON_DISTANCE_KM = 384400;
export const EARTH_MOON_TIME_UNIT_S = 375190;

export function cr3bpDerivative(mu = EARTH_MOON_MU): Rhs {
  return (_t, y) => {
    const [x, yy, z, vx, vy, vz] = y;
    const r1 = Math.hypot(x + mu, yy, z);
    const r2 = Math.hypot(x - 1 + mu, yy, z);
    const r1c = Math.max(r1 * r1 * r1, 1e-12);
    const r2c = Math.max(r2 * r2 * r2, 1e-12);
    return [
      vx,
      vy,
      vz,
      2 * vy + x - ((1 - mu) * (x + mu)) / r1c - (mu * (x - 1 + mu)) / r2c,
      -2 * vx + yy - ((1 - mu) * yy) / r1c - (mu * yy) / r2c,
      -((1 - mu) * z) / r1c - (mu * z) / r2c,
    ];
  };
}

/** Jacobi constant C = 2Ω - v², conserved by the CR3BP. */
export function jacobiConstant(y: number[], mu = EARTH_MOON_MU): number {
  const [x, yy, z, vx, vy, vz] = y;
  const r1 = Math.hypot(x + mu, yy, z);
  const r2 = Math.hypot(x - 1 + mu, yy, z);
  const omega = (x * x + yy * yy) / 2 + (1 - mu) / Math.max(r1, 1e-9) + mu / Math.max(r2, 1e-9);
  const v2 = vx * vx + vy * vy + vz * vz;
  return 2 * omega - v2;
}

/** Initial state at LEO radius on the Earth-Moon line, aimed at the Moon. */
export function cr3bpInitialState(leoRadiusKm: number, vyInertialKmS: number, mu = EARTH_MOON_MU): number[] {
  const r0 = leoRadiusKm / EARTH_MOON_DISTANCE_KM;
  const vUnit = EARTH_MOON_DISTANCE_KM / EARTH_MOON_TIME_UNIT_S;
  const x = -mu + r0;
  const vy = vyInertialKmS / vUnit - x;
  return [x, 0, 0, 0, vy, 0];
}
