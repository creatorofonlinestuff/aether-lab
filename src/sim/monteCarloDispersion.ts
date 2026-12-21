/**
 * Burn-execution dispersion Monte Carlo.
 *
 * Each trajectory applies a nominal impulse with a magnitude error and a
 * two-axis pointing error, then propagates two-body motion. The arriving
 * positions form a 3D cloud; the 1-sigma / 3-sigma arrival ellipses are the
 * eigenvectors of the projected 2D covariance.
 *
 * The PRNG and arithmetic are deliberately 32-bit integer based so the Go
 * implementation in internal/dispersion reproduces the same samples exactly.
 */

export interface DispersionConfig {
  state0: [number, number, number, number, number, number]; // km, km/s
  mu: number;
  burnTimeS: number;
  durationS: number;
  samples?: number;
  dvSigmaKmS?: number;
  pointingSigmaRad?: number;
  nominalDv?: [number, number, number];
  referenceSpeedKmS?: number;
  seed?: number;
  dtS?: number;
}

export interface DispersionEllipse {
  semiMajorKm: number;
  semiMinorKm: number;
  angleRad: number;
  containedFraction: number;
}

export interface DispersionResult {
  samples: number;
  finalPositions: Float64Array;
  mean: [number, number, number];
  covariance: number[][];
  sigma1: DispersionEllipse;
  sigma3: DispersionEllipse;
}

/** 32-bit LCG shared bit-for-bit with the Go implementation. */
export class DispersionRandom {
  private state: number;

  constructor(seed: number) {
    this.state = seed >>> 0;
  }

  nextU32(): number {
    this.state = (Math.imul(this.state, 1664525) + 1013904223) >>> 0;
    return this.state;
  }

  next(): number {
    return this.nextU32() / 2 ** 32;
  }

  gaussian(): number {
    const u = Math.max(this.next(), 1e-12);
    const v = this.next();
    return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
  }
}

const rk4 = (r: number[], v: number[], h: number, mu: number): { r: number[]; v: number[] } => {
  const accel = (position: number[]): number[] => {
    const rr = Math.hypot(...position);
    const k = -mu / rr ** 3;
    return [position[0] * k, position[1] * k, position[2] * k];
  };
  const k1r = v;
  const k1v = accel(r);
  const k2r = v.map((value, i) => value + (h / 2) * k1v[i]);
  const k2v = accel(r.map((value, i) => value + (h / 2) * k1r[i]));
  const k3r = v.map((value, i) => value + (h / 2) * k2v[i]);
  const k3v = accel(r.map((value, i) => value + (h / 2) * k2r[i]));
  const k4r = v.map((value, i) => value + h * k3v[i]);
  const k4v = accel(r.map((value, i) => value + h * k3r[i]));
  return {
    r: r.map((value, i) => value + (h / 6) * (k1r[i] + 2 * k2r[i] + 2 * k3r[i] + k4r[i])),
    v: v.map((value, i) => value + (h / 6) * (k1v[i] + 2 * k2v[i] + 2 * k3v[i] + k4v[i])),
  };
};

const propagate = (r: number[], v: number[], steps: number, h: number, mu: number): { r: number[]; v: number[] } => {
  let position = r.slice();
  let velocity = v.slice();
  for (let step = 0; step < steps; step++) {
    const next = rk4(position, velocity, h, mu);
    position = next.r;
    velocity = next.v;
  }
  return { r: position, v: velocity };
};

const normalize = (v: number[]): number[] => {
  const n = Math.hypot(...v) || 1;
  return v.map((value) => value / n);
};

const cross = (a: number[], b: number[]): number[] => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];

/** 1-sigma / 3-sigma ellipse from a 2x2 covariance and the sample cloud. */
export function ellipseFromCovariance(
  covariance: number[][],
  projected: Float64Array,
  sigma: number,
): DispersionEllipse {
  const c11 = covariance[0][0];
  const c22 = covariance[1][1];
  const c12 = covariance[0][1];
  const mean = (c11 + c22) / 2;
  const radius = Math.hypot((c11 - c22) / 2, c12);
  const lambdaMajor = Math.max(mean + radius, 0);
  const lambdaMinor = Math.max(mean - radius, 0);
  const angleRad = 0.5 * Math.atan2(2 * c12, c11 - c22);
  // Count samples inside the k-sigma ellipse (Mahalanobis distance <= k).
  let inside = 0;
  const count = projected.length / 2;
  const cos = Math.cos(angleRad);
  const sin = Math.sin(angleRad);
  for (let k = 0; k < count; k++) {
    const dx = projected[2 * k];
    const dy = projected[2 * k + 1];
    const u = cos * dx + sin * dy;
    const v = -sin * dx + cos * dy;
    const distanceSq = (u * u) / Math.max(lambdaMajor, 1e-18) + (v * v) / Math.max(lambdaMinor, 1e-18);
    if (distanceSq <= sigma * sigma * (1 + 1e-12)) inside++;
  }
  return {
    semiMajorKm: sigma * Math.sqrt(lambdaMajor),
    semiMinorKm: sigma * Math.sqrt(lambdaMinor),
    angleRad,
    containedFraction: count === 0 ? 0 : inside / count,
  };
}

/** Run the dispersion Monte Carlo and return the arrival ellipses. */
export function runDispersion(config: DispersionConfig): DispersionResult {
  const samples = config.samples ?? 100;
  const dvSigma = config.dvSigmaKmS ?? 0.002;
  const pointingSigma = config.pointingSigmaRad ?? 0.002;
  const nominal: [number, number, number] = config.nominalDv ?? [0, 0.4, 0];
  const referenceSpeed = config.referenceSpeedKmS ?? (Math.hypot(...nominal) || 1);
  const seed = config.seed ?? 2026;
  const dt = config.dtS ?? 20;
  const totalSteps = Math.max(2, Math.ceil(config.durationS / dt));
  const h = config.durationS / totalSteps;
  const burnStep = Math.max(1, Math.min(totalSteps - 1, Math.round(config.burnTimeS / h)));
  const random = new DispersionRandom(seed);
  const state = config.state0;
  const direction = normalize(Math.hypot(...nominal) > 1e-12 ? nominal : state.slice(3, 6));
  const transverseA = normalize(cross(direction, [0, 0, 1]).some((value) => Math.abs(value) > 1e-9) ? cross(direction, [0, 0, 1]) : cross(direction, [0, 1, 0]));
  const transverseB = cross(direction, transverseA);
  const finalPositions = new Float64Array(samples * 3);
  const mean = [0, 0, 0];
  const second = Array.from({ length: 3 }, () => new Array<number>(3).fill(0));
  for (let sample = 0; sample < samples; sample++) {
    const dvMagnitude = dvSigma * random.gaussian();
    const pointingA = pointingSigma * random.gaussian();
    const pointingB = pointingSigma * random.gaussian();
    const burn = nominal.map(
      (value, i) =>
        value +
        dvMagnitude * direction[i] +
        referenceSpeed * (pointingA * transverseA[i] + pointingB * transverseB[i]),
    );
    const before = propagate(state.slice(0, 3), state.slice(3, 6), burnStep, h, config.mu);
    const velocity = before.v.map((value, i) => value + burn[i]);
    const after = propagate(before.r, velocity, totalSteps - burnStep, h, config.mu);
    for (let i = 0; i < 3; i++) {
      finalPositions[3 * sample + i] = after.r[i];
      mean[i] += after.r[i] / samples;
    }
  }
  for (let sample = 0; sample < samples; sample++) {
    for (let i = 0; i < 3; i++) {
      const di = finalPositions[3 * sample + i] - mean[i];
      for (let j = 0; j < 3; j++) second[i][j] += (di * (finalPositions[3 * sample + j] - mean[j])) / Math.max(1, samples - 1);
    }
  }
  // Project onto the plane perpendicular to the mean arrival velocity.
  const meanVelocity = propagate(state.slice(0, 3), state.slice(3, 6), totalSteps, h, config.mu).v;
  const normal = normalize(meanVelocity);
  const e1 = normalize(cross(normal, [0, 0, 1]).some((value) => Math.abs(value) > 1e-9) ? cross(normal, [0, 0, 1]) : cross(normal, [0, 1, 0]));
  const e2 = cross(normal, e1);
  const projected = new Float64Array(samples * 2);
  const covariance2 = [
    [0, 0],
    [0, 0],
  ];
  for (let sample = 0; sample < samples; sample++) {
    const d = [finalPositions[3 * sample] - mean[0], finalPositions[3 * sample + 1] - mean[1], finalPositions[3 * sample + 2] - mean[2]];
    const u = d[0] * e1[0] + d[1] * e1[1] + d[2] * e1[2];
    const v = d[0] * e2[0] + d[1] * e2[1] + d[2] * e2[2];
    projected[2 * sample] = u;
    projected[2 * sample + 1] = v;
    covariance2[0][0] += (u * u) / Math.max(1, samples - 1);
    covariance2[1][1] += (v * v) / Math.max(1, samples - 1);
    covariance2[0][1] += (u * v) / Math.max(1, samples - 1);
  }
  covariance2[1][0] = covariance2[0][1];
  return {
    samples,
    finalPositions,
    mean: mean as [number, number, number],
    covariance: second,
    sigma1: ellipseFromCovariance(covariance2, projected, 1),
    sigma3: ellipseFromCovariance(covariance2, projected, 3),
  };
}
