/**
 * Multi-spacecraft formation GNC around eccentric / NRHO references.
 *
 * Relative motion uses the Tschauner-Hempel (TH) equations, linearized in the
 * LVLH frame (x radial, y along-track, z cross-track) with true anomaly as the
 * independent variable. The STM is integrated with the DOP853 core, then a
 * discrete algebraic Riccati equation (DARE) yields the LQR station-keeping
 * gain. A quadratic keep-out ellipsoid supplies collision avoidance.
 *
 * State convention: [x, y, z, x', y', z'] in km and km/rad, primes are
 * derivatives with respect to true anomaly theta.
 */

import { integrateDop853 } from './dop853';
import { solveLinearSystem } from './linalg';

export interface FormationReference {
  mu: number; // km^3/s^2
  a: number; // semi-major axis, km
  e: number; // eccentricity
}

export type FormationState = [number, number, number, number, number, number];

const clampEccentricity = (e: number): number => Math.min(0.95, Math.max(0, e));

/** TH equations in true anomaly: x'' = f(theta, x). */
export function thRhs(eccentricity: number): (theta: number, y: number[]) => number[] {
  const e = clampEccentricity(eccentricity);
  return (theta, y) => {
    const r = 1 + e * Math.cos(theta);
    // n^2 / theta_dot^2 = (1 - e^2)^3 / (1 + e cos theta)^4.
    const k = (1 - e * e) ** 3 / r ** 4;
    const l = (-2 * e * Math.sin(theta)) / r; // theta_ddot / theta_dot^2
    const [x, yy, z, xp, yp, zp] = y;
    return [
      xp,
      yp,
      zp,
      2 * yp + (1 + 2 * k) * x - l * (xp - yy),
      -2 * xp + (1 - k) * yy - l * (yp + x),
      -l * zp - k * z,
    ];
  };
}

/** Jacobian of the TH equations with respect to the state. */
export function thJacobian(eccentricity: number, theta: number): number[][] {
  const e = clampEccentricity(eccentricity);
  const r = 1 + e * Math.cos(theta);
  const k = (1 - e * e) ** 3 / r ** 4;
  const l = (-2 * e * Math.sin(theta)) / r;
  return [
    [0, 0, 0, 1, 0, 0],
    [0, 0, 0, 0, 1, 0],
    [0, 0, 0, 0, 0, 1],
    [1 + 2 * k, l, 0, -l, 2, 0],
    [-l, 1 - k, 0, -2, -l, 0],
    [0, 0, -k, 0, 0, -l],
  ];
}

const matMul = (A: number[][], B: number[][]): number[][] => {
  const out = A.map(() => B[0].map(() => 0));
  for (let i = 0; i < A.length; i++)
    for (let k = 0; k < B.length; k++) {
      const a = A[i][k];
      if (a === 0) continue;
      for (let j = 0; j < B[0].length; j++) out[i][j] += a * B[k][j];
    }
  return out;
};

/**
 * Variational TH system: 6 state + 36 STM + 18 control influence G,
 * where G' = A G + B(theta) and B = [0; I] / theta_dot^2.
 */
function thVariationalRhs(mu: number, a: number, e: number): (theta: number, y: number[]) => number[] {
  const ec = clampEccentricity(e);
  const p = a * (1 - ec * ec);
  return (theta, y) => {
    const r = a * (1 + ec * Math.cos(theta));
    const thetaDotSq = (mu * p) / (r * r * r * r);
    const A = thJacobian(ec, theta);
    const out = thRhs(ec)(theta, y.slice(0, 6));
    // STM
    for (let i = 0; i < 6; i++)
      for (let j = 0; j < 6; j++) {
        let sum = 0;
        for (let k = 0; k < 6; k++) sum += A[i][k] * y[6 + k * 6 + j];
        out.push(sum);
      }
    // Control influence G (6 x 3)
    for (let i = 0; i < 6; i++)
      for (let j = 0; j < 3; j++) {
        let sum = i < 3 ? 0 : i - 3 === j ? 1 / thetaDotSq : 0;
        for (let k = 0; k < 6; k++) sum += A[i][k] * y[42 + k * 3 + j];
        out.push(sum);
      }
    return out;
  };
}

export interface ThPropagation {
  state: number[];
  stm: number[][];
  controlInfluence: number[][];
  samples: { theta: number; state: number[] }[];
  steps: number;
}

/** Propagate the TH state, STM and control influence over [theta0, theta1]. */
export function propagateTh(
  reference: FormationReference,
  state0: number[],
  theta0: number,
  theta1: number,
  options: { tolerance?: number; maxStep?: number; captureEvery?: number } = {},
): ThPropagation {
  const y0 = state0.slice(0, 6);
  for (let i = 0; i < 36; i++) y0.push(0);
  for (let i = 0; i < 6; i++) for (let j = 0; j < 6; j++) y0[6 + i * 6 + j] = i === j ? 1 : 0;
  for (let i = 0; i < 18; i++) y0.push(0);
  const result = integrateDop853(thVariationalRhs(reference.mu, reference.a, reference.e), y0, theta0, theta1, {
    tolerance: options.tolerance ?? 1e-11,
    maxStep: options.maxStep ?? Math.abs(theta1 - theta0) / 12,
    captureEvery: options.captureEvery ?? 1,
  });
  const last = result.samples[result.samples.length - 1].y;
  return {
    state: last.slice(0, 6),
    stm: Array.from({ length: 6 }, (_, i) => Array.from({ length: 6 }, (_, j) => last[6 + i * 6 + j])),
    controlInfluence: Array.from({ length: 6 }, (_, i) => Array.from({ length: 3 }, (_, j) => last[42 + i * 3 + j])),
    samples: result.samples.map((sample) => ({ theta: sample.t, state: sample.y.slice(0, 6) })),
    steps: result.steps,
  };
}

/** TH state transition matrix over a true-anomaly arc. */
export function thStm(reference: FormationReference, theta0: number, theta1: number): number[][] {
  return propagateTh(reference, [0, 0, 0, 0, 0, 0], theta0, theta1, { captureEvery: 1 }).stm;
}

export interface ThDiscrete {
  A: number[][];
  B: number[][];
}

/** Exact zero-order-hold discretization of the TH dynamics over dTheta. */
export function thDiscrete(reference: FormationReference, theta: number, dTheta: number): ThDiscrete {
  const propagation = propagateTh(reference, [0, 0, 0, 0, 0, 0], theta, theta + dTheta, { captureEvery: 1 });
  return { A: propagation.stm, B: propagation.controlInfluence };
}

export interface DareSolution {
  P: number[][];
  iterations: number;
  residual: number;
}

/** Solve the DARE by Riccati value iteration with an optional warm start. */
export function solveDare(
  A: number[][],
  B: number[][],
  Q: number[][],
  R: number[][],
  options: { initialP?: number[][]; maxIterations?: number; tolerance?: number } = {},
): DareSolution {
  const n = A.length;
  let P = options.initialP?.map((row) => row.slice()) ?? Q.map((row) => row.slice());
  const maxIterations = options.maxIterations ?? 2000;
  const tolerance = options.tolerance ?? 1e-12;
  let residual = Infinity;
  let iterations = 0;
  for (; iterations < maxIterations; iterations++) {
    const BtP = matMul(transposeOf(B), P);
    const S = addMatrices(R, matMul(BtP, B));
    const Sinv = invertSmall(S);
    if (!Sinv) break;
    const K = matMul(Sinv, matMul(BtP, A));
    const Acl = A.map((row, i) => row.map((value, j) => value - B[i].reduce((sum, b, k) => sum + b * K[k][j], 0)));
    // P_next = A^T P (A - B K) + Q, not Acl^T P Acl.
    const next = addMatrices(matMul(transposeOf(A), matMul(P, Acl)), Q);
    residual = 0;
    for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) residual = Math.max(residual, Math.abs(next[i][j] - P[i][j]));
    P = next;
    if (residual < tolerance) break;
  }
  return { P, iterations, residual };
}

const transposeOf = (A: number[][]): number[][] => A[0].map((_, j) => A.map((row) => row[j]));
const addMatrices = (A: number[][], B: number[][]): number[][] => A.map((row, i) => row.map((value, j) => value + B[i][j]));

function invertSmall(A: number[][]): number[][] | null {
  const n = A.length;
  const columns: number[][] = [];
  for (let col = 0; col < n; col++) {
    const solution = solveLinearSystem(A, Array.from({ length: n }, (_, row) => (row === col ? 1 : 0)));
    if (!solution) return null;
    columns.push(solution);
  }
  return Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => columns[j][i]));
}

export interface LqrGain {
  K: number[][];
  P: number[][];
  iterations: number;
  residual: number;
}

/** Discrete LQR gain K = (R + B^T P B)^-1 B^T P A. */
export function lqrGain(A: number[][], B: number[][], Q: number[][], R: number[][], initialP?: number[][]): LqrGain {
  const dare = solveDare(A, B, Q, R, { initialP });
  const BtP = matMul(transposeOf(B), dare.P);
  const S = addMatrices(R, matMul(BtP, B));
  const Sinv = invertSmall(S);
  if (!Sinv) throw new Error('formation: singular LQR control matrix');
  return { K: matMul(Sinv, matMul(BtP, A)), P: dare.P, iterations: dare.iterations, residual: dare.residual };
}

export interface KeepOutEllipsoid {
  center: [number, number, number];
  axes: [number, number, number];
}

/** Quadratic keep-out margin: positive outside, negative inside. */
export function keepOutMargin(position: number[], ellipsoid: KeepOutEllipsoid): number {
  const d = [position[0] - ellipsoid.center[0], position[1] - ellipsoid.center[1], position[2] - ellipsoid.center[2]];
  const quadratic = (d[0] / ellipsoid.axes[0]) ** 2 + (d[1] / ellipsoid.axes[1]) ** 2 + (d[2] / ellipsoid.axes[2]) ** 2;
  return quadratic - 1;
}

/** Nearest point outside the ellipsoid (with a buffer) along the center-target ray. */
export function projectTargetOutsideEllipsoid(
  target: [number, number, number],
  ellipsoid: KeepOutEllipsoid,
  buffer = 1.1,
): [number, number, number] {
  if (keepOutMargin(target, ellipsoid) >= 0) return target;
  const direction = [target[0] - ellipsoid.center[0], target[1] - ellipsoid.center[1], target[2] - ellipsoid.center[2]];
  if (Math.hypot(...direction) < 1e-9) direction[0] = 1;
  const scaled = Math.hypot(direction[0] / ellipsoid.axes[0], direction[1] / ellipsoid.axes[1], direction[2] / ellipsoid.axes[2]) || 1;
  const radius = buffer / scaled;
  const unit = direction.map((value) => value / Math.hypot(...direction));
  return [
    ellipsoid.center[0] + unit[0] * radius,
    ellipsoid.center[1] + unit[1] * radius,
    ellipsoid.center[2] + unit[2] * radius,
  ];
}

export function keepOutGradient(position: number[], ellipsoid: KeepOutEllipsoid): number[] {
  const d = [position[0] - ellipsoid.center[0], position[1] - ellipsoid.center[1], position[2] - ellipsoid.center[2]];
  return [
    (2 * d[0]) / ellipsoid.axes[0] ** 2,
    (2 * d[1]) / ellipsoid.axes[1] ** 2,
    (2 * d[2]) / ellipsoid.axes[2] ** 2,
  ];
}

export interface FormationSample {
  theta: number;
  timeS: number;
  state: FormationState;
  control: [number, number, number];
  rangeKm: number;
  keepOutMargin: number;
}

export interface FormationSimulationOptions {
  reference: FormationReference;
  initialState: FormationState;
  target?: [number, number, number];
  orbits?: number;
  stepsPerOrbit?: number;
  keepOut?: KeepOutEllipsoid;
  qPosition?: number;
  qVelocity?: number;
  rControl?: number;
}

export interface FormationResult {
  samples: FormationSample[];
  finalRangeKm: number;
  initialRangeKm: number;
  controlEffortMs: number;
  minKeepOutMargin: number;
  dareResidual: number;
  converged: boolean;
}

/** Closed-loop LQR formation-keeping simulation with optional keep-out avoidance. */
export function simulateFormationLqr(options: FormationSimulationOptions): FormationResult {
  const { reference } = options;
  const target = options.target ?? [0, 0, 0];
  const orbits = options.orbits ?? 1;
  const stepsPerOrbit = options.stepsPerOrbit ?? 48;
  const totalSteps = Math.max(4, Math.round(stepsPerOrbit * orbits));
  const dTheta = (2 * Math.PI * orbits) / totalSteps;
  const qPosition = options.qPosition ?? 1;
  const qVelocity = options.qVelocity ?? 1;
  const rControl = options.rControl ?? 1e-6;
  const Q = Array.from({ length: 6 }, (_, i) =>
    Array.from({ length: 6 }, (_, j) => (i === j ? (i < 3 ? qPosition : qVelocity) : 0)),
  );
  const R = Array.from({ length: 3 }, (_, i) => Array.from({ length: 3 }, (_, j) => (i === j ? rControl : 0)));
  let state = options.initialState.slice() as FormationState;
  let P: number[][] | undefined;
  const samples: FormationSample[] = [];
  let controlEffort = 0;
  let minMargin = Infinity;
  let dareResidual = 0;
  let timeS = 0;
  const p = reference.a * (1 - reference.e * reference.e);
  const h = Math.sqrt(reference.mu * p);
  const initialRange = Math.hypot(state[0], state[1], state[2]);
  for (let step = 0; step < totalSteps; step++) {
    const theta = step * dTheta;
    const r = reference.a * (1 + reference.e * Math.cos(theta));
    const thetaDotSq = (reference.mu * p) / r ** 4;
    const { A, B } = thDiscrete(reference, theta, dTheta);
    const gain = lqrGain(A, B, Q, R, P);
    P = gain.P;
    dareResidual = Math.max(dareResidual, gain.residual);
    // Keep-out guidance: if the aim point is inside the ellipsoid, steer to
    // its nearest safe surface point instead of through the protected volume.
    const aim: [number, number, number] = options.keepOut
      ? projectTargetOutsideEllipsoid(target, options.keepOut, 1.15)
      : target;
    const error = state.map((value, i) => value - (i < 3 ? aim[i] : 0));
    let control = gain.K.map((row) => -row.reduce((sum, value, j) => sum + value * error[j], 0)) as [number, number, number];
    if (options.keepOut) {
      const margin = keepOutMargin(state, options.keepOut);
      minMargin = Math.min(minMargin, margin);
      if (margin < 0.6) {
        const gradient = keepOutGradient(state, options.keepOut);
        const magnitude = Math.hypot(...gradient) || 1;
        const urgency = Math.min(1, (0.6 - margin) / 0.6);
        const strength = Math.min(1e-3, 2e-8 / Math.max(0.02, -margin) ** 2);
        for (let i = 0; i < 3; i++) control[i] += (gradient[i] / magnitude) * strength * urgency;
      }
    } else {
      minMargin = Math.min(minMargin, keepOutMargin(state, { center: [0, 0, 0], axes: [1e9, 1e9, 1e9] }));
    }
    const accelerationMag = Math.hypot(...control) * thetaDotSq;
    controlEffort += accelerationMag * ((r * r) / h) * dTheta;
    samples.push({
      theta,
      timeS,
      state: state.slice() as FormationState,
      control,
      rangeKm: Math.hypot(state[0] - target[0], state[1] - target[1], state[2] - target[2]),
      keepOutMargin: options.keepOut ? keepOutMargin(state, options.keepOut) : Infinity,
    });
    state = A.map((row, i) => row.reduce((sum, value, j) => sum + value * state[j], 0) + B[i].reduce((sum, value, j) => sum + value * control[j], 0)) as FormationState;
    timeS += ((r * r) / h) * dTheta;
  }
  const finalRange = Math.hypot(state[0] - target[0], state[1] - target[1], state[2] - target[2]);
  return {
    samples,
    finalRangeKm: finalRange,
    initialRangeKm: initialRange,
    controlEffortMs: controlEffort * 1000,
    minKeepOutMargin: minMargin,
    dareResidual,
    // With a keep-out volume the range cannot close below the protected
    // surface, so the convergence floor is the ellipsoid size.
    converged: finalRange < Math.max(initialRange * 0.35, options.keepOut ? Math.max(...options.keepOut.axes) * 2 : 0),
  };
}
