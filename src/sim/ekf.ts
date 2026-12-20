import { twoBodyAccel } from './integrators';
import { dot, norm, sub, type Vec3 } from './vec';

export type Mat = number[][];

const zeros = (rows: number, cols: number): Mat =>
  Array.from({ length: rows }, () => new Array<number>(cols).fill(0));

const identity = (n: number): Mat => zeros(n, n).map((row, i) => row.map((_, j) => (i === j ? 1 : 0)));

const matMul = (A: Mat, B: Mat): Mat => {
  const n = A.length;
  const m = B[0].length;
  const p = B.length;
  const out = zeros(n, m);
  for (let i = 0; i < n; i++)
    for (let k = 0; k < p; k++)
      if (A[i][k] !== 0)
        for (let j = 0; j < m; j++) out[i][j] += A[i][k] * B[k][j];
  return out;
};

const transpose = (A: Mat): Mat => A[0].map((_, j) => A.map((row) => row[j]));

const add = (A: Mat, B: Mat): Mat => A.map((row, i) => row.map((v, j) => v + B[i][j]));

/** Gauss-Jordan inverse with partial pivoting. */
export function invert(A: Mat): Mat | null {
  const n = A.length;
  const M = A.map((row, i) => [...row, ...identity(n)[i]]);
  for (let col = 0; col < n; col++) {
    let pivot = col;
    for (let row = col + 1; row < n; row++) if (Math.abs(M[row][col]) > Math.abs(M[pivot][col])) pivot = row;
    if (Math.abs(M[pivot][col]) < 1e-12) return null;
    [M[col], M[pivot]] = [M[pivot], M[col]];
    const p = M[col][col];
    for (let j = 0; j < 2 * n; j++) M[col][j] /= p;
    for (let row = 0; row < n; row++) {
      if (row === col) continue;
      const factor = M[row][col];
      if (factor === 0) continue;
      for (let j = 0; j < 2 * n; j++) M[row][j] -= factor * M[col][j];
    }
  }
  return M.map((row) => row.slice(n));
}

const stateDerivative = (x: number[]): number[] => {
  const a = twoBodyAccel([x[0], x[1], x[2]] as Vec3);
  return [x[3], x[4], x[5], a[0], a[1], a[2]];
};

const rk4 = (f: (x: number[]) => number[], x: number[], dt: number, steps = 1): number[] => {
  let state = x.slice();
  const h = dt / steps;
  for (let s = 0; s < steps; s++) {
    const k1 = f(state);
    const k2 = f(state.map((v, i) => v + (h / 2) * k1[i]));
    const k3 = f(state.map((v, i) => v + (h / 2) * k2[i]));
    const k4 = f(state.map((v, i) => v + h * k3[i]));
    state = state.map((v, i) => v + (h / 6) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]));
  }
  return state;
};

const numericJacobian = (f: (x: number[]) => number[], x: number[], eps = 1e-4): Mat => {
  const base = f(x);
  const J = zeros(base.length, x.length);
  for (let j = 0; j < x.length; j++) {
    const xp = x.slice();
    xp[j] += eps;
    const fp = f(xp);
    for (let i = 0; i < base.length; i++) J[i][j] = (fp[i] - base[i]) / eps;
  }
  return J;
};

export interface EkfOptions {
  processPosKm?: number;
  processVelKmS?: number;
  sigmaRangeKm?: number;
  sigmaRangeRateKmS?: number;
}

export interface EkfUpdate {
  innovation: [number, number];
  positionSigmaKm: number;
}

/** 6-state Extended Kalman Filter for orbit determination from range + range-rate. */
export class OrbitEkf {
  x: number[];
  P: Mat;
  options: Required<EkfOptions>;

  constructor(x0: number[], P0?: Mat, options: EkfOptions = {}) {
    this.x = x0.slice();
    this.options = {
      processPosKm: options.processPosKm ?? 0.5,
      processVelKmS: options.processVelKmS ?? 1e-4,
      sigmaRangeKm: options.sigmaRangeKm ?? 1.0,
      sigmaRangeRateKmS: options.sigmaRangeRateKmS ?? 0.001,
    };
    this.P =
      P0 ??
      identity(6).map((row, i) =>
        row.map((_, j) => (i === j ? (i < 3 ? 25 : 1e-2) : 0)),
      );
  }

  predict(dt: number): void {
    const f = (x: number[]) => rk4(stateDerivative, x, dt, 4);
    const F = numericJacobian(f, this.x, 1e-3);
    this.x = f(this.x);
    const Q = zeros(6, 6);
    for (let i = 0; i < 6; i++) Q[i][i] = (i < 3 ? this.options.processPosKm : this.options.processVelKmS) ** 2;
    this.P = add(matMul(matMul(F, this.P), transpose(F)), Q);
  }

  update(ground: Vec3, rangeKm: number, rangeRateKmS: number): EkfUpdate {
    const r: Vec3 = [this.x[0], this.x[1], this.x[2]];
    const v: Vec3 = [this.x[3], this.x[4], this.x[5]];
    const rel = sub(r, ground);
    const rho = norm(rel);
    const rhoDot = dot(rel, v) / rho;
    const h = [rho, rhoDot];
    const H = zeros(2, 6);
    H[0][0] = rel[0] / rho;
    H[0][1] = rel[1] / rho;
    H[0][2] = rel[2] / rho;
    for (let i = 0; i < 3; i++) {
      H[1][i] = v[i] / rho - (dot(rel, v) * rel[i]) / rho ** 3;
      H[1][i + 3] = rel[i] / rho;
    }
    const R = [
      [this.options.sigmaRangeKm ** 2, 0],
      [0, this.options.sigmaRangeRateKmS ** 2],
    ];
    const y = [rangeKm - h[0], rangeRateKmS - h[1]];
    const PHt = matMul(this.P, transpose(H));
    const S = add(matMul(H, PHt), R);
    const Sinv = invert(S);
    if (!Sinv) return { innovation: [y[0], y[1]], positionSigmaKm: this.positionSigma() };
    const K = matMul(PHt, Sinv);
    for (let i = 0; i < 6; i++) this.x[i] += K[i][0] * y[0] + K[i][1] * y[1];
    const IKH = identity(6).map((row, i) => row.map((val, j) => val - (K[i][0] * H[0][j] + K[i][1] * H[1][j])));
    this.P = add(matMul(matMul(IKH, this.P), transpose(IKH)), matMul(matMul(K, R), transpose(K)));
    return { innovation: [y[0], y[1]], positionSigmaKm: this.positionSigma() };
  }

  positionSigma(): number {
    return Math.sqrt(Math.max(0, this.P[0][0] + this.P[1][1] + this.P[2][2]));
  }

  covarianceTrace(): number {
    return this.P.reduce((sum, row, i) => sum + row[i], 0);
  }
}

/** Deterministic Gaussian pair (Box-Muller) from a uniform generator. */
export function gaussianPair(rand: () => number): [number, number] {
  const u = Math.max(rand(), 1e-12);
  const v = rand();
  const mag = Math.sqrt(-2 * Math.log(u));
  return [mag * Math.cos(2 * Math.PI * v), mag * Math.sin(2 * Math.PI * v)];
}
