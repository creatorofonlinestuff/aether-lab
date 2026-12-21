/**
 * Research-grade CR3BP core: 8th-order Dormand-Prince propagation with a
 * variational State Transition Matrix (36 elements alongside the 6D state),
 * monodromy eigen-analysis, STM-based differential correction and
 * multiple-shooting station-keeping.
 *
 * Normalized units throughout: distance in Earth-Moon (or system) units,
 * time in non-dimensional units, velocity in distance / time unit.
 */

import { integrateDop853, type Dop853Options, type IntegrationSample, type Rhs } from './dop853';
import { matMul, matVec, solveLinearSystem } from './linalg';

export { dop853Step, integrateDop853, tableauRowSums } from './dop853';
export type { Dop853Attempt, Dop853Options, Dop853Result, IntegrationSample, Rhs } from './dop853';
export { invertMatrix, solveLinearSystem } from './linalg';


// ---------------------------------------------------------------------------
// CR3BP dynamics and analytic Jacobian
// ---------------------------------------------------------------------------

export function cr3bpRhs(mu: number): Rhs {
  return (_t, y) => {
    const [x, yy, z, vx, vy, vz] = y;
    const r1 = Math.max(Math.hypot(x + mu, yy, z), 1e-12);
    const r2 = Math.max(Math.hypot(x - 1 + mu, yy, z), 1e-12);
    const r1c = r1 * r1 * r1;
    const r2c = r2 * r2 * r2;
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

/** 6x6 Jacobian of the CR3BP vector field (the variational matrix A(t)). */
export function cr3bpJacobian(state: number[], mu: number): number[][] {
  const [x, y, z] = state;
  const r1 = Math.max(Math.hypot(x + mu, y, z), 1e-12);
  const r2 = Math.max(Math.hypot(x - 1 + mu, y, z), 1e-12);
  const r1c = r1 ** 3;
  const r2c = r2 ** 3;
  const r1f = r1 ** 5;
  const r2f = r2 ** 5;
  const base = -(1 - mu) / r1c - mu / r2c;
  const oxx = base + 1 + (3 * (1 - mu) * (x + mu) ** 2) / r1f + (3 * mu * (x - 1 + mu) ** 2) / r2f;
  const oyy = base + 1 + (3 * (1 - mu) * y * y) / r1f + (3 * mu * y * y) / r2f;
  const ozz = base + (3 * (1 - mu) * z * z) / r1f + (3 * mu * z * z) / r2f;
  const oxy = (3 * (1 - mu) * (x + mu) * y) / r1f + (3 * mu * (x - 1 + mu) * y) / r2f;
  const oxz = (3 * (1 - mu) * (x + mu) * z) / r1f + (3 * mu * (x - 1 + mu) * z) / r2f;
  const oyz = (3 * (1 - mu) * y * z) / r1f + (3 * mu * y * z) / r2f;
  return [
    [0, 0, 0, 1, 0, 0],
    [0, 0, 0, 0, 1, 0],
    [0, 0, 0, 0, 0, 1],
    [oxx, oxy, oxz, 0, 2, 0],
    [oxy, oyy, oyz, -2, 0, 0],
    [oxz, oyz, ozz, 0, 0, 0],
  ];
}

/**
 * Variational equations for the 42-element augmented state
 * [x, y, z, vx, vy, vz, Phi(6x6 row-major)].
 */
export function cr3bpVariationalRhs(mu: number): Rhs {
  const flow = cr3bpRhs(mu);
  return (t, y) => {
    const state = y.slice(0, 6);
    const out = flow(t, state);
    const A = cr3bpJacobian(state, mu);
    for (let i = 0; i < 6; i++) {
      for (let j = 0; j < 6; j++) {
        let sum = 0;
        for (let k = 0; k < 6; k++) sum += A[i][k] * y[6 + k * 6 + j];
        out.push(sum);
      }
    }
    return out;
  };
}

export function jacobiConstant(state: number[], mu: number): number {
  const [x, y, z, vx, vy, vz] = state;
  const r1 = Math.max(Math.hypot(x + mu, y, z), 1e-12);
  const r2 = Math.max(Math.hypot(x - 1 + mu, y, z), 1e-12);
  const omega = (x * x + y * y) / 2 + (1 - mu) / r1 + mu / r2;
  return 2 * omega - (vx * vx + vy * vy + vz * vz);
}

export interface Cr3bpPropagation {
  state: number[];
  stm: number[][];
  samples: IntegrationSample[];
  jacobiDrift: number;
  steps: number;
  rejected: number;
}

/** Propagate state + STM, monitoring the maximum Jacobi-constant drift. */
export function propagateCr3bpStm(
  state0: number[],
  mu: number,
  t0: number,
  t1: number,
  options: Dop853Options = {},
): Cr3bpPropagation {
  const state = state0.slice(0, 6);
  const y0 = state.slice();
  for (let i = 0; i < 6; i++) for (let j = 0; j < 6; j++) y0.push(i === j ? 1 : 0);
  const c0 = jacobiConstant(state0, mu);
  const result = integrateDop853(cr3bpVariationalRhs(mu), y0, t0, t1, {
    tolerance: options.tolerance ?? 1e-12,
    maxStep: options.maxStep ?? Math.abs(t1 - t0) / 16,
    minStep: options.minStep,
    captureEvery: options.captureEvery ?? 1,
    initialStep: options.initialStep,
  });
  let drift = 0;
  for (const sample of result.samples) drift = Math.max(drift, Math.abs(jacobiConstant(sample.y.slice(0, 6), mu) - c0));
  const last = result.samples[result.samples.length - 1].y;
  const stm = Array.from({ length: 6 }, (_, i) => Array.from({ length: 6 }, (_, j) => last[6 + i * 6 + j]));
  return { state: last.slice(0, 6), stm, samples: result.samples, jacobiDrift: drift, steps: result.steps, rejected: result.rejected };
}

/** Monodromy matrix of a periodic orbit via the variational equations. */
export function monodromyStm(state0: number[], mu: number, period: number, tolerance = 1e-12): number[][] {
  return propagateCr3bpStm(state0, mu, 0, period, { tolerance, captureEvery: 1 }).stm;
}


// ---------------------------------------------------------------------------
// Eigen-analysis of the monodromy matrix (characteristic polynomial +
// Durand-Kerner complex roots), stability indices and manifold eigenvectors.
// ---------------------------------------------------------------------------

export interface Eigenvalue {
  re: number;
  im: number;
}

export interface ManifoldAnalysis {
  eigenvalues: Eigenvalue[];
  /** Stability index of the hyperbolic pair (|nu1| > 1 when unstable). */
  nu1: number;
  /** Stability index of the most oscillatory pair (|nu2| < 1 when elliptic). */
  nu2: number;
  stabilityIndices: number[];
  unstableLambda: number;
  stableLambda: number;
  unstableVector: number[];
  stableVector: number[];
}

/** Characteristic polynomial coefficients (leading 1) via Faddeev-LeVerrier. */
export function characteristicPolynomial(M: number[][]): number[] {
  const n = M.length;
  const coeffs = new Array<number>(n + 1).fill(0);
  coeffs[0] = 1;
  let Mk = M.map((row) => row.map(() => 0));
  for (let k = 1; k <= n; k++) {
    const shifted = Mk.map((row, i) => row.map((value, j) => value + (i === j ? coeffs[k - 1] : 0)));
    Mk = matMul(M, shifted);
    let trace = 0;
    for (let i = 0; i < n; i++) trace += Mk[i][i];
    coeffs[k] = -trace / k;
  }
  return coeffs;
}

const cmul = (a: Eigenvalue, b: Eigenvalue): Eigenvalue => ({
  re: a.re * b.re - a.im * b.im,
  im: a.re * b.im + a.im * b.re,
});
const csub = (a: Eigenvalue, b: Eigenvalue): Eigenvalue => ({ re: a.re - b.re, im: a.im - b.im });
const cdiv = (a: Eigenvalue, b: Eigenvalue): Eigenvalue => {
  const d = b.re * b.re + b.im * b.im;
  return { re: (a.re * b.re + a.im * b.im) / d, im: (a.im * b.re - a.re * b.im) / d };
};
const cabs = (a: Eigenvalue): number => Math.hypot(a.re, a.im);

function polyEval(coeffs: number[], z: Eigenvalue): Eigenvalue {
  let acc: Eigenvalue = { re: 0, im: 0 };
  for (const c of coeffs) acc = { re: acc.re * z.re - acc.im * z.im + c, im: acc.re * z.im + acc.im * z.re };
  return acc;
}

/** Durand-Kerner simultaneous root finding for a real monic polynomial. */
export function polynomialRoots(coeffs: number[], iterations = 400): Eigenvalue[] {
  const degree = coeffs.length - 1;
  let roots: Eigenvalue[] = Array.from({ length: degree }, (_, k) => {
    const angle = (2 * Math.PI * k) / degree + 0.4;
    const radius = 0.9 + 0.15 * k;
    return { re: radius * Math.cos(angle), im: radius * Math.sin(angle) };
  });
  for (let iter = 0; iter < iterations; iter++) {
    let maxDelta = 0;
    const next = roots.map((root, i) => {
      let denom: Eigenvalue = { re: 1, im: 0 };
      for (let j = 0; j < roots.length; j++) if (j !== i) denom = cmul(denom, csub(root, roots[j]));
      const delta = cdiv(polyEval(coeffs, root), denom);
      maxDelta = Math.max(maxDelta, cabs(delta));
      return csub(root, delta);
    });
    roots = next;
    if (maxDelta < 1e-15) break;
  }
  return roots;
}

function powerIteration(M: number[][], inverse: boolean, iterations = 300): { vector: number[]; eigenvalue: number } {
  let vector = [0.3, 0.11, 0.7, 0.21, 0.5, 0.13];
  let eigenvalue = 1;
  for (let k = 0; k < iterations; k++) {
    const next = inverse ? solveLinearSystem(M, vector) : matVec(M, vector);
    if (!next) break;
    const magnitude = Math.hypot(...next);
    if (!Number.isFinite(magnitude) || magnitude < 1e-15) break;
    vector = next.map((value) => value / magnitude);
    eigenvalue = inverse ? 1 / magnitude : magnitude;
  }
  return { vector, eigenvalue };
}

/** Globally optimal reciprocal pairing: minimize sum |log(|lambda_i lambda_j|)|. */
function pairReciprocal(roots: Eigenvalue[]): { a: Eigenvalue; b: Eigenvalue }[] {
  const best: { score: number; pairs: { a: Eigenvalue; b: Eigenvalue }[] } = { score: Infinity, pairs: [] };
  const walk = (remaining: number[], pairs: { a: Eigenvalue; b: Eigenvalue }[], score: number): void => {
    if (score >= best.score) return;
    if (remaining.length === 0) {
      best.score = score;
      best.pairs = pairs.slice();
      return;
    }
    const [first, ...rest] = remaining;
    for (let k = 0; k < rest.length; k++) {
      const partner = rest[k];
      const product = Math.max(cabs(roots[first]) * cabs(roots[partner]), 1e-15);
      const next = [...pairs, { a: roots[first], b: roots[partner] }];
      walk(
        rest.filter((_, index) => index !== k),
        next,
        score + Math.abs(Math.log(product)),
      );
    }
  };
  walk(roots.map((_, index) => index), [], 0);
  return best.pairs;
}

/** Pair eigenvalues by the Hamiltonian reciprocal property lambda * lambda' = 1. */
export function manifoldAnalysis(M: number[][]): ManifoldAnalysis {
  const coeffs = characteristicPolynomial(M);
  const roots = polynomialRoots(coeffs);
  const pairs = pairReciprocal(roots);
  // For a reciprocal pair {lambda, 1/lambda}, nu = (lambda + 1/lambda)/2 =
  // (lambda_a + lambda_b)/2: the imaginary parts cancel exactly.
  const scored = pairs.map((pair) => ({
    nu: 0.5 * (pair.a.re + pair.b.re),
    hyperbolicity: Math.abs(Math.log(Math.max(cabs(pair.a) * cabs(pair.b), 1e-15))),
  }));
  const sorted = [...scored].sort((a, b) => b.hyperbolicity - a.hyperbolicity);
  const hyperbolic = sorted.find((entry) => Math.abs(entry.nu) > 1 + 1e-9);
  const elliptic = sorted.find((entry) => Math.abs(entry.nu) < 1 - 1e-9);
  const nu1 = hyperbolic?.nu ?? sorted[0]?.nu ?? 1;
  const nu2 = elliptic?.nu ?? sorted.find((entry) => entry !== hyperbolic)?.nu ?? nu1;
  const unstable = powerIteration(M, false);
  const stable = powerIteration(M, true);
  return {
    eigenvalues: roots,
    nu1,
    nu2,
    stabilityIndices: sorted.map((entry) => entry.nu),
    unstableLambda: Math.max(Math.abs(unstable.eigenvalue), 1 / Math.max(Math.abs(unstable.eigenvalue), 1e-12)),
    stableLambda: Math.abs(stable.eigenvalue),
    unstableVector: unstable.vector,
    stableVector: stable.vector,
  };
}

/**
 * Symplectic defect in canonical coordinates. The CR3BP in (r, v) has
 * gyroscopic Coriolis terms, so M^T J M = J only holds after the shear
 * p = v + A(r), A = (-y, x, 0). For this system dA/dr is constant, so
 * Phi_p = T Phi_v T^-1 with T = [[I, 0], [C, I]].
 */
export function canonicalSymplecticDefect(M: number[][]): number {
  const C = [
    [0, -1, 0],
    [1, 0, 0],
    [0, 0, 0],
  ];
  const T = Array.from({ length: 6 }, (_, i) =>
    Array.from({ length: 6 }, (_, j) => {
      if (i < 3) return i === j ? 1 : 0;
      const row = i - 3;
      if (j < 3) return C[row][j];
      return i === j ? 1 : 0;
    }),
  );
  // T = [[I, 0], [C, I]] is invertible with T^-1 = [[I, 0], [-C, I]].
  const inverse = T.map((_row, i) =>
    T[i].map((_, j) => {
      if (i < 3) return i === j ? 1 : 0;
      const k = i - 3;
      if (j < 3) return -C[k][j];
      return i === j ? 1 : 0;
    }),
  );
  const phiP = matMul(matMul(T, M), inverse);
  const J = Array.from({ length: 6 }, (_, i) =>
    Array.from({ length: 6 }, (_, j) => (i < 3 && j === i + 3 ? 1 : i >= 3 && j === i - 3 ? -1 : 0)),
  );
  const phiPt = phiP[0].map((_, j) => phiP.map((row) => row[j]));
  const product = matMul(matMul(phiPt, J), phiP);
  let defect = 0;
  for (let i = 0; i < 6; i++) for (let j = 0; j < 6; j++) defect = Math.max(defect, Math.abs(product[i][j] - J[i][j]));
  return defect;
}

// ---------------------------------------------------------------------------
// STM differential correction, manifold directions and multiple shooting
// ---------------------------------------------------------------------------

export interface HalfPeriodStm {
  state: number[];
  stm: number[][];
  tHalf: number;
  jacobiDrift: number;
}

/** Cubic Hermite interpolant on one step, theta in [0, 1]. */
function hermiteValue(y0: number, y1: number, d0: number, d1: number, dt: number, theta: number): number {
  const t2 = theta * theta;
  const t3 = t2 * theta;
  return (
    (2 * t3 - 3 * t2 + 1) * y0 +
    (t3 - 2 * t2 + theta) * dt * d0 +
    (-2 * t3 + 3 * t2) * y1 +
    (t3 - t2) * dt * d1
  );
}

function hermiteSlope(y0: number, y1: number, d0: number, d1: number, dt: number, theta: number): number {
  const t2 = theta * theta;
  return (6 * t2 - 6 * theta) * y0 + (3 * t2 - 4 * theta + 1) * dt * d0 + (-6 * t2 + 6 * theta) * y1 + (3 * t2 - 2 * theta) * dt * d1;
}

/** Integrate until the first y = 0 crossing, carrying the STM through the event. */
export function halfPeriodStm(
  state0: number[],
  mu: number,
  options: { maxT?: number; tolerance?: number; chunk?: number } = {},
): HalfPeriodStm | null {
  const maxT = options.maxT ?? 4;
  const tolerance = options.tolerance ?? 1e-12;
  const chunk = options.chunk ?? 0.25;
  const c0 = jacobiConstant(state0, mu);
  let state = state0.slice(0, 6);
  let t = 0;
  let phiAcc: number[][] = Array.from({ length: 6 }, (_, i) => Array.from({ length: 6 }, (_, j) => (i === j ? 1 : 0)));
  for (let c = 0; c < Math.ceil(maxT / chunk); c++) {
    const prop = propagateCr3bpStm(state, mu, t, t + chunk, {
      tolerance,
      maxStep: chunk / 8,
      captureEvery: 1,
    });
    for (let s = 1; s < prop.samples.length; s++) {
      const prev = prop.samples[s - 1];
      const cur = prop.samples[s];
      if (prev.y[1] === 0) continue;
      if (prev.y[1] * cur.y[1] < 0 && cur.t > 1e-6) {
        const dt = cur.t - prev.t;
        const variational = cr3bpVariationalRhs(mu);
        const fp = variational(prev.t, prev.y);
        const fc = variational(cur.t, cur.y);
        // Cubic Hermite root of the y = 0 crossing.
        let theta = prev.y[1] / (prev.y[1] - cur.y[1]);
        for (let k = 0; k < 8; k++) {
          const value = hermiteValue(prev.y[1], cur.y[1], fp[1], fc[1], dt, theta);
          const slope = hermiteSlope(prev.y[1], cur.y[1], fp[1], fc[1], dt, theta);
          if (Math.abs(slope) < 1e-14) break;
          theta = Math.min(1, Math.max(0, theta - value / slope));
        }
        const full = prev.y.map((value, j) =>
          j < 6
            ? hermiteValue(value, cur.y[j], fp[j], fc[j], dt, theta)
            : value + (cur.y[j] - value) * theta,
        );
        const crossing = full.slice(0, 6);
        const phiChunk = unpackStm(full.slice(6));
        return {
          state: crossing,
          stm: matMul(phiChunk, phiAcc),
          tHalf: prev.t + dt * theta,
          jacobiDrift: Math.abs(jacobiConstant(crossing, mu) - c0),
        };
      }
    }
    phiAcc = matMul(prop.stm, phiAcc);
    state = prop.state;
    t += chunk;
  }
  return null;
}

export function unpackStm(flat: number[]): number[][] {
  return Array.from({ length: 6 }, (_, i) => Array.from({ length: 6 }, (_, j) => flat[i * 6 + j]));
}

export interface HaloStmSolution {
  initialState: number[];
  periodTU: number;
  stm: number[][];
  analysis: ManifoldAnalysis;
  jacobi: number;
  residual: number;
  iterations: number;
  jacobiDrift: number;
}

/**
 * Single-shooting differential correction of a symmetric halo using the
 * variational STM. Unknowns (x0, vy0); constraints (vx, vz) = 0 at y = 0.
 */
export function correctHaloStm(
  mu: number,
  z0: number,
  seed: { x0: number; vy0: number },
  options: { maxIterations?: number; tolerance?: number; maxT?: number } = {},
): HaloStmSolution | null {
  const maxIterations = options.maxIterations ?? 40;
  const tolerance = options.tolerance ?? 1e-10;
  let x = seed.x0;
  let vy = seed.vy0;
  let residual = Infinity;
  for (let iter = 0; iter < maxIterations; iter++) {
    const half = halfPeriodStm([x, 0, z0, 0, vy, 0], mu, { maxT: options.maxT ?? 4 });
    if (!half) return null;
    const F = [half.state[3], half.state[5]];
    residual = Math.hypot(F[0], F[1]);
    if (residual < tolerance) {
      const initialState = [x, 0, z0, 0, vy, 0];
      const period = 2 * half.tHalf;
      const full = propagateCr3bpStm(initialState, mu, 0, period, {
        tolerance: 1e-13,
        maxStep: period / 32,
        captureEvery: 1,
      });
      return {
        initialState,
        periodTU: period,
        stm: full.stm,
        analysis: manifoldAnalysis(full.stm),
        jacobi: jacobiConstant(initialState, mu),
        residual,
        iterations: iter + 1,
        // The crossing state is interpolated, so the honest conservation
        // metric is the drift of the full-period propagation from the exact
        // initial state - not the half-period interpolant.
        jacobiDrift: full.jacobiDrift,
      };
    }
    // Event-aware Jacobian: the crossing time tc depends on (x0, vy0) through
    // y(tc) = 0, so d(vx, vz)/d(x0, vy0) needs the time-shift term
    // dtc/dx0 = -Phi[1,:] / vy(tc) and dF/dx0 = Phi[i,:] + accel_i * dtc/dx0.
    const accel = cr3bpRhs(mu)(0, half.state);
    const vyCross = half.state[4];
    const rowVx = half.stm[3].map((value, j) => value - (accel[3] / vyCross) * half.stm[1][j]);
    const rowVz = half.stm[5].map((value, j) => value - (accel[5] / vyCross) * half.stm[1][j]);
    const J = [
      [rowVx[0], rowVx[4]],
      [rowVz[0], rowVz[4]],
    ];
    const delta = solveLinearSystem(J, F);
    if (!delta) return null;
    let step = 1;
    let accepted = false;
    while (step > 1e-4) {
      const trialX = x - step * delta[0];
      const trialV = vy - step * delta[1];
      if (trialX > -mu && trialX < 2 && Math.abs(trialV) < 3) {
        const trial = halfPeriodStm([trialX, 0, z0, 0, trialV, 0], mu, { maxT: options.maxT ?? 4 });
        if (trial) {
          const trialResidual = Math.hypot(trial.state[3], trial.state[5]);
          if (trialResidual < residual) {
            x = trialX;
            vy = trialV;
            accepted = true;
            break;
          }
        }
      }
      step *= 0.5;
    }
    if (!accepted) return null;
  }
  return null;
}

/** Sample the full periodic orbit in the rotating frame. */
export function haloPointsStm(initialState: number[], mu: number, period: number, samples = 240): number[][] {
  const result = integrateDop853(cr3bpRhs(mu), initialState, 0, period, {
    tolerance: 1e-11,
    maxStep: period / samples,
    captureEvery: 1,
  });
  return result.samples.map((sample) => sample.y.slice(0, 3));
}

export interface StmManifoldTube {
  kind: 'stable' | 'unstable';
  branch: 1 | -1;
  polylines: number[][][];
}

/**
 * Invariant manifold tubes whose local directions come from the STM-transported
 * monodromy eigenvectors (rather than a finite-difference monodromy).
 */
export function manifoldTubesStm(
  initialState: number[],
  mu: number,
  period: number,
  analysis: ManifoldAnalysis,
  options: { epsilon?: number; samples?: number; duration?: number } = {},
): StmManifoldTube[] {
  const epsilon = options.epsilon ?? 2e-4;
  const samples = options.samples ?? 6;
  const duration = options.duration ?? 0.5;
  const flow = cr3bpRhs(mu);
  const prop = propagateCr3bpStm(initialState, mu, 0, period, {
    tolerance: 1e-11,
    maxStep: period / 48,
    captureEvery: 1,
  });
  const stride = Math.max(1, Math.floor(prop.samples.length / samples));
  const seeds = prop.samples.filter((_, index) => index % stride === 0).slice(0, samples);
  const tubes: StmManifoldTube[] = [];
  for (const kind of ['stable', 'unstable'] as const) {
    for (const branch of [1, -1] as const) {
      const baseVector = kind === 'unstable' ? analysis.unstableVector : analysis.stableVector;
      const polylines: number[][][] = [];
      for (const seed of seeds) {
        const phi = unpackStm(seed.y.slice(6));
        const local = matVec(phi, baseVector);
        const magnitude = Math.hypot(...local);
        if (magnitude < 1e-12) continue;
        const direction = local.map((value) => value / magnitude);
        const perturbed = seed.y.slice(0, 6).map((value, j) => value + branch * epsilon * direction[j]);
        const span = kind === 'unstable' ? duration : -duration;
        const result = integrateDop853(flow, perturbed, seed.t, seed.t + span, {
          tolerance: 1e-10,
          maxStep: Math.abs(span) / 24,
          captureEvery: 2,
        });
        polylines.push(result.samples.map((sample) => sample.y.slice(0, 3)));
      }
      tubes.push({ kind, branch, polylines });
    }
  }
  return tubes;
}

export interface StationKeepingNode {
  index: number;
  timeTU: number;
  dvMs: number;
  preErrorKm: number;
  postErrorKm: number;
  clamped: boolean;
}

export interface MultipleShootPlan {
  nodes: StationKeepingNode[];
  totalDvMs: number;
  finalErrorKm: number;
  maxErrorKm: number;
}

/**
 * Multiple-shooting station-keeping: the orbit is split into N segments, each
 * node is targeted to the reference node with an impulsive velocity correction
 * computed from that segment's STM.
 */
export function multipleShootingStationKeeping(
  initialState: number[],
  mu: number,
  period: number,
  options: {
    distanceKm: number;
    timeUnitS: number;
    nodes?: number;
    errorKm?: [number, number, number];
    maxDvMs?: number;
  },
): MultipleShootPlan {
  const nodes = options.nodes ?? 6;
  const errorKm = options.errorKm ?? [2, -0.8, 0.6];
  const maxDv = (options.maxDvMs ?? 5) / 1000 / (options.distanceKm / options.timeUnitS);
  const reference: number[][] = [];
  for (let i = 0; i <= nodes; i++) {
    const result = integrateDop853(cr3bpRhs(mu), initialState, 0, (i * period) / nodes, {
      tolerance: 1e-12,
      maxStep: period / 64,
      captureEvery: 1,
    });
    reference.push(result.samples[result.samples.length - 1].y.slice(0, 6));
  }
  let current = initialState.slice();
  for (let i = 0; i < 3; i++) current[i] += errorKm[i] / options.distanceKm;
  const records: StationKeepingNode[] = [];
  let totalDvMs = 0;
  let maxErrorKm = 0;
  const vScale = (options.distanceKm / options.timeUnitS) * 1000;
  for (let i = 0; i < nodes; i++) {
    const t0 = (i * period) / nodes;
    const t1 = ((i + 1) * period) / nodes;
    const prop = propagateCr3bpStm(current, mu, t0, t1, {
      tolerance: 1e-12,
      maxStep: (t1 - t0) / 8,
      captureEvery: 1,
    });
    const target = reference[i + 1];
    const error = [target[0] - prop.state[0], target[1] - prop.state[1], target[2] - prop.state[2]];
    const preErrorKm = Math.hypot(...error) * options.distanceKm;
    maxErrorKm = Math.max(maxErrorKm, preErrorKm);
    const A = [0, 1, 2].map((row) => [prop.stm[row][3], prop.stm[row][4], prop.stm[row][5]]);
    const ata = Array.from({ length: 3 }, (_, a) =>
      Array.from({ length: 3 }, (_, b) => A.reduce((sum, row) => sum + row[a] * row[b], 0)),
    );
    for (let a = 0; a < 3; a++) ata[a][a] += 1e-14;
    const atb = Array.from({ length: 3 }, (_, a) => A.reduce((sum, row, r) => sum + row[a] * error[r], 0));
    const raw = solveLinearSystem(ata, atb) ?? [0, 0, 0];
    const dv = raw.map((value) => -value);
    const normDv = Math.hypot(...dv);
    const clamped = normDv > maxDv;
    const scale = clamped && normDv > 0 ? maxDv / normDv : 1;
    const applied = dv.map((value) => value * scale);
    const corrected = prop.state.slice();
    for (let k = 0; k < 3; k++) corrected[3 + k] += applied[k];
    const appliedEffect = A.map((row) => row.reduce((sum, value, k) => sum + value * applied[k], 0));
    const postError = [error[0] + appliedEffect[0], error[1] + appliedEffect[1], error[2] + appliedEffect[2]];
    const postErrorKm = Math.hypot(...postError) * options.distanceKm;
    const dvMs = Math.hypot(...applied) * vScale;
    totalDvMs += dvMs;
    records.push({ index: i + 1, timeTU: t1, dvMs, preErrorKm, postErrorKm, clamped });
    current = corrected;
  }
  return { nodes: records, totalDvMs, finalErrorKm: records[records.length - 1]?.postErrorKm ?? 0, maxErrorKm };
}

/** Symplectic defect ||M^T J M - J||_inf, a strong STM correctness invariant. */
export function symplecticDefect(M: number[][]): number {
  const n = M.length / 2;
  const J = M.map((row, i) => row.map((_, j) => {
    if (i < n && j === i + n) return 1;
    if (i >= n && j === i - n) return -1;
    return 0;
  }));
  const Mt = M[0].map((_, j) => M.map((row) => row[j]));
  const product = matMul(matMul(Mt, J), M);
  let defect = 0;
  for (let i = 0; i < product.length; i++)
    for (let j = 0; j < product.length; j++) defect = Math.max(defect, Math.abs(product[i][j] - J[i][j]));
  return defect;
}
