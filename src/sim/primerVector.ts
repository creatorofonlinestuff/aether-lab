/**
 * Minimum-fuel impulsive maneuver design with primer-vector theory.
 *
 * For fixed burn times the terminal state is linear in the impulses, b = A u.
 * The component-wise L1 cost sum_jk |u_jk| is solved exactly by basic-solution
 * enumeration with a verified dual certificate. The dual y is the terminal
 * costate: the primer vector p(t) = (Phi(t,T)^T y)_v satisfies |p_k| <= 1 on
 * every axis, with equality on every axis that carries an active impulse.
 */

import { cr3bpJacobian, cr3bpRhs, propagateCr3bpStm } from './cr3bp';
import { integrateDop853 } from './dop853';
import { invertMatrix } from './linalg';

export interface L1Solution {
  u: number[];
  cost: number;
  dual: number[];
  support: number[];
}

const dot = (a: number[], b: number[]): number => a.reduce((sum, value, i) => sum + value * b[i], 0);
const norm = (v: number[]): number => Math.hypot(...v);

function solveSmall(M: number[][], b: number[]): number[] | null {
  const n = b.length;
  const m = M.map((row, i) => [...row, b[i]]);
  for (let col = 0; col < n; col++) {
    let pivot = col;
    for (let row = col + 1; row < n; row++) if (Math.abs(m[row][col]) > Math.abs(m[pivot][col])) pivot = row;
    if (Math.abs(m[pivot][col]) < 1e-18) return null;
    [m[col], m[pivot]] = [m[pivot], m[col]];
    const p = m[col][col];
    for (let j = col; j <= n; j++) m[col][j] /= p;
    for (let row = 0; row < n; row++) {
      if (row === col) continue;
      const factor = m[row][col];
      if (factor === 0) continue;
      for (let j = col; j <= n; j++) m[row][j] -= factor * m[col][j];
    }
  }
  return m.map((row) => row[n]);
}

function leastSquares(A: number[][], b: number[]): number[] | null {
  const cols = A[0].length;
  const G = Array.from({ length: cols }, () => new Array<number>(cols).fill(0));
  const rhs = new Array<number>(cols).fill(0);
  for (let i = 0; i < A.length; i++)
    for (let a = 0; a < cols; a++) {
      rhs[a] += A[i][a] * b[i];
      for (let c = 0; c < cols; c++) G[a][c] += A[i][a] * A[i][c];
    }
  for (let a = 0; a < cols; a++) G[a][a] += 1e-14;
  return solveSmall(G, rhs);
}

/** Min-norm y with A_S^T y = signs. */
function dualCertificate(As: number[][], signs: number[]): number[] | null {
  const size = signs.length;
  const rows = As.length;
  const G = Array.from({ length: size }, (_, a) =>
    Array.from({ length: size }, (_, c) => As.reduce((sum, row) => sum + row[a] * row[c], 0)),
  );
  for (let a = 0; a < size; a++) G[a][a] += 1e-14;
  const w = solveSmall(G, signs);
  if (!w) return null;
  const y = new Array<number>(rows).fill(0);
  for (let r = 0; r < rows; r++) for (let k = 0; k < size; k++) y[r] += As[r][k] * w[k];
  return y;
}

function combinations(n: number, size: number): number[][] {
  const out: number[][] = [];
  const current: number[] = [];
  const walk = (start: number): void => {
    if (current.length === size) {
      out.push(current.slice());
      return;
    }
    for (let i = start; i < n; i++) {
      current.push(i);
      walk(i + 1);
      current.pop();
    }
  };
  walk(0);
  return out;
}

/** Exact minimum-L1 solution of A u = b with a verified dual certificate. */
export function solveL1Impulses(A: number[][], b: number[]): L1Solution | null {
  const rows = A.length;
  const cols = A[0].length;
  let best: L1Solution | null = null;
  const bNorm = norm(b);
  for (let size = 1; size <= Math.min(rows, cols); size++) {
    for (const support of combinations(cols, size)) {
      const As = A.map((row) => support.map((index) => row[index]));
      const u = leastSquares(As, b);
      if (!u) continue;
      const mapped = As.map((row) => row.reduce((sum, value, k) => sum + value * u[k], 0));
      const residual = norm(mapped.map((value, i) => value - b[i]));
      if (residual > 1e-8 * (1 + bNorm)) continue;
      if (u.some((value) => Math.abs(value) < 1e-10)) continue;
      const cost = u.reduce((sum, value) => sum + Math.abs(value), 0);
      if (best && cost >= best.cost) continue;
      const y = dualCertificate(As, u.map((value) => Math.sign(value)));
      if (!y) continue;
      let maxDual = 0;
      for (let c = 0; c < cols; c++) maxDual = Math.max(maxDual, Math.abs(dot(A.map((row) => row[c]), y)));
      if (maxDual > 1 + 1e-7) continue;
      if (Math.abs(dot(b, y) - cost) > 1e-7 * (1 + cost)) continue;
      const full = new Array<number>(cols).fill(0);
      support.forEach((index, k) => {
        full[index] = u[k];
      });
      best = { u: full, cost, dual: y, support };
    }
  }
  return best;
}

export interface ImpulseGeometry {
  A: number[][];
  terminalStm: number[][];
}

function multiply(A: number[][], B: number[][]): number[][] {
  const out = A.map(() => B[0].map(() => 0));
  for (let i = 0; i < A.length; i++)
    for (let k = 0; k < B.length; k++) {
      const a = A[i][k];
      if (a === 0) continue;
      for (let j = 0; j < B[0].length; j++) out[i][j] += a * B[k][j];
    }
  return out;
}

function apply(A: number[][], v: number[]): number[] {
  return A.map((row) => row.reduce((sum, value, j) => sum + value * v[j], 0));
}

/** Impulse influence matrix A: terminal state = Phi(T,0) x0 + A u. */
export function impulseEffectMatrix(x0: number[], mu: number, T: number, times: number[]): ImpulseGeometry {
  const order = times.map((time, index) => ({ time, index })).sort((a, b) => a.time - b.time);
  const terminal = propagateCr3bpStm(x0, mu, 0, T, { tolerance: 1e-12, maxStep: T / 24 });
  const phiAt = new Map<number, number[][]>();
  let state = x0.slice(0, 6);
  let from = 0;
  let phiAcc: number[][] = Array.from({ length: 6 }, (_, i) => Array.from({ length: 6 }, (_, j) => (i === j ? 1 : 0)));
  for (const entry of order) {
    if (entry.time > from + 1e-12) {
      const prop = propagateCr3bpStm(state, mu, from, entry.time, {
        tolerance: 1e-12,
        maxStep: Math.max((entry.time - from) / 12, 1e-4),
      });
      phiAcc = multiply(prop.stm, phiAcc);
      state = prop.state;
      from = entry.time;
    }
    phiAt.set(entry.index, phiAcc);
  }
  const A: number[][] = Array.from({ length: 6 }, () => new Array<number>(3 * times.length).fill(0));
  times.forEach((_, index) => {
    const phi = phiAt.get(index);
    if (!phi) return;
    const phiInverse = invertMatrix(phi);
    if (!phiInverse) return;
    const phiTtj = multiply(terminal.stm, phiInverse);
    for (let i = 0; i < 6; i++) for (let k = 0; k < 3; k++) A[i][3 * index + k] = phiTtj[i][3 + k];
  });
  return { A, terminalStm: terminal.stm };
}

export interface ImpulseSolution {
  times: number[];
  dvs: number[][];
  totalDv: number;
  dual: number[];
  residual: number;
  /** p(t_j) = A_j^T y per burn: each active axis is +/-1. */
  primerVectors: number[][];
  /** |p(t_j)| at each burn. */
  primerAtBurns: number[];
}

export interface ImpulseOptions {
  minSpacingTU?: number;
  timeIterations?: number;
  goldenTolerance?: number;
  tolerance?: number;
}

interface Evaluation {
  times: number[];
  u: number[];
  dual: number[];
  cost: number;
  geometry: ImpulseGeometry;
  b: number[];
}

/** Optimize burn times for a fixed impulse count by coordinate descent. */
export function optimizeImpulses(
  x0: number[],
  xTarget: number[],
  mu: number,
  T: number,
  impulseCount: number,
  options: ImpulseOptions = {},
): ImpulseSolution | null {
  const spacing = options.minSpacingTU ?? T * 0.02;
  const passes = options.timeIterations ?? 2;
  const goldenTol = options.goldenTolerance ?? 1e-3;
  const targetTolerance = options.tolerance ?? 1e-7;
  let times = Array.from({ length: impulseCount }, (_, k) => ((k + 1) * T) / (impulseCount + 1));
  let bestEvaluation: Evaluation | null = null;

  const evaluate = (candidate: number[]): Evaluation | null => {
    const sorted = [...candidate].sort((a, b) => a - b);
    for (let k = 1; k < sorted.length; k++) if (sorted[k] - sorted[k - 1] < spacing) return null;
    if (sorted[0] < spacing || sorted[sorted.length - 1] > T - spacing) return null;
    const geometry = impulseEffectMatrix(x0, mu, T, sorted);
    const propagated = apply(geometry.terminalStm, x0);
    const b = xTarget.map((value, i) => value - propagated[i]);
    const relaxed = solveL1Impulses(geometry.A, b);
    if (!relaxed) return null;
    const evaluation: Evaluation = { times: sorted, u: relaxed.u, dual: relaxed.dual, cost: relaxed.cost, geometry, b };
    if (!bestEvaluation || evaluation.cost < bestEvaluation.cost) bestEvaluation = evaluation;
    return evaluation;
  };

  const cost = (candidate: number[]): number => evaluate(candidate)?.cost ?? Infinity;

  for (let pass = 0; pass < passes; pass++) {
    for (let index = 0; index < impulseCount; index++) {
      const lower = index === 0 ? spacing : times[index - 1] + spacing;
      const upper = index === impulseCount - 1 ? T - spacing : times[index + 1] - spacing;
      if (upper - lower < 1e-9) continue;
      let a = lower;
      let b = upper;
      const phi = (Math.sqrt(5) - 1) / 2;
      let c = b - phi * (b - a);
      let d = a + phi * (b - a);
      let fc = cost(times.map((value, k) => (k === index ? c : value)));
      let fd = cost(times.map((value, k) => (k === index ? d : value)));
      for (let iter = 0; iter < 40 && b - a > goldenTol; iter++) {
        if (fc < fd) {
          b = d;
          d = c;
          fd = fc;
          c = b - phi * (b - a);
          fc = cost(times.map((value, k) => (k === index ? c : value)));
        } else {
          a = c;
          c = d;
          fc = fd;
          d = a + phi * (b - a);
          fd = cost(times.map((value, k) => (k === index ? d : value)));
        }
      }
      times[index] = 0.5 * (a + b);
    }
    times = [...times].sort((a, b) => a - b);
  }

  const final = bestEvaluation as Evaluation | null;
  if (!final) return null;
  const terminalState = apply(final.geometry.terminalStm, x0);
  for (let j = 0; j < impulseCount; j++)
    for (let i = 0; i < 6; i++)
      terminalState[i] +=
        final.geometry.A[i][3 * j] * final.u[3 * j] +
        final.geometry.A[i][3 * j + 1] * final.u[3 * j + 1] +
        final.geometry.A[i][3 * j + 2] * final.u[3 * j + 2];
  const residual = norm(terminalState.map((value, i) => value - xTarget[i]));
  if (residual > targetTolerance) return null;
  const primerVectors = Array.from({ length: impulseCount }, (_, j) => {
    const block = final.geometry.A.map((row) => row.slice(3 * j, 3 * j + 3));
    return Array.from({ length: 3 }, (_, k) => block.reduce((sum, row, i) => sum + row[k] * final.dual[i], 0));
  });
  return {
    times: final.times,
    dvs: Array.from({ length: impulseCount }, (_, j) => final.u.slice(3 * j, 3 * j + 3)),
    totalDv: final.cost,
    dual: final.dual,
    residual,
    primerVectors,
    primerAtBurns: primerVectors.map(norm),
  };
}

export interface PrimerSample {
  t: number;
  primer: [number, number, number];
  magnitude: number;
}

/**
 * Primer vector history from backward costate integration:
 * dx/dtau = -f(x), dlambda/dtau = A(x)^T lambda, tau = T - t,
 * with lambda(T) = y (the dual certificate).
 */
export function primerHistory(x0: number[], mu: number, T: number, dual: number[], samples = 80): PrimerSample[] {
  const terminal = propagateCr3bpStm(x0, mu, 0, T, { tolerance: 1e-12, maxStep: T / 24 });
  const augmented = terminal.state.concat(dual.slice(0, 6));
  const rhs = (_tau: number, y: number[]): number[] => {
    const state = y.slice(0, 6);
    const lambda = y.slice(6);
    const flow = cr3bpRhs(mu)(0, state);
    const jac = cr3bpJacobian(state, mu);
    const dLambda = Array.from({ length: 6 }, (_, i) => jac.reduce((sum, _row, k) => sum + jac[k][i] * lambda[k], 0));
    return flow.map((value) => -value).concat(dLambda);
  };
  const result = integrateDop853(rhs, augmented, 0, T, {
    tolerance: 1e-11,
    maxStep: T / samples,
    captureEvery: 1,
  });
  return result.samples
    .map((sample) => {
      const primer: [number, number, number] = [sample.y[9], sample.y[10], sample.y[11]];
      return { t: T - sample.t, primer, magnitude: Math.hypot(...primer) };
    })
    .sort((a, b) => a.t - b.t);
}
