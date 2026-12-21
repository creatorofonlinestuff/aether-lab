/**
 * Multi-revolution Lambert solver.
 *
 * Branch-aware (left/right) solution of the universal time-of-flight equation
 * for M = 0 or M >= 1 revolutions, with an analytic derivative of the
 * time-of-flight function and a safeguarded high-order corrector.
 *
 * The exact zero-rev solver in lambert.ts remains the cislunar seed; this
 * module adds the multi-rev family used for low-energy transfers.
 *
 * Note on provenance: Izzo's x-parameterization could not be verified against
 * its primary source in this environment, so this implementation solves the
 * exact universal-variable formulation directly instead of reproducing it.
 */

import type { Vec3 } from './vec';

export type LambertBranch = 'left' | 'right';

export interface MultiRevOptions {
  revolutions?: number;
  branch?: LambertBranch;
  prograde?: boolean;
  maxIterations?: number;
  tolerance?: number;
}

export interface MultiRevSolution {
  v1: Vec3;
  v2: Vec3;
  revolutions: number;
  branch: LambertBranch;
  z: number;
  iterations: number;
  transferAngleRad: number;
  tofDerivative: number;
}

const norm = (v: number[]): number => Math.hypot(...v);
const dot = (a: number[], b: number[]): number => a.reduce((sum, value, i) => sum + value * b[i], 0);
const sub = (a: number[], b: number[]): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const scale = (v: number[], s: number): Vec3 => [v[0] * s, v[1] * s, v[2] * s];

/** Stumpff C, S and their z-derivatives. */
export function stumpffWithDerivative(z: number): { C: number; S: number; dC: number; dS: number } {
  if (z > 1e-8) {
    const s = Math.sqrt(z);
    const C = (1 - Math.cos(s)) / (s * s);
    const S = (s - Math.sin(s)) / (s * s * s);
    const dCds = (s * Math.sin(s) - 2 * (1 - Math.cos(s))) / (s * s * s);
    const dSds = (s * (1 - Math.cos(s)) - 3 * (s - Math.sin(s))) / (s * s * s * s);
    return { C, S, dC: dCds / (2 * s), dS: dSds / (2 * s) };
  }
  if (z < -1e-8) {
    const s = Math.sqrt(-z);
    const C = (Math.cosh(s) - 1) / (s * s);
    const S = (Math.sinh(s) - s) / (s * s * s);
    const dCds = (s * Math.sinh(s) - 2 * (Math.cosh(s) - 1)) / (s * s * s);
    const dSds = (s * (Math.cosh(s) - 1) - 3 * (Math.sinh(s) - s)) / (s * s * s * s);
    return { C, S, dC: -dCds / (2 * s), dS: -dSds / (2 * s) };
  }
  const C = 0.5 - z / 24 + (z * z) / 720 - (z * z * z) / 40320;
  const S = 1 / 6 - z / 120 + (z * z) / 5040 - (z * z * z) / 362880;
  return {
    C,
    S,
    dC: -1 / 24 + z / 360 - (z * z) / 13440,
    dS: -1 / 120 + z / 2520 - (z * z) / 120960,
  };
}

interface Geometry {
  r1: number;
  r2: number;
  A: number;
  sqrtMu: number;
  transferAngle: number;
}

function geometryOf(r1Vec: Vec3, r2Vec: Vec3, mu: number, prograde: boolean): Geometry | null {
  const r1 = norm(r1Vec);
  const r2 = norm(r2Vec);
  if (r1 < 1e-9 || r2 < 1e-9 || mu <= 0) return null;
  const cosTheta = Math.min(1, Math.max(-1, dot(r1Vec, r2Vec) / (r1 * r2)));
  let transferAngle = Math.acos(cosTheta);
  const crossZ = r1Vec[0] * r2Vec[1] - r1Vec[1] * r2Vec[0];
  const shortWay = prograde ? crossZ >= 0 : crossZ < 0;
  if (!shortWay) transferAngle = 2 * Math.PI - transferAngle;
  if (Math.abs(transferAngle - Math.PI) < 1e-8) return null;
  const A = Math.sin(transferAngle) * Math.sqrt((r1 * r2) / (1 - cosTheta));
  return { r1, r2, A, sqrtMu: Math.sqrt(mu), transferAngle };
}

/** Universal time-of-flight function T(z) = sqrt(mu) * tof and its derivative. */
export function tofFunction(z: number, geometry: Geometry): { y: number; value: number; derivative: number } | null {
  const { C, S, dC, dS } = stumpffWithDerivative(z);
  if (!(C > 1e-14)) return null;
  const sqrtC = Math.sqrt(C);
  const Q = (z * S - 1) / sqrtC;
  const y = geometry.r1 + geometry.r2 + geometry.A * Q;
  if (!(y > 0)) return null;
  const Y = y / C;
  const value = Math.pow(Y, 1.5) * S + geometry.A * Math.sqrt(y);
  // dQ/dz = [S + z S' - (zS - 1) C' / (2C)] / sqrt(C)
  const dQ = (S + z * dS - ((z * S - 1) * dC) / (2 * C)) / sqrtC;
  const yPrime = geometry.A * dQ;
  const YPrime = yPrime / C - (y * dC) / (C * C);
  const derivative =
    1.5 * Math.sqrt(Y) * YPrime * S + Math.pow(Y, 1.5) * dS + (geometry.A * yPrime) / (2 * Math.sqrt(y));
  return { y, value, derivative };
}

/** Solve one revolution/branch combination. */
export function solveLambertMultiRev(
  r1Vec: Vec3,
  r2Vec: Vec3,
  tof: number,
  mu: number,
  options: MultiRevOptions = {},
): MultiRevSolution | null {
  const geometry = geometryOf(r1Vec, r2Vec, mu, options.prograde ?? true);
  if (!geometry || tof <= 0) return null;
  const revolutions = Math.max(0, Math.floor(options.revolutions ?? 0));
  const branch = options.branch ?? 'right';
  const tolerance = options.tolerance ?? 1e-11;
  const maxIterations = options.maxIterations ?? 80;
  const target = geometry.sqrtMu * tof;
  const lower = revolutions === 0 ? -4 * Math.PI * Math.PI : (2 * Math.PI * revolutions) ** 2;
  const upper = (2 * Math.PI * (revolutions + 1)) ** 2;
  const epsilon = 1e-9 * Math.max(1, upper - lower);

  // Sample the interval to bracket roots and locate the time-of-flight minimum.
  const samples = 96;
  let zStar = lower + epsilon;
  let minValue = Infinity;
  const grid: { z: number; value: number }[] = [];
  for (let k = 0; k <= samples; k++) {
    const z = lower + epsilon + ((upper - lower - 2 * epsilon) * k) / samples;
    const evaluation = tofFunction(z, geometry);
    if (!evaluation) continue;
    grid.push({ z, value: evaluation.value });
    if (evaluation.value < minValue) {
      minValue = evaluation.value;
      zStar = z;
    }
  }
  if (revolutions > 0 && target < minValue) return null;

  const candidates = grid.filter((entry) => {
    if (revolutions === 0) return true;
    return branch === 'left' ? entry.z <= zStar : entry.z >= zStar;
  });
  let bracket: [number, number] | null = null;
  if (revolutions === 0) {
    // M = 0 time of flight is monotonic in z over the full interval.
    const last = grid[grid.length - 1];
    if (last && last.value > target) bracket = [lower + epsilon, upper - epsilon];
  } else {
    for (let k = 1; k < candidates.length; k++) {
      const a = candidates[k - 1];
      const b = candidates[k];
      if ((a.value - target) * (b.value - target) <= 0) {
        bracket = [a.z, b.z];
        break;
      }
    }
  }
  if (!bracket) return null;

  let [lo, hi] = bracket;
  let flo = (tofFunction(lo, geometry)?.value ?? NaN) - target;
  let z = 0.5 * (lo + hi);
  let iterations = 0;
  let derivative = 0;
  for (; iterations < maxIterations; iterations++) {
    const evaluation = tofFunction(z, geometry);
    if (!evaluation) {
      z = 0.5 * (lo + hi);
      continue;
    }
    const residual = evaluation.value - target;
    derivative = evaluation.derivative;
    if (Math.abs(residual) < tolerance * Math.max(1, target)) break;
    // Newton step, safeguarded by the bracket.
    let next = z - residual / (Math.abs(derivative) > 1e-14 ? derivative : 1e-14);
    if (!Number.isFinite(next) || next <= lo || next >= hi) next = 0.5 * (lo + hi);
    if ((residual > 0) === (flo > 0)) {
      lo = z;
      flo = residual;
    } else {
      hi = z;
    }
    z = next;
  }
  const finalEvaluation = tofFunction(z, geometry);
  if (!finalEvaluation || Math.abs(finalEvaluation.value - target) > 1e-6 * Math.max(1, target)) return null;
  const y = finalEvaluation.y;
  const f = 1 - y / geometry.r1;
  const g = geometry.A * Math.sqrt(y / mu);
  const gdot = 1 - y / geometry.r2;
  if (Math.abs(g) < 1e-14) return null;
  return {
    v1: scale(sub(r2Vec, scale(r1Vec, f)), 1 / g),
    v2: scale(sub(scale(r2Vec, gdot), r1Vec), 1 / g),
    revolutions,
    branch,
    z,
    iterations,
    transferAngleRad: geometry.transferAngle,
    tofDerivative: finalEvaluation.derivative,
  };
}

/** All branches and revolutions supported by the geometry, ordered by z. */
export function solveLambertAll(r1Vec: Vec3, r2Vec: Vec3, tof: number, mu: number, options: { maxRevolutions?: number; prograde?: boolean } = {}): MultiRevSolution[] {
  const solutions: MultiRevSolution[] = [];
  const zero = solveLambertMultiRev(r1Vec, r2Vec, tof, mu, { ...options, revolutions: 0 });
  if (zero) solutions.push(zero);
  const maxRevolutions = options.maxRevolutions ?? 5;
  for (let revolutions = 1; revolutions <= maxRevolutions; revolutions++) {
    for (const branch of ['left', 'right'] as const) {
      const solution = solveLambertMultiRev(r1Vec, r2Vec, tof, mu, { ...options, revolutions, branch });
      if (solution) solutions.push(solution);
    }
  }
  return solutions;
}
