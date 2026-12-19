import { TWO_PI } from './constants';

type KeplerBackend = (meanAnomaly: number, eccentricity: number) => number;

let backend: KeplerBackend | null = null;

/** Hot-swap the solver (Rust/Wasm kernel when available). */
export function setKeplerBackend(fn: KeplerBackend | null): void {
  backend = fn;
}

export function normalizeAngle(angle: number): number {
  const a = angle % TWO_PI;
  return a < 0 ? a + TWO_PI : a;
}

/**
 * Solve Kepler's equation M = E - e sin E with Newton-Raphson.
 * Deterministic, closed-form seed, quadratic convergence.
 */
export function solveKepler(M: number, e: number, tolerance = 1e-12, maxIterations = 60): number {
  if (backend) return backend(M, e);
  const m = normalizeAngle(M);
  const ecc = Math.min(Math.max(e, 0), 0.999999);
  let E = ecc < 0.8 ? m + ecc * Math.sin(m) : Math.PI;
  for (let i = 0; i < maxIterations; i++) {
    const f = E - ecc * Math.sin(E) - m;
    const fp = 1 - ecc * Math.cos(E);
    const delta = f / fp;
    E -= delta;
    if (Math.abs(delta) < tolerance) break;
  }
  return normalizeAngle(E);
}

export function eccentricFromTrue(nu: number, e: number): number {
  return 2 * Math.atan2(Math.sqrt(1 - e) * Math.sin(nu / 2), Math.sqrt(1 + e) * Math.cos(nu / 2));
}

export function trueFromEccentric(E: number, e: number): number {
  return Math.atan2(Math.sqrt(1 - e * e) * Math.sin(E), Math.cos(E) - e);
}

export function meanFromEccentric(E: number, e: number): number {
  return normalizeAngle(E - e * Math.sin(E));
}
