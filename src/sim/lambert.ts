import { MU_EARTH } from './constants';
import { dot, norm, scale, sub, type Vec3 } from './vec';

/** Stumpff C(z) with series expansion near z = 0. */
export function stumpffC(z: number): number {
  if (z > 1e-8) {
    const s = Math.sqrt(z);
    return (1 - Math.cos(s)) / z;
  }
  if (z < -1e-8) {
    const s = Math.sqrt(-z);
    return (Math.cosh(s) - 1) / -z;
  }
  return 0.5 - z / 24 + (z * z) / 720;
}

/** Stumpff S(z) with series expansion near z = 0. */
export function stumpffS(z: number): number {
  if (z > 1e-8) {
    const s = Math.sqrt(z);
    return (s - Math.sin(s)) / (s * s * s);
  }
  if (z < -1e-8) {
    const s = Math.sqrt(-z);
    return (Math.sinh(s) - s) / (s * s * s);
  }
  return 1 / 6 - z / 120 + (z * z) / 5040;
}

export interface LambertSolution {
  v1: Vec3;
  v2: Vec3;
  z: number;
  iterations: number;
  transferAngleRad: number;
}

/**
 * Universal-variable Lambert boundary value solver.
 * Finds the conic connecting r1 -> r2 in exactly dt seconds.
 */
export function solveLambert(
  r1: Vec3,
  r2: Vec3,
  dt: number,
  mu = MU_EARTH,
  prograde = true,
): LambertSolution | null {
  const r1m = norm(r1);
  const r2m = norm(r2);
  if (r1m < 1 || r2m < 1 || dt <= 0) return null;
  const cosTheta = Math.min(1, Math.max(-1, dot(r1, r2) / (r1m * r2m)));
  let transferAngle = Math.acos(cosTheta);
  const crossZ = r1[0] * r2[1] - r1[1] * r2[0];
  const isShortWay = prograde ? crossZ >= 0 : crossZ < 0;
  if (!isShortWay) transferAngle = 2 * Math.PI - transferAngle;
  if (Math.abs(transferAngle - Math.PI) < 1e-6) return null;

  const A = Math.sin(transferAngle) * Math.sqrt((r1m * r2m) / (1 - Math.cos(transferAngle)));
  const sqrtMu = Math.sqrt(mu);

  const yOfZ = (z: number): number => {
    const C = stumpffC(z);
    const S = stumpffS(z);
    return r1m + r2m + (A * (z * S - 1)) / Math.sqrt(C);
  };

  const F = (z: number): number => {
    const y = yOfZ(z);
    if (y < 0) return NaN;
    const C = stumpffC(z);
    const S = stumpffS(z);
    return Math.pow(y / C, 1.5) * S + A * Math.sqrt(y) - sqrtMu * dt;
  };

  let lo = -4 * Math.PI * Math.PI;
  let hi = 4 * Math.PI * Math.PI;
  let guard = 0;
  while (yOfZ(lo) < 0 && guard < 32) {
    lo += (Math.PI * Math.PI) / 2;
    guard++;
  }
  if (!(yOfZ(lo) >= 0)) return null;
  // F(z) overflows as z -> (2π)^2 because C(z) -> 0; pull the upper bracket in.
  while (hi > lo + 1e-6 && (!Number.isFinite(F(hi)) || !Number.isFinite(yOfZ(hi)))) hi *= 0.92;
  let z = 0;
  let iterations = 0;
  let fhi = F(hi);
  let flo = F(lo);
  if (!Number.isFinite(flo) || !Number.isFinite(fhi) || flo * fhi > 0) return null;
  for (let k = 0; k < 120; k++) {
    iterations++;
    z = (lo + hi) / 2;
    const fz = F(z);
    if (!Number.isFinite(fz)) {
      hi = z;
      continue;
    }
    if (Math.abs(fz) < 1e-10 || hi - lo < 1e-11) break;
    if (flo * fz <= 0) {
      hi = z;
      fhi = fz;
    } else {
      lo = z;
      flo = fz;
    }
    void fhi;
  }
  const y = yOfZ(z);
  if (!(y > 0)) return null;
  const f = 1 - y / r1m;
  const g = A * Math.sqrt(y / mu);
  const gdot = 1 - y / r2m;
  if (Math.abs(g) < 1e-12) return null;
  const v1 = scale(sub(r2, scale(r1, f)), 1 / g);
  const v2 = scale(sub(scale(r2, gdot), r1), 1 / g);
  return { v1, v2, z, iterations, transferAngleRad: transferAngle };
}
