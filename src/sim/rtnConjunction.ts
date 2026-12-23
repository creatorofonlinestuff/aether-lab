/**
 * RTN conjunction screening and avoidance kernels (pure, headless).
 *
 * Provides the instantaneous Radial-Transverse-Normal frame with the
 * transport-theorem relative velocity, Brent time-of-closest-approach (TCA)
 * root finding on SGP4/SDP4 arcs, 3D B-plane covariance projection with
 * Gauss-Legendre collision probability, and a minimum-delta-v
 * Clohessy-Wiltshire avoidance burn.
 *
 * Units: km, km/s, s, rad. This module must stay free of WebGL/React imports
 * so the same math is portable to the Rust, Python and Go parity kernels.
 */

import { cross, dot, norm, normalize, scale, sub, type Vec3 } from './vec';
import { invertMatrix, matVec } from './linalg';
import { sgp4, twoline2satrec, type Sgp4Record } from './sgp4';

/** Earth rotation rate, rad/s (used by the transport-theorem correction). */
export const EARTH_ROTATION_RAD_S = 7.292115e-5;
/** Earth gravitational parameter, km^3/s^2. */
export const MU_EARTH_KM3_S2 = 398600.4418;

export interface RtnBasis {
  radial: Vec3;
  transverse: Vec3;
  normal: Vec3;
}

export interface RelativeRtnState {
  /** Relative position expressed in RTN, km. */
  deltaR: Vec3;
  /** Relative velocity in the rotating RTN frame (transport theorem), km/s. */
  deltaV: Vec3;
}

export interface BPlaneProjection {
  xiKm: number;
  zetaKm: number;
  missKm: number;
  /** Projected [cxx, cxz, czz] covariance, km^2. */
  covariance: [number, number, number];
  majorSigmaKm: number;
  minorSigmaKm: number;
  angleRad: number;
}

export interface TcaResult {
  tcaS: number;
  missKm: number;
  relativeVelocityKmS: Vec3;
  iterations: number;
}

export interface CwAvoidanceBurn {
  leadS: number;
  deltaVKms: Vec3;
  deltaVMagnitudeKms: number;
  missBeforeKm: number;
  missAfterKm: number;
  probabilityBefore: number;
  probabilityAfter: number;
}

/** Instantaneous orthonormal RTN basis: R = r/|r|, N = r x v, T = N x R. */
export function rtnBasis(r: Vec3, v: Vec3): RtnBasis {
  const radial = normalize(r);
  const normal = normalize(cross(r, v));
  const transverse = cross(normal, radial);
  return { radial, transverse, normal };
}

/** Express an ECI vector in the RTN frame. */
export function eciToRtn(basis: RtnBasis, vector: Vec3): Vec3 {
  return [dot(vector, basis.radial), dot(vector, basis.transverse), dot(vector, basis.normal)];
}

/**
 * Relative state in the rotating RTN frame using the transport theorem:
 * dv_RTN = Q (dv_ECI - omega x dr_ECI), with omega the Earth rotation vector.
 */
export function relativeRtnState(
  r: Vec3,
  v: Vec3,
  deltaREci: Vec3,
  deltaVEci: Vec3,
  omegaRadS: number = EARTH_ROTATION_RAD_S,
): RelativeRtnState {
  const basis = rtnBasis(r, v);
  // omega = (0, 0, omega) in ECI, so omega x dr = (-omega*dy, omega*dx, 0).
  const transported: Vec3 = [
    deltaVEci[0] + omegaRadS * deltaREci[1],
    deltaVEci[1] - omegaRadS * deltaREci[0],
    deltaVEci[2],
  ];
  return { deltaR: eciToRtn(basis, deltaREci), deltaV: eciToRtn(basis, transported) };
}

export type RtnPropagator = (timeS: number) => { r: Vec3; v: Vec3 } | null;

/** SGP4/SDP4 propagator from TLE lines, initialized once. */
export function makeSgp4Propagator(line1: string, line2: string): RtnPropagator {
  let record: Sgp4Record;
  try {
    record = twoline2satrec(line1, line2);
  } catch {
    return () => null;
  }
  return (timeS: number) => {
    const result = sgp4(record, timeS / 60);
    if ('error' in result) return null;
    return { r: [result.position.x, result.position.y, result.position.z], v: [result.velocity.x, result.velocity.y, result.velocity.z] };
  };
}

/** Brent root finding on [lo, hi] for a bracketed continuous function. */
export function brentRoot(
  f: (x: number) => number,
  lo: number,
  hi: number,
  tolerance = 1e-6,
  maxIterations = 80,
): { root: number; fRoot: number; iterations: number } {
  let a = lo;
  let b = hi;
  let fa = f(a);
  let fb = f(b);
  if (fa * fb > 0) return { root: fa === 0 ? a : fb === 0 ? b : Number.NaN, fRoot: fa === 0 ? fa : fb, iterations: 0 };
  if (Math.abs(fa) < Math.abs(fb)) {
    [a, b] = [b, a];
    [fa, fb] = [fb, fa];
  }
  let c = a;
  let fc = fa;
  let d = b - a;
  let e = d;
  for (let iteration = 1; iteration <= maxIterations; iteration++) {
    if (Math.abs(fb) < tolerance || Math.abs(b - a) < tolerance) {
      return { root: b, fRoot: fb, iterations: iteration };
    }
    if (fb * fc > 0) {
      c = a;
      fc = fa;
      d = b - a;
      e = d;
    }
    if (Math.abs(fc) < Math.abs(fb)) {
      a = b;
      b = c;
      c = a;
      fa = fb;
      fb = fc;
      fc = fa;
    }
    const tol = 1e-12 * Math.abs(b) + tolerance;
    const m = 0.5 * (c - b);
    if (Math.abs(m) <= tol) return { root: b, fRoot: fb, iterations: iteration };
    if (Math.abs(e) >= tol && Math.abs(fa) > Math.abs(fb)) {
      const s = fb / fa;
      let p: number;
      let q: number;
      if (a === c) {
        p = 2 * m * s;
        q = 1 - s;
      } else {
        const qa = fa / fc;
        const r = fb / fc;
        p = s * (2 * m * qa * (qa - r) - (b - a) * (r - 1));
        q = (qa - 1) * (r - 1) * (s - 1);
      }
      if (p > 0) q = -q;
      p = Math.abs(p);
      if (2 * p < Math.min(3 * m * q - Math.abs(tol * q), Math.abs(e * q))) {
        e = d;
        d = p / q;
      } else {
        d = m;
        e = m;
      }
    } else {
      d = m;
      e = m;
    }
    a = b;
    fa = fb;
    if (Math.abs(d) > tol) b += d;
    else b += m > 0 ? tol : -tol;
    fb = f(b);
  }
  return { root: b, fRoot: fb, iterations: maxIterations };
}

/**
 * Refine TCA between two propagators: the range rate (r . v)/|r| changes sign
 * from negative to positive across the minimum-range epoch. The bracket is
 * found by sampling, then Brent polishes it.
 */
export function refineTca(a: RtnPropagator, b: RtnPropagator, lo: number, hi: number, samples = 64): TcaResult | null {
  const rangeRate = (timeS: number): number => {
    const sa = a(timeS);
    const sb = b(timeS);
    if (!sa || !sb) return Number.NaN;
    const dr = sub(sa.r, sb.r);
    const dv = sub(sa.v, sb.v);
    const range = norm(dr);
    return range > 1e-12 ? dot(dr, dv) / range : 0;
  };
  const step = (hi - lo) / samples;
  let bracketLo = Number.NaN;
  let bracketHi = Number.NaN;
  let previous = rangeRate(lo);
  for (let index = 1; index <= samples; index++) {
    const timeS = lo + index * step;
    const value = rangeRate(timeS);
    if (Number.isFinite(previous) && Number.isFinite(value) && previous < 0 && value >= 0) {
      bracketLo = timeS - step;
      bracketHi = timeS;
      break;
    }
    previous = value;
  }
  if (!Number.isFinite(bracketLo)) return null;
  const found = brentRoot(rangeRate, bracketLo, bracketHi, 1e-9);
  if (!Number.isFinite(found.root)) return null;
  const sa = a(found.root);
  const sb = b(found.root);
  if (!sa || !sb) return null;
  const dr = sub(sb.r, sa.r);
  return { tcaS: found.root, missKm: norm(dr), relativeVelocityKmS: sub(sb.v, sa.v), iterations: found.iterations };
}

/** Gauss-Legendre nodes and weights on [-1, 1] via Newton on Legendre P_n. */
export function gaussLegendre(n: number): { nodes: number[]; weights: number[] } {
  const nodes = new Array<number>(n).fill(0);
  const weights = new Array<number>(n).fill(0);
  for (let i = 0; i < n; i++) {
    let x = Math.cos((Math.PI * (i + 0.75)) / (n + 0.5));
    for (let iteration = 0; iteration < 20; iteration++) {
      let p0 = 1;
      let p1 = x;
      for (let k = 2; k <= n; k++) {
        const p2 = ((2 * k - 1) * x * p1 - (k - 1) * p0) / k;
        p0 = p1;
        p1 = p2;
      }
      const derivative = (n * (x * p1 - p0)) / (x * x - 1);
      const next = x - p1 / derivative;
      if (Math.abs(next - x) < 1e-15) {
        x = next;
        break;
      }
      x = next;
    }
    let p0 = 1;
    let p1 = x;
    for (let k = 2; k <= n; k++) {
      const p2 = ((2 * k - 1) * x * p1 - (k - 1) * p0) / k;
      p0 = p1;
      p1 = p2;
    }
    const derivative = (n * (x * p1 - p0)) / (x * x - 1);
    nodes[i] = x;
    weights[i] = 2 / ((1 - x * x) * derivative * derivative);
  }
  return { nodes, weights };
}

const QUADRATURE_ORDER = 32;
let quadratureCache: { nodes: number[]; weights: number[] } | null = null;
const quadrature = (): { nodes: number[]; weights: number[] } => {
  if (!quadratureCache) quadratureCache = gaussLegendre(QUADRATURE_ORDER);
  return quadratureCache;
};

/**
 * Collision probability: 2D Gaussian mass inside the hard-body disk,
 * integrated in polar coordinates with Gauss-Legendre quadrature.
 */
export function collisionProbability(
  xiKm: number,
  zetaKm: number,
  covariance: [number, number, number],
  hardBodyKm: number,
): number {
  const [cxx, cxz, czz] = covariance;
  const determinant = cxx * czz - cxz * cxz;
  if (!(determinant > 0) || hardBodyKm <= 0) return 0;
  const inv = [czz / determinant, -cxz / determinant, cxx / determinant];
  const density = (x: number, z: number): number => {
    const dx = x - xiKm;
    const dz = z - zetaKm;
    const quadratic = inv[0] * dx * dx + 2 * inv[1] * dx * dz + inv[2] * dz * dz;
    return Math.exp(-0.5 * quadratic) / (2 * Math.PI * Math.sqrt(determinant));
  };
  const { nodes, weights } = quadrature();
  let total = 0;
  // Radial map [0, R] and angular map [0, 2pi]; the Jacobian is rho.
  for (let i = 0; i < nodes.length; i++) {
    const rho = 0.5 * hardBodyKm * (nodes[i] + 1);
    const wr = 0.5 * hardBodyKm * weights[i];
    for (let j = 0; j < nodes.length; j++) {
      const phi = Math.PI * (nodes[j] + 1);
      const w = wr * Math.PI * weights[j] * rho;
      total += w * density(rho * Math.cos(phi), rho * Math.sin(phi));
    }
  }
  return total;
}

/**
 * Project the combined 3x3 ECI covariance onto the B-plane perpendicular to
 * the relative velocity and return the encounter geometry.
 */
export function projectBPlane(
  relativePositionKm: Vec3,
  relativeVelocityKmS: Vec3,
  covarianceAKm2: number[][],
  covarianceBKm2: number[][],
): BPlaneProjection {
  const speed = norm(relativeVelocityKmS);
  const velocityHat = speed > 1e-9 ? scale(relativeVelocityKmS, 1 / speed) : normalize(relativePositionKm);
  let xiAxis = normalize(cross(relativePositionKm, relativeVelocityKmS));
  if (norm(xiAxis) < 1e-9) {
    const fallback: Vec3 = Math.abs(velocityHat[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0];
    xiAxis = normalize(cross(velocityHat, fallback));
  }
  const zetaAxis = normalize(cross(velocityHat, xiAxis));
  const missPerp = sub(relativePositionKm, scale(velocityHat, dot(relativePositionKm, velocityHat)));
  const xiKm = dot(missPerp, xiAxis);
  const zetaKm = dot(missPerp, zetaAxis);
  const combined = Array.from({ length: 3 }, (_, i) =>
    Array.from({ length: 3 }, (_, j) => covarianceAKm2[i][j] + covarianceBKm2[i][j]),
  );
  const project = (axis: Vec3): Vec3 => [
    axis[0] * combined[0][0] + axis[1] * combined[1][0] + axis[2] * combined[2][0],
    axis[0] * combined[0][1] + axis[1] * combined[1][1] + axis[2] * combined[2][1],
    axis[0] * combined[0][2] + axis[1] * combined[1][2] + axis[2] * combined[2][2],
  ];
  const rowXi = project(xiAxis);
  const rowZeta = project(zetaAxis);
  const cxx = dot(rowXi, xiAxis);
  const cxz = dot(rowXi, zetaAxis);
  const czz = dot(rowZeta, zetaAxis);
  const trace = cxx + czz;
  const discriminant = Math.sqrt(Math.max(0, ((cxx - czz) / 2) ** 2 + cxz ** 2));
  return {
    xiKm,
    zetaKm,
    missKm: norm(missPerp),
    covariance: [cxx, cxz, czz],
    majorSigmaKm: Math.sqrt(Math.max(trace / 2 + discriminant, 0)),
    minorSigmaKm: Math.sqrt(Math.max(trace / 2 - discriminant, 0)),
    angleRad: 0.5 * Math.atan2(2 * cxz, cxx - czz),
  };
}

/** Diagonal RTN 1-sigma -> ECI 3x3 covariance. */
export function covarianceEciKm2(sigmaRtnKm: Vec3, r: Vec3, v: Vec3): number[][] {
  const basis = rtnBasis(r, v);
  const axes = [basis.radial, basis.transverse, basis.normal];
  return Array.from({ length: 3 }, (_, i) =>
    Array.from({ length: 3 }, (_, j) => {
      let value = 0;
      for (let axis = 0; axis < 3; axis++) value += axes[axis][i] * sigmaRtnKm[axis] * sigmaRtnKm[axis] * axes[axis][j];
      return value;
    }),
  );
}

/** Clohessy-Wiltshire state transition matrix (RTN, circular orbit). */
export function cwStateTransition(dtS: number, meanMotionRadS: number): number[][] {
  const n = meanMotionRadS;
  const nt = n * dtS;
  const c = Math.cos(nt);
  const s = Math.sin(nt);
  return [
    [4 - 3 * c, 0, 0, s / n, (2 * (1 - c)) / n, 0],
    [6 * (s - nt), 1, 0, (-2 * (1 - c)) / n, (4 * s - 3 * nt) / n, 0],
    [0, 0, c, 0, 0, s / n],
    [3 * n * s, 0, 0, c, 2 * s, 0],
    [6 * n * (c - 1), 0, 0, -2 * s, 4 * c - 3, 0],
    [0, 0, -n * s, 0, 0, c],
  ];
}

/**
 * Minimum-delta-v impulsive CAM: a burn at `leadS` before TCA changes the
 * TCA position by Phi_rv * deltaV. The minimum-norm impulse that pushes the
 * miss vector outward to `targetMissKm` is Phi_rv^+ * deltaMiss.
 */
export function planCwAvoidance(
  relativePositionKm: Vec3,
  relativeVelocityKmS: Vec3,
  meanMotionRadS: number,
  leadS: number,
  targetMissKm: number,
  covariance: [number, number, number] = [1, 0, 1],
  hardBodyKm = 0.01,
): CwAvoidanceBurn {
  const stm = cwStateTransition(leadS, meanMotionRadS);
  const phiRr = stm.slice(0, 3).map((row) => row.slice(0, 3));
  const phiRv = stm.slice(0, 3).map((row) => row.slice(3, 6));
  const state = [relativePositionKm[0], relativePositionKm[1], relativePositionKm[2], relativeVelocityKmS[0], relativeVelocityKmS[1], relativeVelocityKmS[2]];
  const missBeforeVec = matVec(phiRr, state.slice(0, 3)).map((value, index) => value + matVec(phiRv, state.slice(3, 6))[index]);
  const missBeforeKm = Math.hypot(...missBeforeVec);
  // Sensitivity of the TCA miss vector to an impulsive RTN burn:
  // delta_miss = Phi_rv * delta_v, a 3x3 map.
  const gram = [0, 1, 2].map((i) => [0, 1, 2].map((j) => phiRv[i].reduce((sum, value, k) => sum + value * phiRv[j][k], 0)));
  const gramInverse = invertMatrix(gram) ?? [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  const desiredShift: Vec3 = missBeforeKm >= targetMissKm
    ? [0, 0, 0]
    : scale([missBeforeVec[0], missBeforeVec[1], missBeforeVec[2]], (targetMissKm - missBeforeKm) / Math.max(missBeforeKm, 1e-9));
  // Minimum-norm impulse: dv = Phi_rv^T (Phi_rv Phi_rv^T)^-1 d.
  const lambda = matVec(gramInverse, desiredShift);
  const deltaV: Vec3 = [
    phiRv[0][0] * lambda[0] + phiRv[1][0] * lambda[1] + phiRv[2][0] * lambda[2],
    phiRv[0][1] * lambda[0] + phiRv[1][1] * lambda[1] + phiRv[2][1] * lambda[2],
    phiRv[0][2] * lambda[0] + phiRv[1][2] * lambda[1] + phiRv[2][2] * lambda[2],
  ];
  const missAfterVec = missBeforeVec.map((value, index) => value + phiRv[index][0] * deltaV[0] + phiRv[index][1] * deltaV[1] + phiRv[index][2] * deltaV[2]);
  const missAfterKm = Math.hypot(...missAfterVec);
  return {
    leadS,
    deltaVKms: deltaV,
    deltaVMagnitudeKms: norm(deltaV),
    missBeforeKm,
    missAfterKm,
    probabilityBefore: collisionProbability(missBeforeVec[2], missBeforeVec[0], covariance, hardBodyKm),
    probabilityAfter: collisionProbability(missAfterVec[2], missAfterVec[0], covariance, hardBodyKm),
  };
}
