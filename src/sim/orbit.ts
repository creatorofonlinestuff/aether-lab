import { DEG, J2, MU_EARTH, R_EARTH, TWO_PI } from './constants';
import { meanFromEccentric, normalizeAngle, solveKepler, trueFromEccentric } from './kepler';
import { clamp, cross, dot, norm, scale, sub, type Vec3 } from './vec';

export interface Orbit {
  a: number;
  e: number;
  i: number;
  raan: number;
  argp: number;
  M: number;
  epoch: number;
}

export interface OrbitOptions {
  j2?: boolean;
  drag?: boolean;
}

export interface StateVector {
  r: Vec3;
  v: Vec3;
}

export const orbitalPeriod = (a: number, mu = MU_EARTH): number => TWO_PI * Math.sqrt((a * a * a) / mu);
export const meanMotion = (a: number, mu = MU_EARTH): number => Math.sqrt(mu / (a * a * a));

export function j2Rates(orbit: Orbit) {
  const p = orbit.a * (1 - orbit.e * orbit.e);
  const n = meanMotion(orbit.a);
  const factor = 1.5 * J2 * n * (R_EARTH / p) ** 2;
  const raanDot = -factor * Math.cos(orbit.i);
  const argpDot = 0.5 * factor * (5 * Math.cos(orbit.i) ** 2 - 1);
  return { raanDot, argpDot };
}

/** Semi-major axis decay rate in km/s from exponential upper atmosphere drag. */
export function dragDecayRate(a: number): number {
  const altitude = a - R_EARTH;
  if (altitude < 120) return 4e-5;
  const scaleHeight = 60 + Math.max(0, Math.min(1, (altitude - 200) / 800)) * 90;
  return 3.2e-5 * Math.exp(-(altitude - 250) / scaleHeight);
}

/** Propagate classical elements to absolute simulation time t (seconds). */
export function elementsAtTime(orbit: Orbit, t: number, options: OrbitOptions = {}): Orbit {
  const dt = t - orbit.epoch;
  let { a, e, i, raan, argp, M } = orbit;
  const n0 = meanMotion(a);
  if (options.j2) {
    const { raanDot, argpDot } = j2Rates(orbit);
    raan = normalizeAngle(raan + raanDot * dt);
    argp = normalizeAngle(argp + argpDot * dt);
  }
  if (options.drag) {
    a = a * Math.exp(-dragDecayRate(a) * dt);
  }
  M = normalizeAngle(M + n0 * dt);
  return { a, e, i, raan, argp, M, epoch: t };
}

/** Position and velocity in ECI (km, km/s) from classical elements. */
export function stateFromElements(orbit: Orbit, mu = MU_EARTH): StateVector {
  const { a, e, i, raan, argp } = orbit;
  const E = solveKepler(orbit.M, e);
  const nu = trueFromEccentric(E, e);
  const p = a * (1 - e * e);
  const r = p / (1 + e * Math.cos(nu));
  const sqrtMuP = Math.sqrt(mu / p);

  const cosNu = Math.cos(nu);
  const sinNu = Math.sin(nu);
  const rPerifocal: Vec3 = [r * cosNu, r * sinNu, 0];
  const vPerifocal: Vec3 = [-sqrtMuP * sinNu, sqrtMuP * (e + cosNu), 0];

  const cO = Math.cos(raan);
  const sO = Math.sin(raan);
  const cI = Math.cos(i);
  const sI = Math.sin(i);
  const cW = Math.cos(argp);
  const sW = Math.sin(argp);

  const rotate = (v: Vec3): Vec3 => {
    const x1 = v[0] * cW - v[1] * sW;
    const y1 = v[0] * sW + v[1] * cW;
    return [
      x1 * cO - y1 * cI * sO,
      x1 * sO + y1 * cI * cO,
      y1 * sI,
    ];
  };

  return { r: rotate(rPerifocal), v: rotate(vPerifocal) };
}

/** Convert a Cartesian state into classical orbital elements. */
export function stateToElements(r: Vec3, v: Vec3, epoch = 0, mu = MU_EARTH): Orbit {
  const rMag = norm(r);
  const vMag = norm(v);
  const h = cross(r, v);
  const hMag = norm(h);
  const n = cross([0, 0, 1], h);
  const nMag = norm(n);
  const eVecAlt = sub(scale(cross(v, h), 1 / mu), scale(r, 1 / rMag));
  const e = Math.min(norm(eVecAlt), 0.999);
  const energy = (vMag * vMag) / 2 - mu / rMag;
  const a = -mu / (2 * energy);

  const i = Math.acos(clamp(h[2] / hMag, -1, 1));
  let raan = 0;
  let argp = 0;

  if (nMag > 1e-9) {
    raan = Math.atan2(n[1], n[0]);
    const nuArg = clamp(dot(n, eVecAlt) / (nMag * Math.max(e, 1e-9)), -1, 1);
    argp = Math.acos(nuArg);
    if (eVecAlt[2] < 0) argp = TWO_PI - argp;
  } else {
    argp = Math.atan2(eVecAlt[1], eVecAlt[0]);
  }

  const nu = Math.atan2(dot(cross(eVecAlt, r), h) / hMag, dot(eVecAlt, r));
  const E = Math.atan2(Math.sqrt(1 - e * e) * Math.sin(nu), e + Math.cos(nu));
  const M = meanFromEccentric(E, e);

  return {
    a: isFinite(a) && a > 0 ? a : R_EARTH + 200,
    e,
    i,
    raan: normalizeAngle(raan),
    argp: normalizeAngle(argp),
    M,
    epoch,
  };
}

/** Sample the full ellipse of an orbit in ECI for rendering. */
export function sampleOrbitPath(orbit: Orbit, samples = 180): Vec3[] {
  const points: Vec3[] = [];
  const p = orbit.a * (1 - orbit.e * orbit.e);
  const { i, raan, argp } = orbit;
  const cO = Math.cos(raan);
  const sO = Math.sin(raan);
  const cI = Math.cos(i);
  const sI = Math.sin(i);
  const cW = Math.cos(argp);
  const sW = Math.sin(argp);
  for (let k = 0; k <= samples; k++) {
    const nu = (k / samples) * TWO_PI;
    const r = p / (1 + orbit.e * Math.cos(nu));
    const x1 = r * Math.cos(nu) * cW - r * Math.sin(nu) * sW;
    const y1 = r * Math.cos(nu) * sW + r * Math.sin(nu) * cW;
    points.push([x1 * cO - y1 * cI * sO, x1 * sO + y1 * cI * cO, y1 * sI]);
  }
  return points;
}

/** Convert ECI to Earth-fixed frame at simulation time t. */
export function eciToEcef(p: Vec3, t: number, rotationRate = 7.2921159e-5): Vec3 {
  const theta = rotationRate * t;
  const c = Math.cos(theta);
  const s = Math.sin(theta);
  return [p[0] * c + p[1] * s, -p[0] * s + p[1] * c, p[2]];
}

export function ecefToEci(p: Vec3, t: number, rotationRate = 7.2921159e-5): Vec3 {
  const theta = rotationRate * t;
  const c = Math.cos(theta);
  const s = Math.sin(theta);
  return [p[0] * c - p[1] * s, p[0] * s + p[1] * c, p[2]];
}

export function apogeePerigee(a: number, e: number): { apogee: number; perigee: number } {
  return { apogee: a * (1 + e) - R_EARTH, perigee: a * (1 - e) - R_EARTH };
}

export function altitudeAt(r: Vec3): number {
  return norm(r) - R_EARTH;
}

export function velocityFromVisViva(rMag: number, a: number, mu = MU_EARTH): number {
  return Math.sqrt(mu * (2 / rMag - 1 / a));
}

export const degToRad = (d: number) => d * DEG;
