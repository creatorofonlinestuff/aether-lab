import { json2satrec, sgp4, twoline2satrec, type SatRec } from 'satellite.js';
import { MU_EARTH } from './constants';
import { elementsAtTime, stateFromElements, stateToElements, type Orbit } from './orbit';
import { solveLambertAll } from './multiRevLambert';
import type { Vec3 } from './poweredDescent6dof';

/**
 * Conjunction screening and collision-probability assessment.
 *
 * Objects with TLE/OMM data are propagated with Vallado SGP4/SDP4 (via
 * satellite.js); element-only objects fall back to Kepler + J2. TCA is refined
 * by golden section on the exact propagators. The encounter geometry is
 * projected onto the B-plane and Pc is integrated over the hard-body disk with
 * the combined anisotropic covariance.
 */
export interface ConjunctionObject {
  id: string;
  name: string;
  orbit?: Orbit;
  /** NORAD TLE lines for SGP4/SDP4. */
  line1?: string;
  line2?: string;
  /** OMM JSON (Orbit Mean-Elements Message) as an alternative to TLE. */
  omm?: Record<string, unknown>;
  /** 1-sigma RTN position uncertainty (km). Defaults to [0.1, 0.5, 0.1]. */
  covarianceKm?: Vec3;
  /** Optional mass for the avoidance-burn propellant estimate. */
  massKg?: number;
  ispS?: number;
}

export interface ConjunctionOptions {
  horizonS?: number;
  samples?: number;
  /** Report events closer than this (km). */
  thresholdKm?: number;
  /** Combined hard-body radius (km). */
  hardBodyKm?: number;
  /** Isotropic fallback sigma when an object carries no RTN covariance (km). */
  positionSigmaKm?: number;
  j2?: boolean;
}

export interface BPlaneGeometry {
  /** Miss vector components in the B-plane (km). */
  xiKm: number;
  zetaKm: number;
  missKm: number;
  /** Combined covariance projected onto the B-plane: [Cxx, Cxz, Czz] (km^2). */
  covariance: [number, number, number];
  /** 1-sigma principal axes (km) and orientation of the covariance ellipse. */
  majorSigmaKm: number;
  minorSigmaKm: number;
  angleRad: number;
  hardBodyKm: number;
  /** Probability of collision from the Alfano/Foster integral over the HBR disk. */
  probability: number;
}

export interface ConjunctionEvent {
  primaryId: string;
  secondaryId: string;
  primaryName: string;
  secondaryName: string;
  /** Time of closest approach since epoch (s). */
  tcaS: number;
  missKm: number;
  relativeVelocityKmS: number;
  /** 2D-Gaussian probability of collision (B-plane, anisotropic covariance). */
  probability: number;
  hardBodyKm: number;
  bPlane: BPlaneGeometry;
  /** True when both objects were propagated with SGP4/SDP4. */
  sgp4: boolean;
}

export interface AvoidanceBurnResult {
  orbit: Orbit;
  deltaVKmS: number;
  propellantKg: number;
  burnTimeS: number;
}

export type Propagator = (timeS: number) => { r: Vec3; v: Vec3 };

const clamp = (value: number, lo: number, hi: number): number => Math.min(hi, Math.max(lo, value));

const subtract = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const dot = (a: Vec3, b: Vec3): number => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a: Vec3, b: Vec3): Vec3 => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
const unit = (a: Vec3): Vec3 => {
  const n = Math.hypot(a[0], a[1], a[2]);
  return n > 1e-12 ? [a[0] / n, a[1] / n, a[2] / n] : [0, 0, 1];
};
const distance = (a: Vec3, b: Vec3): number => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);

/** Build an SGP4/SDP4 propagator from TLE or OMM data. */
export function makeSgp4Propagator(line1: string, line2: string, omm?: Record<string, unknown>): Propagator | null {
  let satrec: SatRec | null = null;
  try {
    satrec = omm ? json2satrec(omm as never, 'i') : twoline2satrec(line1, line2);
  } catch {
    satrec = null;
  }
  if (!satrec) return null;
  const record = satrec;
  return (timeS: number) => {
    const result = sgp4(record, timeS / 60);
    if (!result || !result.position || typeof result.position === 'boolean') return { r: [0, 0, 0], v: [0, 0, 0] };
    const position = result.position;
    const velocity = result.velocity;
    return {
      r: [position.x, position.y, position.z],
      v: velocity && typeof velocity !== 'boolean' ? [velocity.x, velocity.y, velocity.z] : [0, 0, 0],
    };
  };
}

/** Kepler + J2 fallback propagator for element-only objects. */
export function makeKeplerPropagator(orbit: Orbit, j2 = true): Propagator {
  return (timeS: number) => {
    const drifted = elementsAtTime(orbit, timeS, { j2 });
    const state = stateFromElements(drifted);
    return { r: state.r as Vec3, v: state.v as Vec3 };
  };
}

/** Choose the highest-fidelity propagator available for an object. */
export function makePropagator(object: ConjunctionObject, j2 = true): Propagator | null {
  if (object.line1 && object.line2) {
    const sgp4Propagator = makeSgp4Propagator(object.line1, object.line2, object.omm);
    if (sgp4Propagator) return sgp4Propagator;
  } else if (object.omm) {
    const sgp4Propagator = makeSgp4Propagator('', '', object.omm);
    if (sgp4Propagator) return sgp4Propagator;
  }
  if (object.orbit) return makeKeplerPropagator(object.orbit, j2);
  return null;
}

/** RTN basis (radial, transverse, normal) at a state. */
export function rtnBasis(r: Vec3, v: Vec3): { radial: Vec3; transverse: Vec3; normal: Vec3 } {
  const radial = unit(r);
  const normal = unit(cross(r, v));
  const transverse = cross(normal, radial);
  return { radial, transverse, normal };
}

/** Rotate diagonal RTN 1-sigma uncertainties into an ECI 3x3 covariance. */
export function covarianceEciKm2(sigmaRtnKm: Vec3, r: Vec3, v: Vec3): number[][] {
  const { radial, transverse, normal } = rtnBasis(r, v);
  const basis = [radial, transverse, normal];
  const sigma = [sigmaRtnKm[0], sigmaRtnKm[1], sigmaRtnKm[2]];
  return Array.from({ length: 3 }, (_, i) =>
    Array.from({ length: 3 }, (_, j) => {
      let value = 0;
      for (let axis = 0; axis < 3; axis++) value += basis[axis][i] * sigma[axis] * sigma[axis] * basis[axis][j];
      return value;
    }),
  );
}

/** 2D Gaussian probability mass inside a hard-body disk. */
export function alfanoProbability(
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
  // Midpoint integration over the hard-body disk. The Gaussian is smooth and
  // nearly flat across a small HBR, so a 48x48 grid is well inside the Monte
  // Carlo validation tolerance.
  const cells = 48;
  const step = (2 * hardBodyKm) / cells;
  let total = 0;
  for (let i = 0; i < cells; i++) {
    const x = -hardBodyKm + (i + 0.5) * step;
    for (let j = 0; j < cells; j++) {
      const z = -hardBodyKm + (j + 0.5) * step;
      if (x * x + z * z > hardBodyKm * hardBodyKm) continue;
      total += density(x, z) * step * step;
    }
  }
  return total;
}

/**
 * B-plane encounter geometry from relative position/velocity and RTN
 * covariances. The B-plane is spanned by `xi = (r_rel x v_rel)/|...|` and
 * `zeta = v_hat x xi`, so the miss vector and both covariance ellipses are
 * projected onto the plane perpendicular to the relative velocity.
 */
export function bPlaneEncounter(
  relativePositionKm: Vec3,
  relativeVelocityKmS: Vec3,
  primaryCovarianceKm: Vec3,
  secondaryCovarianceKm: Vec3,
  hardBodyKm: number,
  primaryState?: { r: Vec3; v: Vec3 },
  secondaryState?: { r: Vec3; v: Vec3 },
): BPlaneGeometry {
  const relativeSpeed = Math.hypot(relativeVelocityKmS[0], relativeVelocityKmS[1], relativeVelocityKmS[2]);
  // A co-moving pair has no defined B-plane from the relative velocity; use the
  // line of sight as the encounter direction so Pc remains meaningful.
  const velocityHat = relativeSpeed > 1e-9 ? unit(relativeVelocityKmS) : unit(relativePositionKm);
  let xiAxis = unit(cross(relativePositionKm, relativeVelocityKmS));
  const zetaProbe = cross(velocityHat, xiAxis);
  if (Math.hypot(zetaProbe[0], zetaProbe[1], zetaProbe[2]) < 1e-6) {
    const fallback: Vec3 = Math.abs(velocityHat[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0];
    xiAxis = unit(cross(velocityHat, fallback));
  }
  const zetaAxis = unit(cross(velocityHat, xiAxis));
  const missPerp = subtract(relativePositionKm, velocityHat.map((component) => component * dot(relativePositionKm, velocityHat)) as Vec3);
  const xiKm = dot(missPerp, xiAxis);
  const zetaKm = dot(missPerp, zetaAxis);
  const missKm = Math.hypot(missPerp[0], missPerp[1], missPerp[2]);
  const covarianceOf = (sigmas: Vec3, state?: { r: Vec3; v: Vec3 }): number[][] => {
    if (!state) {
      const sigma = (sigmas[0] + sigmas[1] + sigmas[2]) / 3;
      return [[sigma * sigma, 0, 0], [0, sigma * sigma, 0], [0, 0, sigma * sigma]];
    }
    return covarianceEciKm2(sigmas, state.r, state.v);
  };
  const primary = covarianceOf(primaryCovarianceKm, primaryState);
  const secondary = covarianceOf(secondaryCovarianceKm, secondaryState);
  const combined = Array.from({ length: 3 }, (_, i) =>
    Array.from({ length: 3 }, (_, j) => primary[i][j] + secondary[i][j]),
  );
  const axes = [xiAxis, zetaAxis];
  const projected = axes.map((axis) => {
    const row = [0, 1, 2].map((i) => axis[0] * combined[0][i] + axis[1] * combined[1][i] + axis[2] * combined[2][i]);
    return row;
  });
  const cxx = dot(projected[0] as Vec3, xiAxis);
  const cxz = dot(projected[0] as Vec3, zetaAxis);
  const czz = dot(projected[1] as Vec3, zetaAxis);
  const covariance2: [number, number, number] = [cxx, cxz, czz];
  const trace = covariance2[0] + covariance2[2];
  const discriminant = Math.sqrt(Math.max(0, ((covariance2[0] - covariance2[2]) / 2) ** 2 + covariance2[1] ** 2));
  const majorSigmaKm = Math.sqrt(Math.max(trace / 2 + discriminant, 0));
  const minorSigmaKm = Math.sqrt(Math.max(trace / 2 - discriminant, 0));
  const angleRad = 0.5 * Math.atan2(2 * covariance2[1], covariance2[0] - covariance2[2]);
  return {
    xiKm,
    zetaKm,
    missKm,
    covariance: covariance2,
    majorSigmaKm,
    minorSigmaKm,
    angleRad,
    hardBodyKm,
    probability: alfanoProbability(xiKm, zetaKm, covariance2, hardBodyKm),
  };
}

function goldenMinimum(
  fn: (timeS: number) => number,
  lo: number,
  hi: number,
  iterations = 28,
): { timeS: number; value: number } {
  const phi = (Math.sqrt(5) - 1) / 2;
  let a = lo;
  let b = hi;
  let c = b - phi * (b - a);
  let d = a + phi * (b - a);
  let fc = fn(c);
  let fd = fn(d);
  for (let i = 0; i < iterations; i++) {
    if (fc < fd) {
      b = d;
      d = c;
      fd = fc;
      c = b - phi * (b - a);
      fc = fn(c);
    } else {
      a = c;
      c = d;
      fc = fd;
      d = a + phi * (b - a);
      fd = fn(d);
    }
  }
  return fc < fd ? { timeS: c, value: fc } : { timeS: d, value: fd };
}

/** Screen every pair of objects and return the sorted close approaches. */
export function screenConjunctions(objects: ConjunctionObject[], options: ConjunctionOptions = {}): ConjunctionEvent[] {
  if (objects.length < 2) return [];
  const horizonS = options.horizonS ?? 5400;
  const samples = Math.max(8, options.samples ?? 180);
  const thresholdKm = options.thresholdKm ?? 5;
  const hardBodyKm = options.hardBodyKm ?? 0.01;
  const fallbackSigmaKm = options.positionSigmaKm ?? 0.5;
  const j2 = options.j2 ?? true;
  const dt = horizonS / (samples - 1);
  const times = Array.from({ length: samples }, (_, index) => index * dt);
  const propagators = objects.map((object) => makePropagator(object, j2));
  const states = objects.map((_, index) => times.map((timeS) => propagators[index]?.(timeS) ?? { r: [0, 0, 0] as Vec3, v: [0, 0, 0] as Vec3 }));
  const events: ConjunctionEvent[] = [];
  const maxRelativeSpeed = 20;
  const rangeGate = thresholdKm + maxRelativeSpeed * dt;

  for (let a = 0; a < objects.length; a++) {
    if (!propagators[a]) continue;
    for (let b = a + 1; b < objects.length; b++) {
      if (!propagators[b]) continue;
      let bestIndex = -1;
      let bestDistance = Number.POSITIVE_INFINITY;
      for (let index = 0; index < samples; index++) {
        const gap = distance(states[a][index].r, states[b][index].r);
        if (gap < bestDistance) {
          bestDistance = gap;
          bestIndex = index;
        }
      }
      if (bestIndex < 0 || bestDistance > rangeGate) continue;
      const lo = times[Math.max(0, bestIndex - 1)];
      const hi = times[Math.min(samples - 1, bestIndex + 1)];
      if (!(hi > lo)) continue;
      const refined = goldenMinimum(
        (timeS) => distance(propagators[a]!(timeS).r, propagators[b]!(timeS).r),
        lo,
        hi,
      );
      if (refined.value > thresholdKm) continue;
      const stateA = propagators[a]!(refined.timeS);
      const stateB = propagators[b]!(refined.timeS);
      const relativeVelocity = subtract(stateA.v, stateB.v);
      const bPlane = bPlaneEncounter(
        subtract(stateA.r, stateB.r),
        relativeVelocity,
        objects[a].covarianceKm ?? [fallbackSigmaKm, fallbackSigmaKm, fallbackSigmaKm],
        objects[b].covarianceKm ?? [fallbackSigmaKm, fallbackSigmaKm, fallbackSigmaKm],
        hardBodyKm,
        stateA,
        stateB,
      );
      events.push({
        primaryId: objects[a].id,
        secondaryId: objects[b].id,
        primaryName: objects[a].name,
        secondaryName: objects[b].name,
        tcaS: refined.timeS,
        missKm: refined.value,
        relativeVelocityKmS: Math.hypot(relativeVelocity[0], relativeVelocity[1], relativeVelocity[2]),
        probability: bPlane.probability,
        hardBodyKm,
        bPlane,
        sgp4: Boolean((objects[a].line1 && objects[a].line2) || objects[a].omm) && Boolean((objects[b].line1 && objects[b].line2) || objects[b].omm),
      });
    }
  }
  return events.sort((left, right) => left.missKm - right.missKm);
}

/**
 * Impulsive avoidance burn: propagate to the burn epoch, add delta-v along the
 * requested direction and re-fit the osculating elements.
 */
export function applyAvoidanceBurn(
  orbit: Orbit,
  burnTimeS: number,
  deltaVKmS: number,
  direction: 'in-track' | 'radial' | 'cross-track',
  massKg = 1200,
  ispS = 300,
): AvoidanceBurnResult {
  const propagated = elementsAtTime(orbit, burnTimeS, { j2: true });
  const state = stateFromElements(propagated);
  const r = state.r as Vec3;
  const v = state.v as Vec3;
  const { radial, transverse, normal } = rtnBasis(r, v);
  const directionVector = direction === 'radial' ? radial : direction === 'cross-track' ? normal : transverse;
  const burnedVelocity: Vec3 = [
    v[0] + directionVector[0] * deltaVKmS,
    v[1] + directionVector[1] * deltaVKmS,
    v[2] + directionVector[2] * deltaVKmS,
  ];
  const nextOrbit = stateToElements(r, burnedVelocity, burnTimeS, MU_EARTH);
  return { orbit: nextOrbit, deltaVKmS, propellantKg: burnPropellantKg(deltaVKmS, massKg, ispS), burnTimeS };
}

/** Miss distance (km) between two element-only objects at a time. */
export function pairMissKm(a: Orbit, b: Orbit, timeS: number, j2 = true): number {
  const stateA = makeKeplerPropagator(a, j2)(timeS);
  const stateB = makeKeplerPropagator(b, j2)(timeS);
  return distance(stateA.r, stateB.r);
}

/** Closest approach of one pair over a bracket, for before/after burn comparison. */
export function pairTca(a: Orbit, b: Orbit, lo: number, hi: number, j2 = true): { tcaS: number; missKm: number } {
  const refined = goldenMinimum((timeS) => pairMissKm(a, b, timeS, j2), lo, hi);
  return { tcaS: refined.timeS, missKm: refined.value };
}

/** Propellant cost of an impulsive burn (kg). */
export function burnPropellantKg(deltaVKmS: number, massKg: number, ispS: number): number {
  return massKg * (1 - Math.exp(-(deltaVKmS * 1000) / (ispS * 9.80665)));
}

export const clampDeltaV = (value: number): number => clamp(value, 0, 50);

/** Multi-revolution Lambert rendezvous option for a pair of objects. */
export interface RendezvousOption {
  revolutions: number;
  branch: 'left' | 'right';
  departureTimeS: number;
  transferTimeS: number;
  /** Total impulsive cost (km/s): departure + arrival matching. */
  deltaV1KmS: number;
  deltaV2KmS: number;
  totalDeltaVKmS: number;
  arrivalPositionKm: Vec3;
}

/**
 * Rank multi-revolution Lambert transfers from the primary at departure to
 * the secondary at arrival (rendezvous). Covers N = 0..3 revolutions and both
 * short/long-way branches; singular 180-degree geometries are returned only
 * when the solver finds a finite arc.
 */
export function planRendezvous(
  primary: Orbit,
  secondary: Orbit,
  departureTimeS: number,
  transferTimeS: number,
  mu = MU_EARTH,
): RendezvousOption[] {
  if (!(transferTimeS > 0)) return [];
  const start = makeKeplerPropagator(primary, true)(departureTimeS);
  const arrival = makeKeplerPropagator(secondary, true)(departureTimeS + transferTimeS);
  const solutions = solveLambertAll(start.r, arrival.r, transferTimeS, mu, {
    maxRevolutions: 3,
    prograde: true,
  });
  return solutions
    .filter((solution) => solution.v1.every(Number.isFinite) && solution.v2.every(Number.isFinite))
    .map((solution) => {
      const deltaV1KmS = Math.hypot(
        solution.v1[0] - start.v[0],
        solution.v1[1] - start.v[1],
        solution.v1[2] - start.v[2],
      );
      const deltaV2KmS = Math.hypot(
        arrival.v[0] - solution.v2[0],
        arrival.v[1] - solution.v2[1],
        arrival.v[2] - solution.v2[2],
      );
      return {
        revolutions: solution.revolutions,
        branch: solution.branch,
        departureTimeS,
        transferTimeS,
        deltaV1KmS,
        deltaV2KmS,
        totalDeltaVKmS: deltaV1KmS + deltaV2KmS,
        arrivalPositionKm: arrival.r,
      };
    })
    .sort((left, right) => left.totalDeltaVKmS - right.totalDeltaVKmS);
}

export interface CamOption {
  direction: 'in-track' | 'radial' | 'cross-track';
  burnTimeS: number;
  deltaVKmS: number;
  propellantKg: number;
  missKm: number;
  probability: number;
}

export interface CamOptions {
  /** Desired minimum miss distance at TCA (km). */
  targetMissKm?: number;
  massKg?: number;
  ispS?: number;
  hardBodyKm?: number;
  primaryCovarianceKm?: Vec3;
  secondaryCovarianceKm?: Vec3;
}

/**
 * Minimum-delta-v collision avoidance scan over RTN directions and lead times
 * from 0.5 to 3 orbits before TCA. For each direction the smallest impulse that
 * reaches the target miss is kept, then the options are ranked by delta-v.
 */
export function optimizeCam(
  primary: Orbit,
  secondary: Orbit,
  tcaS: number,
  options: CamOptions = {},
): CamOption[] {
  const targetMissKm = options.targetMissKm ?? 1;
  const massKg = options.massKg ?? 1200;
  const ispS = options.ispS ?? 300;
  const hardBodyKm = options.hardBodyKm ?? 0.01;
  const primaryCovariance = options.primaryCovarianceKm ?? [0.1, 0.5, 0.1];
  const secondaryCovariance = options.secondaryCovarianceKm ?? [0.1, 0.5, 0.1];
  const periodS = 2 * Math.PI * Math.sqrt(primary.a ** 3 / MU_EARTH);
  const directions = ['in-track', 'radial', 'cross-track'] as const;
  const results: CamOption[] = [];
  for (const orbitFraction of [0.5, 1, 2, 3]) {
    const burnTimeS = Math.max(0, tcaS - orbitFraction * periodS);
    for (const direction of directions) {
      for (let deltaVKmS = 0.0005; deltaVKmS <= 0.05; deltaVKmS *= 1.35) {
        const burn = applyAvoidanceBurn(primary, burnTimeS, deltaVKmS, direction, massKg, ispS);
        const lo = Math.max(burnTimeS + 1, tcaS - 1800);
        const hi = tcaS + 1800;
        const encounter = pairTca(burn.orbit, secondary, lo, hi);
        if (encounter.missKm < targetMissKm) continue;
        const stateA = makeKeplerPropagator(burn.orbit, true)(encounter.tcaS);
        const stateB = makeKeplerPropagator(secondary, true)(encounter.tcaS);
        const bPlane = bPlaneEncounter(
          subtract(stateA.r, stateB.r),
          subtract(stateA.v, stateB.v),
          primaryCovariance,
          secondaryCovariance,
          hardBodyKm,
          stateA,
          stateB,
        );
        results.push({
          direction,
          burnTimeS,
          deltaVKmS,
          propellantKg: burn.propellantKg,
          missKm: encounter.missKm,
          probability: bPlane.probability,
        });
        break;
      }
    }
  }
  return results.sort((left, right) => left.deltaVKmS - right.deltaVKmS);
}
