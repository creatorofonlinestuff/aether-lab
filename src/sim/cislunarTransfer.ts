/**
 * Cislunar two-impulse transfer design.
 *
 * A universal-variable Lambert arc in the Earth-centered inertial frame seeds a
 * CR3BP multiple-shooting differential correction in the Earth-Moon rotating
 * frame. The corrected solution yields departure/arrival impulses, a porkchop
 * sweep over departure anomaly and time of flight, and Moon-impact screening.
 */

import { solveLambertMultiRev, type LambertBranch } from './multiRevLambert';
import { cr3bpRhs, propagateCr3bpStm } from './cr3bp';
import { integrateDop853 } from './dop853';
import { solveLinearSystem } from './linalg';
import type { Vec3 } from './vec';

export interface TransferSystem {
  mu: number;
  distanceKm: number;
  timeUnitS: number;
}

export interface CislunarTransferRequest {
  system: TransferSystem;
  departure: Vec3;
  departureVelocity: Vec3;
  target: Vec3;
  targetVelocity: Vec3;
  tofTU: number;
  prograde?: boolean;
  /** Multi-revolution branch: 0 for a direct transfer, M >= 1 for a loiter. */
  revolutions?: number;
  branch?: LambertBranch;
  segments?: number;
  maxIterations?: number;
  tolerance?: number;
}

export interface TransferSegment {
  index: number;
  positionErrorKm: number;
  timeTU: number;
}

export interface CislunarTransferSolution {
  departureVelocity: Vec3;
  arrivalVelocity: Vec3;
  departureDv: number;
  arrivalDv: number;
  totalDv: number;
  tofTU: number;
  converged: boolean;
  iterations: number;
  finalPositionErrorKm: number;
  minMoonDistanceKm: number;
  impactsMoon: boolean;
  segments: TransferSegment[];
  trajectory: Vec3[];
}

const norm = (v: number[]): number => Math.hypot(...v);
const sub = (a: number[], b: number[]): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];

/** Rotate a rotating-frame vector into the inertial frame at phase theta. */
export function rotatingToInertial(vector: number[], theta: number): number[] {
  const c = Math.cos(theta);
  const s = Math.sin(theta);
  return [c * vector[0] - s * vector[1], s * vector[0] + c * vector[1], vector[2]];
}

/** Rotate an inertial vector into the rotating frame at phase theta. */
export function inertialToRotating(vector: number[], theta: number): number[] {
  const c = Math.cos(theta);
  const s = Math.sin(theta);
  return [c * vector[0] + s * vector[1], -s * vector[0] + c * vector[1], vector[2]];
}

/** Inertial velocity of a rotating-frame state: v_in = R(theta)(v_rot + omega x r). */
export function rotatingStateToInertial(position: Vec3, velocity: Vec3, theta: number): { r: Vec3; v: Vec3 } {
  const vRot = [velocity[0] - position[1], velocity[1] + position[0], velocity[2]];
  return { r: rotatingToInertial(position, theta) as Vec3, v: rotatingToInertial(vRot, theta) as Vec3 };
}

/** Rotating-frame velocity from an inertial state: v_rot = R(-theta) v_in - omega x r. */
export function inertialStateToRotating(position: Vec3, velocity: Vec3, theta: number): { r: Vec3; v: Vec3 } {
  const vIn = inertialToRotating(velocity, theta);
  const r = inertialToRotating(position, theta);
  return { r: r as Vec3, v: [vIn[0] + r[1], vIn[1] - r[0], vIn[2]] as Vec3 };
}

/** Two-body Lambert seed in the rotating frame. */
export function lambertSeed(
  request: Pick<CislunarTransferRequest, 'system' | 'departure' | 'target' | 'tofTU' | 'prograde' | 'revolutions' | 'branch'>,
): { departureVelocityRot: Vec3; arrivalVelocityRot: Vec3 } | null {
  const { system, departure, target, tofTU } = request;
  const scale = system.distanceKm;
  const timeScale = system.timeUnitS;
  const muKm = ((1 - system.mu) * scale ** 3) / timeScale ** 2;
  const earthRot: Vec3 = [-system.mu, 0, 0];
  const targetInertial = rotatingToInertial(target, tofTU) as Vec3;
  // Lambert is Earth-centered: shift the barycentric positions to the Earth
  // and use the Earth's own inertial velocity.
  const r1: Vec3 = [(departure[0] - earthRot[0]) * scale, (departure[1] - earthRot[1]) * scale, (departure[2] - earthRot[2]) * scale];
  const earthInertial = rotatingToInertial(earthRot, tofTU);
  const r2: Vec3 = [
    (targetInertial[0] - earthInertial[0]) * scale,
    (targetInertial[1] - earthInertial[1]) * scale,
    (targetInertial[2] - earthInertial[2]) * scale,
  ];
  const dt = tofTU * timeScale;
  const solution = solveLambertMultiRev(r1, r2, dt, muKm, {
    revolutions: request.revolutions ?? 0,
    branch: request.branch ?? 'right',
    prograde: request.prograde ?? true,
  });
  if (!solution) return null;
  const vScale = scale / timeScale;
  // Earth inertial velocity in the rotating frame is omega x r_earth.
  const earthVelocityRot: Vec3 = [-earthRot[1], earthRot[0], 0];
  const earthVelocityIn = rotatingToInertial(earthVelocityRot, 0) as Vec3;
  const earthVelocityArrivalIn = rotatingToInertial(earthVelocityRot, tofTU) as Vec3;
  const v1In: Vec3 = [solution.v1[0] / vScale + earthVelocityIn[0], solution.v1[1] / vScale + earthVelocityIn[1], solution.v1[2] / vScale + earthVelocityIn[2]];
  const v2In: Vec3 = [solution.v2[0] / vScale + earthVelocityArrivalIn[0], solution.v2[1] / vScale + earthVelocityArrivalIn[1], solution.v2[2] / vScale + earthVelocityArrivalIn[2]];
  const departureRot = inertialStateToRotating(departure, v1In, 0);
  const arrivalRot = inertialStateToRotating(targetInertial, v2In, tofTU);
  return { departureVelocityRot: departureRot.v, arrivalVelocityRot: arrivalRot.v };
}

/** Minimum distance to the Moon along a sampled rotating-frame trajectory. */
function minMoonDistance(points: Vec3[], mu: number): number {
  const moon: Vec3 = [1 - mu, 0, 0];
  let best = Infinity;
  for (const point of points) best = Math.min(best, norm(sub(point, moon)));
  return best;
}

const MOON_RADIUS_NORMALIZED = 1737.4 / 384400;

/**
 * CR3BP multiple-shooting correction of a Lambert-seeded two-impulse transfer.
 */
export function designCislunarTransfer(request: CislunarTransferRequest): CislunarTransferSolution | null {
  const { system } = request;
  const seed = lambertSeed(request);
  if (!seed) return null;
  const segments = Math.max(1, Math.min(12, request.segments ?? 4));
  const maxIterations = request.maxIterations ?? 14;
  const tolerance = request.tolerance ?? 1e-7;
  const span = request.tofTU;
  const segmentTime = span / segments;
  const flow = cr3bpRhs(system.mu);

  let velocity = seed.departureVelocityRot.slice() as Vec3;
  let converged = false;
  let iterations = 0;
  let finalError = Infinity;
  let arrivalVelocity: Vec3 = seed.arrivalVelocityRot;
  let trajectory: Vec3[] = [];

  const propagateFrom = (from: Vec3): { nodes: number[][]; segmentStms: number[][][]; end: number[] } => {
    const nodes: number[][] = [[request.departure[0], request.departure[1], request.departure[2], from[0], from[1], from[2]]];
    const segmentStms: number[][][] = [];
    for (let index = 0; index < segments; index++) {
      const propagation = propagateCr3bpStm(nodes[index], system.mu, 0, segmentTime, {
        tolerance: 1e-12,
        maxStep: segmentTime / 8,
      });
      segmentStms.push(propagation.stm);
      nodes.push(propagation.state);
    }
    return { nodes, segmentStms, end: nodes[nodes.length - 1] };
  };

  for (let iteration = 0; iteration < maxIterations; iteration++) {
    iterations = iteration + 1;
    const { nodes, segmentStms, end } = propagateFrom(velocity);
    const residual = [request.target[0] - end[0], request.target[1] - end[1], request.target[2] - end[2]];
    finalError = norm(residual);
    arrivalVelocity = [end[3], end[4], end[5]];
    if (finalError < tolerance) {
      converged = true;
      trajectory = nodes.map((node) => [node[0], node[1], node[2]] as Vec3);
      break;
    }
    // Composite position-velocity sensitivity: Phi_total = Phi_N ... Phi_1.
    let composite = segmentStms[0];
    for (let index = 1; index < segmentStms.length; index++) {
      const next = segmentStms[index];
      const previous = composite;
      composite = next.map((row) =>
        row.map((_, j) => {
          let sum = 0;
          for (let k = 0; k < 6; k++) sum += row[k] * previous[k][j];
          return sum;
        }),
      );
    }
    const J = [0, 1, 2].map((row) => [composite[row][3], composite[row][4], composite[row][5]]);
    const delta = solveLinearSystem(J, residual);
    if (!delta || delta.some((value) => !Number.isFinite(value))) break;
    // Damped Newton with an explicit descent check on the final miss.
    const magnitude = norm(delta);
    let scale = magnitude > 0.05 ? 0.05 / magnitude : 1;
    let accepted = false;
    while (scale > 1e-3) {
      const candidate: Vec3 = [velocity[0] + delta[0] * scale, velocity[1] + delta[1] * scale, velocity[2] + delta[2] * scale];
      const trial = propagateFrom(candidate);
      const trialError = norm([request.target[0] - trial.end[0], request.target[1] - trial.end[1], request.target[2] - trial.end[2]]);
      if (trialError < finalError) {
        velocity = candidate;
        accepted = true;
        break;
      }
      scale *= 0.5;
    }
    trajectory = nodes.map((node) => [node[0], node[1], node[2]] as Vec3);
    if (!accepted) break;
  }

  if (trajectory.length === 0) {
    const { nodes } = propagateFrom(velocity);
    trajectory = nodes.map((node) => [node[0], node[1], node[2]] as Vec3);
  }
  // Dense sampling for impact screening and visualization.
  const dense = integrateDop853(flow, [request.departure[0], request.departure[1], request.departure[2], velocity[0], velocity[1], velocity[2]], 0, span, {
    tolerance: 1e-11,
    maxStep: span / 120,
    captureEvery: 1,
  });
  const path = dense.samples.map((sample) => [sample.y[0], sample.y[1], sample.y[2]] as Vec3);
  const moonDistance = minMoonDistance(path, system.mu);
  // Per-segment diagnostic: how far the uncorrected Lambert seed misses the
  // target at each segment boundary (the multiple-shooting defect history).
  const seedTrajectory = integrateDop853(
    flow,
    [request.departure[0], request.departure[1], request.departure[2], seed.departureVelocityRot[0], seed.departureVelocityRot[1], seed.departureVelocityRot[2]],
    0,
    span,
    { tolerance: 1e-11, maxStep: span / (segments * 8), captureEvery: 1 },
  );
  const segmentDiagnostics: TransferSegment[] = Array.from({ length: segments }, (_, index) => {
    const time = ((index + 1) * span) / segments;
    const nearest = seedTrajectory.samples.reduce((best, sample) =>
      Math.abs(sample.t - time) < Math.abs(best.t - time) ? sample : best,
    );
    const miss = sub([nearest.y[0], nearest.y[1], nearest.y[2]], request.target);
    return { index, positionErrorKm: norm(miss) * system.distanceKm, timeTU: time };
  });
  const departureDv = norm(sub(velocity, request.departureVelocity));
  const arrivalDv = norm(sub(arrivalVelocity, request.targetVelocity));
  return {
    departureVelocity: velocity,
    arrivalVelocity,
    departureDv,
    arrivalDv,
    totalDv: departureDv + arrivalDv,
    tofTU: span,
    converged,
    iterations,
    finalPositionErrorKm: finalError * system.distanceKm,
    minMoonDistanceKm: moonDistance * system.distanceKm,
    impactsMoon: moonDistance < MOON_RADIUS_NORMALIZED,
    segments: segmentDiagnostics,
    trajectory: path,
  };
}

export interface PorkchopGrid {
  departures: Vec3[];
  tofs: number[];
  values: (number | null)[][]; // [departure][tof] normalized total seed dv
  best: { departureIndex: number; tofIndex: number; value: number } | null;
}

/**
 * Porkchop sweep: Lambert-seeded total dv over departure anomaly and TOF.
 * The selected cell is then corrected with designCislunarTransfer.
 */
export function computePorkchop(
  request: Omit<CislunarTransferRequest, 'departure' | 'departureVelocity' | 'tofTU'>,
  orbitPoints: Vec3[],
  tofRange: [number, number],
  tofSteps: number,
): PorkchopGrid {
  const departures = orbitPoints.filter((_, index) => index % Math.max(1, Math.floor(orbitPoints.length / 12)) === 0);
  const tofs = Array.from({ length: tofSteps }, (_, k) => tofRange[0] + ((tofRange[1] - tofRange[0]) * k) / Math.max(1, tofSteps - 1));
  const values: (number | null)[][] = [];
  let best: PorkchopGrid['best'] = null;
  departures.forEach((departure, departureIndex) => {
    const row: (number | null)[] = [];
    tofs.forEach((tofTU, tofIndex) => {
      const seed = lambertSeed({ ...request, departure, target: request.target, tofTU });
      if (!seed) {
        row.push(null);
        return;
      }
      const departureReference = circularReferenceVelocity(departure, request.system, false);
      const value = norm(sub(seed.departureVelocityRot, departureReference)) + norm(sub(seed.arrivalVelocityRot, request.targetVelocity));
      row.push(value);
      if (!best || value < best.value) best = { departureIndex, tofIndex, value };
    });
    values.push(row);
  });
  return { departures, tofs, values, best };
}

/** Circular reference velocity around whichever primary dominates. */
export function circularReferenceVelocity(position: Vec3, system: TransferSystem, retrograde = false): Vec3 {
  const { mu } = system;
  const earth: Vec3 = [-mu, 0, 0];
  const moon: Vec3 = [1 - mu, 0, 0];
  const toEarth = norm(sub(position, earth));
  const toMoon = norm(sub(position, moon));
  const center = toEarth <= toMoon ? earth : moon;
  const radius = Math.min(toEarth, toMoon);
  const gravitationalParameter = toEarth <= toMoon ? 1 - mu : mu;
  const speed = Math.sqrt(gravitationalParameter / Math.max(radius, 1e-9));
  const direction = sub(position, center);
  const transverse = [-direction[1], direction[0], 0];
  const transverseNorm = norm(transverse) || 1;
  const sign = retrograde ? -1 : 1;
  const vIn = [(transverse[0] / transverseNorm) * speed * sign, (transverse[1] / transverseNorm) * speed * sign, 0];
  // Rotating-frame velocity: v_rot = v_in - omega x r, omega = +z.
  return [vIn[0] + position[1], vIn[1] - position[0], vIn[2]];
}
