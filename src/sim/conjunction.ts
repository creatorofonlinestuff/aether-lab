import { MU_EARTH } from './constants';
import { elementsAtTime, stateFromElements, stateToElements, type Orbit } from './orbit';
import type { Vec3 } from './poweredDescent6dof';

/**
 * Conjunction screening on Keplerian elements with optional J2 secular drift.
 *
 * The sampler is deliberately two-stage: a coarse time grid (with a range gate
 * widened by the relative speed) finds candidate intervals, then a golden
 * section search on the exact propagated miss distance refines the TCA. This
 * catches kilometre-class approaches without evaluating every pair at 1 s
 * resolution.
 */
export interface ConjunctionObject {
  id: string;
  name: string;
  orbit: Orbit;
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
  /** Isotropic 1-sigma position uncertainty in the encounter plane (km). */
  positionSigmaKm?: number;
  j2?: boolean;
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
  /** 2D isotropic-Gaussian probability of collision. */
  probability: number;
  hardBodyKm: number;
}

export interface AvoidanceBurnResult {
  orbit: Orbit;
  deltaVKmS: number;
  propellantKg: number;
  burnTimeS: number;
}

const clamp = (value: number, lo: number, hi: number): number => Math.min(hi, Math.max(lo, value));

const distance = (a: Vec3, b: Vec3): number => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);

/** State (km, km/s) of an orbit at a time, with optional J2 secular drift. */
function stateAt(orbit: Orbit, timeS: number, j2: boolean): { r: Vec3; v: Vec3 } {
  const drifted = elementsAtTime(orbit, timeS, { j2 });
  const state = stateFromElements(drifted);
  return { r: state.r as Vec3, v: state.v as Vec3 };
}

/**
 * 2D isotropic-Gaussian collision probability for a circular hard body.
 * Valid for a hard-body radius smaller than the position uncertainty.
 */
export function probabilityOfCollision(missKm: number, hardBodyKm: number, sigmaKm: number): number {
  const sigma = Math.max(sigmaKm, 1e-6);
  const radial = 1 - Math.exp(-(hardBodyKm * hardBodyKm) / (2 * sigma * sigma));
  return Math.exp(-(missKm * missKm) / (2 * sigma * sigma)) * radial;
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
  const sigmaKm = options.positionSigmaKm ?? 0.5;
  const j2 = options.j2 ?? true;
  const dt = horizonS / (samples - 1);
  const times = Array.from({ length: samples }, (_, index) => index * dt);
  const states = objects.map((object) => times.map((timeS) => stateAt(object.orbit, timeS, j2)));
  const events: ConjunctionEvent[] = [];
  // Coarse gate widened by the fastest plausible relative speed (km/s).
  const maxRelativeSpeed = 20;
  const rangeGate = thresholdKm + maxRelativeSpeed * dt;

  for (let a = 0; a < objects.length; a++) {
    for (let b = a + 1; b < objects.length; b++) {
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
        (timeS) => distance(stateAt(objects[a].orbit, timeS, j2).r, stateAt(objects[b].orbit, timeS, j2).r),
        lo,
        hi,
      );
      if (refined.value > thresholdKm) continue;
      const stateA = stateAt(objects[a].orbit, refined.timeS, j2);
      const stateB = stateAt(objects[b].orbit, refined.timeS, j2);
      const relativeVelocity = Math.hypot(
        stateA.v[0] - stateB.v[0],
        stateA.v[1] - stateB.v[1],
        stateA.v[2] - stateB.v[2],
      );
      events.push({
        primaryId: objects[a].id,
        secondaryId: objects[b].id,
        primaryName: objects[a].name,
        secondaryName: objects[b].name,
        tcaS: refined.timeS,
        missKm: refined.value,
        relativeVelocityKmS: relativeVelocity,
        probability: probabilityOfCollision(refined.value, hardBodyKm, sigmaKm),
        hardBodyKm,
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
  const state = stateAt(orbit, burnTimeS, true);
  const rHat: Vec3 = [state.r[0] / Math.max(Math.hypot(...state.r), 1e-9), state.r[1] / Math.max(Math.hypot(...state.r), 1e-9), state.r[2] / Math.max(Math.hypot(...state.r), 1e-9)];
  const h: Vec3 = [
    state.r[1] * state.v[2] - state.r[2] * state.v[1],
    state.r[2] * state.v[0] - state.r[0] * state.v[2],
    state.r[0] * state.v[1] - state.r[1] * state.v[0],
  ];
  const hNorm = Math.max(Math.hypot(...h), 1e-9);
  const hHat: Vec3 = [h[0] / hNorm, h[1] / hNorm, h[2] / hNorm];
  const directionVector: Vec3 = direction === 'radial'
    ? rHat
    : direction === 'cross-track'
      ? hHat
      : (() => {
        const vHat: Vec3 = [state.v[0] / Math.max(Math.hypot(...state.v), 1e-9), state.v[1] / Math.max(Math.hypot(...state.v), 1e-9), state.v[2] / Math.max(Math.hypot(...state.v), 1e-9)];
        return vHat;
      })();
  const burnedVelocity: Vec3 = [
    state.v[0] + directionVector[0] * deltaVKmS,
    state.v[1] + directionVector[1] * deltaVKmS,
    state.v[2] + directionVector[2] * deltaVKmS,
  ];
  const nextOrbit = stateToElements(state.r, burnedVelocity, burnTimeS, MU_EARTH);
  const propellantKg = massKg * (1 - Math.exp(-(deltaVKmS * 1000) / (ispS * 9.80665)));
  return { orbit: nextOrbit, deltaVKmS, propellantKg, burnTimeS };
}

/** Miss distance (km) between two objects at a time. */
export function pairMissKm(a: Orbit, b: Orbit, timeS: number, j2 = true): number {
  return distance(stateAt(a, timeS, j2).r, stateAt(b, timeS, j2).r);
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
