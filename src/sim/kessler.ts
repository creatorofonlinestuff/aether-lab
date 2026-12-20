import { G0, MU_EARTH, R_EARTH } from './constants';
import { elementsAtTime, stateFromElements, stateToElements, type Orbit } from './orbit';
import { norm, normalize, sub, type Vec3 } from './vec';

export interface DebrisBody {
  id: number;
  parentId: string;
  epoch: number;
  orbit: Orbit;
  alive: boolean;
  decayed: boolean;
  source: 'primary' | 'secondary';
}

let debrisCounter = 0;

function mulberry32(seed: number) {
  let a = seed >>> 0;
  return () => {
    a |= 0;
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function randomUnit(rand: () => number): Vec3 {
  const z = rand() * 2 - 1;
  const phi = rand() * Math.PI * 2;
  const r = Math.sqrt(Math.max(0, 1 - z * z));
  return [r * Math.cos(phi), r * Math.sin(phi), z];
}

/**
 * Hypervelocity breakup: fragments inherit the parent state and receive
 * zero-mean random velocity impulses (conservation of linear momentum).
 */
export function generateBreakup(
  parentId: string,
  r: Vec3,
  v: Vec3,
  epoch: number,
  count: number,
  seed = 1337,
  source: 'primary' | 'secondary' = 'primary',
): DebrisBody[] {
  const rand = mulberry32(seed);
  const offsets: { dv: Vec3; dr: Vec3 }[] = [];
  const meanDv: Vec3 = [0, 0, 0];
  const meanDr: Vec3 = [0, 0, 0];
  for (let k = 0; k < count; k++) {
    const speed = 0.02 + rand() * 0.35;
    const dir = randomUnit(rand);
    const dv: Vec3 = [dir[0] * speed, dir[1] * speed, dir[2] * speed];
    const spread = 1.5 * Math.cbrt(rand());
    const dr: Vec3 = [rand() * spread, rand() * spread, rand() * spread];
    offsets.push({ dv, dr });
    meanDv[0] += dv[0] / count;
    meanDv[1] += dv[1] / count;
    meanDv[2] += dv[2] / count;
    meanDr[0] += dr[0] / count;
    meanDr[1] += dr[1] / count;
    meanDr[2] += dr[2] / count;
  }
  const debris: DebrisBody[] = [];
  for (const { dv, dr } of offsets) {
    const fragR: Vec3 = [r[0] + dr[0] - meanDr[0], r[1] + dr[1] - meanDr[1], r[2] + dr[2] - meanDr[2]];
    const fragV: Vec3 = [v[0] + dv[0] - meanDv[0], v[1] + dv[1] - meanDv[1], v[2] + dv[2] - meanDv[2]];
    const orbit = stateToElements(fragR, fragV, epoch);
    if (!isFinite(orbit.a) || orbit.a * (1 - orbit.e) < R_EARTH - 200) continue;
    debris.push({ id: ++debrisCounter, parentId, epoch, orbit, alive: true, decayed: false, source });
  }
  return debris;
}

export function propagateDebris(debris: DebrisBody, t: number): Vec3 | null {
  return propagateDebrisState(debris, t)?.r ?? null;
}

/** Position and velocity of a tracked fragment, or null once it has decayed. */
export function propagateDebrisState(debris: DebrisBody, t: number): { r: Vec3; v: Vec3 } | null {
  if (!debris.alive) return null;
  const n = Math.sqrt(MU_EARTH / debris.orbit.a ** 3);
  const M = debris.orbit.M + n * (t - debris.orbit.epoch);
  const state = stateFromElements({ ...debris.orbit, M, epoch: t });
  if (Math.hypot(state.r[0], state.r[1], state.r[2]) < R_EARTH + 60) return null;
  return state;
}

export interface Conjunction {
  satId: string;
  debrisId: number;
  missKm: number;
  relSpeedKmS: number;
  satellitePos: Vec3;
  debrisPos: Vec3;
}

export interface AvoidanceBurn {
  satId: string;
  debrisId: number;
  dvMs: number;
  direction: Vec3;
  propellantKg: number;
  missBeforeKm: number;
  projectedMissKm: number;
}

/**
 * Minimum-norm radial avoidance burn that grows the miss distance to the
 * screening threshold over the remaining lead time.
 */
export function planAvoidanceBurn(
  conjunction: Conjunction,
  leadTimeS: number,
  satMassKg = 1500,
  ispSeconds = 300,
  targetMissKm = 10,
): AvoidanceBurn {
  const timeToGo = Math.max(leadTimeS, 30);
  const shortfallKm = Math.max(0, targetMissKm - conjunction.missKm);
  const dvKmS = Math.min(0.05, shortfallKm / timeToGo);
  const direction = normalize(sub(conjunction.satellitePos, conjunction.debrisPos));
  const dvMs = dvKmS * 1000;
  const propellantKg = satMassKg * (1 - Math.exp(-dvMs / 1000 / (ispSeconds * G0)));
  return {
    satId: conjunction.satId,
    debrisId: conjunction.debrisId,
    dvMs,
    direction,
    propellantKg,
    missBeforeKm: conjunction.missKm,
    projectedMissKm: conjunction.missKm + dvKmS * timeToGo,
  };
}

export interface ProtectedSat {
  id: string;
  orbit: Orbit;
}

export interface CascadeOptions {
  fragments?: number;
  seed?: number;
  horizonS?: number;
  steps?: number;
  thresholdKm?: number;
  leadTimeS?: number;
  satMassKg?: number;
}

export interface CascadeSample {
  t: number;
  alive: number;
  conjunctions: number;
  avoided: number;
  cumulativeDvMs: number;
}

export interface CascadeReport {
  fragments: number;
  alive: number;
  decayed: number;
  conjunctions: number;
  avoided: number;
  burns: number;
  totalDvMs: number;
  timeline: CascadeSample[];
}

/**
 * Propagate a fragmentation cloud against a protected constellation,
 * screening conjunctions and budgeting avoidance burns at each sample.
 */
export function simulateCascade(
  parent: { id: string; r: Vec3; v: Vec3 },
  protectedSats: ProtectedSat[],
  epoch: number,
  options: CascadeOptions = {},
): CascadeReport {
  const fragments = options.fragments ?? 600;
  const seed = options.seed ?? 2027;
  const horizonS = options.horizonS ?? 5400;
  const steps = options.steps ?? 60;
  const thresholdKm = options.thresholdKm ?? 25;
  const leadTimeS = options.leadTimeS ?? 600;
  const satMassKg = options.satMassKg ?? 1500;
  const debris = generateBreakup(parent.id, parent.r, parent.v, epoch, fragments, seed, 'primary');
  const seen = new Set<string>();
  const timeline: CascadeSample[] = [];
  let conjunctions = 0;
  let avoided = 0;
  let totalDvMs = 0;

  for (let step = 1; step <= steps; step++) {
    const t = epoch + (horizonS * step) / steps;
    let alive = 0;
    const debrisStates: { id: number; r: Vec3; v: Vec3 }[] = [];
    for (const d of debris) {
      const state = propagateDebrisState(d, t);
      if (!state) continue;
      alive++;
      debrisStates.push({ id: d.id, r: state.r, v: state.v });
    }
    let stepConjunctions = 0;
    for (const sat of protectedSats) {
      const el = elementsAtTime(sat.orbit, t);
      const satState = stateFromElements(el);
      for (const d of debrisStates) {
        const missKm = norm(sub(satState.r, d.r));
        if (missKm > thresholdKm) continue;
        stepConjunctions++;
        conjunctions++;
        const key = `${sat.id}:${d.id}`;
        if (seen.has(key)) continue;
        seen.add(key);
        const relSpeedKmS = norm(sub(satState.v, d.v));
        const burn = planAvoidanceBurn(
          { satId: sat.id, debrisId: d.id, missKm, relSpeedKmS, satellitePos: satState.r, debrisPos: d.r },
          leadTimeS,
          satMassKg,
          300,
          thresholdKm,
        );
        avoided++;
        totalDvMs += burn.dvMs;
      }
    }
    timeline.push({ t, alive, conjunctions: stepConjunctions, avoided, cumulativeDvMs: totalDvMs });
  }

  return {
    fragments: debris.length,
    alive: timeline[timeline.length - 1]?.alive ?? 0,
    decayed: debris.length - (timeline[timeline.length - 1]?.alive ?? 0),
    conjunctions,
    avoided,
    burns: avoided,
    totalDvMs,
    timeline,
  };
}
