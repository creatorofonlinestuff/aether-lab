import { R_EARTH } from './constants';
import { stateFromElements, stateToElements, type Orbit } from './orbit';
import type { Vec3 } from './vec';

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
  if (!debris.alive) return null;
  const n = Math.sqrt(398600.4418 / debris.orbit.a ** 3);
  const M = debris.orbit.M + n * (t - debris.orbit.epoch);
  const { r } = stateFromElements({ ...debris.orbit, M, epoch: t });
  if (Math.hypot(r[0], r[1], r[2]) < R_EARTH + 60) return null;
  return r;
}
