import { cr3bpDerivative, integrateRk45, jacobiConstant } from './integrators';
import { clamp, norm, type Vec3 } from './vec';

export type LPoint = 'L1' | 'L2' | 'L3';

export interface Cr3bpSystem {
  id: 'earth-moon' | 'sun-earth';
  name: string;
  primary: string;
  secondary: string;
  mu: number;
  distanceKm: number;
  timeUnitS: number;
  secondaryRadiusKm: number;
}

export const EARTH_MOON_SYSTEM: Cr3bpSystem = {
  id: 'earth-moon',
  name: 'Earth-Moon',
  primary: 'EARTH',
  secondary: 'MOON',
  mu: 0.0121505856,
  distanceKm: 384400,
  timeUnitS: 375190,
  secondaryRadiusKm: 1737.4,
};

export const SUN_EARTH_SYSTEM: Cr3bpSystem = {
  id: 'sun-earth',
  name: 'Sun-Earth',
  primary: 'SUN',
  secondary: 'EARTH',
  mu: 3.0034806e-6,
  distanceKm: 149597870.7,
  timeUnitS: 5022642,
  secondaryRadiusKm: 6378.137,
};

export const SYSTEMS = [EARTH_MOON_SYSTEM, SUN_EARTH_SYSTEM];

export interface LagrangePoints {
  L1: number;
  L2: number;
  L3: number;
}

/** Collinear libration points from the rotating-frame equilibrium equation. */
export function lagrangePoints(mu: number): LagrangePoints {
  const f = (x: number): number => {
    const r1 = Math.abs(x + mu);
    const r2 = Math.abs(x - 1 + mu);
    return x - ((1 - mu) * (x + mu)) / Math.max(r1 ** 3, 1e-18) - (mu * (x - 1 + mu)) / Math.max(r2 ** 3, 1e-18);
  };
  const bisect = (lo: number, hi: number): number => {
    let a = lo;
    let b = hi;
    let fa = f(a);
    for (let k = 0; k < 120; k++) {
      const m = 0.5 * (a + b);
      const fm = f(m);
      if (fa * fm <= 0) {
        b = m;
      } else {
        a = m;
        fa = fm;
      }
    }
    return 0.5 * (a + b);
  };
  return {
    L1: bisect(-mu + 1e-6, 1 - mu - 1e-6),
    L2: bisect(1 - mu + 1e-6, 1 - mu + 1.2),
    L3: bisect(-mu - 1.2, -mu - 1e-6),
  };
}

export type HaloFamily = 'halo' | 'nrho';

export interface HaloOrbit {
  systemId: Cr3bpSystem['id'];
  lpoint: LPoint;
  family: HaloFamily;
  z0: number;
  initialState: number[];
  periodTU: number;
  periodDays: number;
  jacobi: number;
  stabilityIndex: number;
  unstableEigenvalue: number;
  points: Vec3[];
  xMin: number;
  xMax: number;
  zMax: number;
  periluneAltKm: number;
  apoluneAltKm: number;
}

interface HalfPeriod {
  state: number[];
  tHalf: number;
}

/** Integrate until the first return to the y = 0 symmetry plane. */
export function halfPeriod(y0: number[], mu: number, maxT = 4, afterT = 0): HalfPeriod | null {
  const rhs = cr3bpDerivative(mu);
  let y = y0.slice();
  let t = 0;
  const chunk = 0.25;
  for (let c = 0; c < Math.ceil(maxT / chunk); c++) {
    const result = integrateRk45(rhs, y, t, t + chunk, { tolerance: 1e-11, maxStep: chunk / 60, minStep: 1e-12 });
    const samples = result.samples;
    for (let s = 1; s < samples.length; s++) {
      const prev = samples[s - 1];
      const cur = samples[s];
      if (prev.y[1] === 0) continue;
      if (prev.y[1] * cur.y[1] < 0 && prev.t >= afterT) {
        const f = prev.y[1] / (prev.y[1] - cur.y[1]);
        const state = prev.y.map((value, j) => value + (cur.y[j] - value) * f);
        return { state, tHalf: prev.t + (cur.t - prev.t) * f };
      }
    }
    y = samples[samples.length - 1].y;
    t = samples[samples.length - 1].t;
  }
  return null;
}

interface HaloSeedSolution {
  x: number;
  vy: number;
  tHalf: number;
  residual: number;
}

function haloResidual(mu: number, z0: number, x: number, vy: number): { f: number[]; tHalf: number } | null {
  const half = halfPeriod([x, 0, z0, 0, vy, 0], mu);
  if (!half) return null;
  return { f: [half.state[3], half.state[5]], tHalf: half.tHalf };
}

/** Levenberg-Marquardt correction of the symmetric x-z plane crossing. */
export function correctHalo(mu: number, z0: number, x0: number, vy0: number, maxIter = 90): HaloSeedSolution | null {
  let x = x0;
  let vy = vy0;
  let lambda = 1e-8;
  for (let iter = 0; iter < maxIter; iter++) {
    const cur = haloResidual(mu, z0, x, vy);
    if (!cur) return null;
    const residual = Math.hypot(cur.f[0], cur.f[1]);
    if (residual < 1e-10) return { x, vy, tHalf: cur.tHalf, residual };
    const h = 1e-7;
    const fx = haloResidual(mu, z0, x + h, vy);
    const fv = haloResidual(mu, z0, x, vy + h);
    if (!fx || !fv) return null;
    const j = [
      [(fx.f[0] - cur.f[0]) / h, (fv.f[0] - cur.f[0]) / h],
      [(fx.f[1] - cur.f[1]) / h, (fv.f[1] - cur.f[1]) / h],
    ];
    const ata = [
      [j[0][0] * j[0][0] + j[1][0] * j[1][0] + lambda, j[0][0] * j[0][1] + j[1][0] * j[1][1]],
      [j[0][0] * j[0][1] + j[1][0] * j[1][1], j[0][1] * j[0][1] + j[1][1] * j[1][1] + lambda],
    ];
    const atb = [j[0][0] * cur.f[0] + j[1][0] * cur.f[1], j[0][1] * cur.f[0] + j[1][1] * cur.f[1]];
    const det = ata[0][0] * ata[1][1] - ata[0][1] * ata[1][0];
    if (Math.abs(det) < 1e-20) return null;
    const dx = (ata[1][1] * atb[0] - ata[0][1] * atb[1]) / det;
    const dv = (-ata[1][0] * atb[0] + ata[0][0] * atb[1]) / det;
    const step = Math.min(1, 0.03 / Math.max(Math.abs(dx), Math.abs(dv), 1e-12));
    const trialX = x - dx * step;
    const trialV = vy - dv * step;
    if (trialX < -mu || trialX > 2 || Math.abs(trialV) > 3) return null;
    const trial = haloResidual(mu, z0, trialX, trialV);
    if (trial && Math.hypot(trial.f[0], trial.f[1]) < residual) {
      x = trialX;
      vy = trialV;
      lambda = Math.max(1e-12, lambda / 3);
    } else {
      lambda *= 10;
    }
  }
  return null;
}

function integrateFull(state0: number[], mu: number, period: number): Vec3[] {
  const rhs = cr3bpDerivative(mu);
  const result = integrateRk45(rhs, state0, 0, period, {
    tolerance: 1e-10,
    maxStep: period / 240,
    captureEvery: 8,
  });
  return result.samples.map((sample) => [sample.y[0], sample.y[1], sample.y[2]]);
}

function solveLinear(matrix: number[][], b: number[]): number[] {
  const n = b.length;
  const m = matrix.map((row, i) => [...row, b[i]]);
  for (let col = 0; col < n; col++) {
    let pivot = col;
    for (let row = col + 1; row < n; row++) if (Math.abs(m[row][col]) > Math.abs(m[pivot][col])) pivot = row;
    [m[col], m[pivot]] = [m[pivot], m[col]];
    const p = m[col][col];
    if (Math.abs(p) < 1e-18) continue;
    for (let j = col; j <= n; j++) m[col][j] /= p;
    for (let row = 0; row < n; row++) {
      if (row === col) continue;
      const factor = m[row][col];
      if (factor === 0) continue;
      for (let j = col; j <= n; j++) m[row][j] -= factor * m[col][j];
    }
  }
  return m.map((row) => row[n]);
}

export function monodromy(state0: number[], mu: number, period: number): number[][] {
  const rhs = cr3bpDerivative(mu);
  const base = integrateRk45(rhs, state0, 0, period, { tolerance: 1e-10, maxStep: period / 200 });
  const end = base.samples[base.samples.length - 1].y;
  const columns: number[][] = [];
  const h = 1e-6;
  for (let j = 0; j < 6; j++) {
    const perturbed = state0.slice();
    perturbed[j] += h;
    const result = integrateRk45(rhs, perturbed, 0, period, { tolerance: 1e-10, maxStep: period / 200 });
    const yEnd = result.samples[result.samples.length - 1].y;
    columns.push(yEnd.map((value, i) => (value - end[i]) / h));
  }
  return Array.from({ length: 6 }, (_, i) => columns.map((column) => column[i]));
}

function dominantEigenpair(matrix: number[][]): { eigenvalue: number; eigenvector: number[] } {
  let vector = [1, 0.3, 0.6, 0.2, 0.5, 0.1];
  let eigenvalue = 1;
  for (let k = 0; k < 160; k++) {
    const next = matrix.map((row) => row.reduce((sum, value, j) => sum + value * vector[j], 0));
    const magnitude = Math.hypot(...next);
    if (magnitude < 1e-14) break;
    vector = next.map((value) => value / magnitude);
    eigenvalue = magnitude;
  }
  return { eigenvalue, eigenvector: vector };
}

function stableEigenvector(matrix: number[][], unstableVector: number[]): number[] {
  let vector = unstableVector.map((value, i) => (i % 2 === 0 ? value : -value));
  for (let k = 0; k < 80; k++) {
    const next = solveLinear(matrix, vector);
    const magnitude = Math.hypot(...next);
    if (!Number.isFinite(magnitude) || magnitude < 1e-14) break;
    vector = next.map((value) => value / magnitude);
  }
  return vector;
}

export interface HaloOptions {
  family?: HaloFamily;
  periodHintTU?: number;
  seed?: { x0: number; vy0: number };
  grid?: number;
}

/** Shoot a symmetric halo orbit around L1/L2 with z amplitude fixed. */
export function computeHaloOrbit(
  system: Cr3bpSystem,
  lpoint: LPoint,
  z0: number,
  options: HaloOptions = {},
): HaloOrbit | null {
  const xL = lagrangePoints(system.mu)[lpoint];
  const periodHint = options.periodHintTU ?? 1.5;
  const candidates: HaloSeedSolution[] = [];
  if (options.seed) {
    const direct = correctHalo(system.mu, z0, options.seed.x0, options.seed.vy0);
    if (direct) candidates.push(direct);
  }
  if (candidates.length === 0) {
    const grid = options.grid ?? 9;
    const seeds: { x0: number; vy: number; res: number }[] = [];
    for (let ix = 0; ix < grid; ix++) {
      for (let iv = 0; iv < grid; iv++) {
        const x0 = xL + (ix / (grid - 1) - 0.5) * 0.24;
        const vy = (iv / (grid - 1) - 0.5) * 0.9;
        const r = haloResidual(system.mu, z0, x0, vy);
        if (r) seeds.push({ x0, vy, res: Math.hypot(r.f[0], r.f[1]) });
      }
    }
    seeds.sort((a, b) => a.res - b.res);
    const seen: string[] = [];
    for (const seed of seeds.slice(0, 6)) {
      const solution = correctHalo(system.mu, z0, seed.x0, seed.vy);
      if (!solution) continue;
      const key = solution.x.toFixed(3);
      if (seen.includes(key)) continue;
      seen.push(key);
      candidates.push(solution);
    }
  }
  const scored = candidates
    .filter((candidate) => candidate.tHalf > 0.1 && candidate.tHalf < 2.4)
    .map((candidate) => ({ candidate, score: Math.abs(candidate.tHalf * 2 - periodHint) }))
    .sort((a, b) => a.score - b.score);
  if (scored.length === 0) return null;
  const best = scored[0].candidate;
  const state0 = [best.x, 0, z0, 0, best.vy, 0];
  const period = best.tHalf * 2;
  const orbitPoints = integrateFull(state0, system.mu, period);
  const matrix = monodromy(state0, system.mu, period);
  const { eigenvalue } = dominantEigenpair(matrix);
  const unstable = Math.max(Math.abs(eigenvalue), 1 / Math.max(Math.abs(eigenvalue), 1e-9));
  const secondaryX = 1 - system.mu;
  const distances = orbitPoints.map((p) => Math.hypot(p[0] - secondaryX, p[1], p[2]));
  return {
    systemId: system.id,
    lpoint,
    family: options.family ?? 'halo',
    z0,
    initialState: state0,
    periodTU: period,
    periodDays: (period * system.timeUnitS) / 86400,
    jacobi: jacobiConstant(state0, system.mu),
    stabilityIndex: 0.5 * (unstable + 1 / unstable),
    unstableEigenvalue: unstable,
    points: orbitPoints,
    xMin: Math.min(...orbitPoints.map((p) => p[0])),
    xMax: Math.max(...orbitPoints.map((p) => p[0])),
    zMax: Math.max(...orbitPoints.map((p) => Math.abs(p[2]))),
    periluneAltKm: Math.min(...distances) * system.distanceKm - system.secondaryRadiusKm,
    apoluneAltKm: Math.max(...distances) * system.distanceKm - system.secondaryRadiusKm,
  };
}

export interface ManifoldTube {
  kind: 'stable' | 'unstable';
  branch: 1 | -1;
  polylines: Vec3[][];
}

/** Stable and unstable manifold tubes from the monodromy eigenvector. */
export function computeManifolds(
  orbit: HaloOrbit,
  system: Cr3bpSystem,
  options: { epsilon?: number; samples?: number; duration?: number } = {},
): ManifoldTube[] {
  const epsilon = options.epsilon ?? 2e-4;
  const samples = options.samples ?? 6;
  const duration = options.duration ?? 0.5;
  const matrix = monodromy(orbit.initialState, system.mu, orbit.periodTU);
  const { eigenvector } = dominantEigenpair(matrix);
  const unstableVector = eigenvector;
  const stableVector = stableEigenvector(matrix, eigenvector);
  const rhs = cr3bpDerivative(system.mu);
  const tubes: ManifoldTube[] = [];
  for (const kind of ['stable', 'unstable'] as const) {
    for (const branch of [1, -1] as const) {
      const polylines: Vec3[][] = [];
      const vector = kind === 'unstable' ? unstableVector : stableVector;
      for (let s = 0; s < samples; s++) {
        const t = (s / samples) * orbit.periodTU;
        const seed = integrateRk45(rhs, orbit.initialState, 0, t, { tolerance: 1e-10, maxStep: orbit.periodTU / 120 });
        const y = seed.samples[seed.samples.length - 1].y.slice();
        const span = kind === 'unstable' ? duration : -duration;
        const perturbed = y.map((value, j) => value + branch * epsilon * vector[j]);
        const chunk = span / 8;
        const points: Vec3[] = [];
        let state = perturbed;
        let time = t;
        for (let c = 0; c < 8; c++) {
          const result = integrateRk45(rhs, state, time, time + chunk, {
            tolerance: 1e-9,
            maxStep: Math.abs(chunk) / 10,
          });
          for (const sample of result.samples) points.push([sample.y[0], sample.y[1], sample.y[2]]);
          state = result.samples[result.samples.length - 1].y;
          time += chunk;
        }
        polylines.push(points);
      }
      tubes.push({ kind, branch, polylines });
    }
  }
  return tubes;
}

export interface StationKeepingImpulse {
  orbitIndex: number;
  timeDays: number;
  dvMs: number;
  direction: Vec3;
  preErrorKm: number;
  postErrorKm: number;
}

export interface StationKeepingPlan {
  impulses: StationKeepingImpulse[];
  totalDvMs: number;
  annualDvMs: number;
  meanResidualKm: number;
}

/** Least-squares velocity correction that nulls a drifting state over one revolution. */
export function planStationKeeping(
  orbit: HaloOrbit,
  system: Cr3bpSystem,
  options: { orbits?: number; driftKm?: number; maxDvMs?: number } = {},
): StationKeepingPlan {
  const revs = options.orbits ?? 12;
  const driftKm = options.driftKm ?? 2;
  const maxDvMs = options.maxDvMs ?? 5;
  const matrix = monodromy(orbit.initialState, system.mu, orbit.periodTU);
  const velocityColumns = [3, 4, 5].map((j) => matrix.map((row) => row[j]));
  const ata = Array.from({ length: 3 }, (_, a) =>
    Array.from({ length: 3 }, (_, b) => velocityColumns[a].reduce((sum, value, i) => sum + value * velocityColumns[b][i], 0)),
  );
  for (let a = 0; a < 3; a++) ata[a][a] += 1e-12;
  const impulses: StationKeepingImpulse[] = [];
  let error: Vec3 = [driftKm, -driftKm * 0.4, driftKm * 0.2];
  let totalDvMs = 0;
  let residualSum = 0;
  const vUnit = system.distanceKm / system.timeUnitS;
  for (let k = 0; k < revs; k++) {
    const propagated = matrix.map((row) => row[0] * error[0] + row[1] * error[1] + row[2] * error[2]);
    const atb = Array.from({ length: 3 }, (_, a) =>
      velocityColumns[a].reduce((sum, value, i) => sum + value * propagated[i], 0),
    );
    const solution = solve3(ata, atb.map((value) => -value));
    const dvNorm = Math.hypot(...solution);
    const scaleFactor = dvNorm > 0 ? Math.min(1, maxDvMs / (dvNorm * vUnit * 1000)) : 1;
    const dv = solution.map((value) => value * scaleFactor);
    const dvMs = Math.hypot(...dv) * vUnit * 1000;
    const applied = Array.from({ length: 6 }, (_, i) =>
      velocityColumns.reduce((sum, column, j) => sum + column[i] * dv[j], 0),
    );
    error = [propagated[0] + applied[0], propagated[1] + applied[1], propagated[2] + applied[2]];
    const postErrorKm = norm(error);
    residualSum += postErrorKm;
    totalDvMs += dvMs;
    impulses.push({
      orbitIndex: k + 1,
      timeDays: (k + 1) * orbit.periodDays,
      dvMs,
      direction: [dv[0], dv[1], dv[2]],
      preErrorKm: Math.hypot(...propagated),
      postErrorKm,
    });
  }
  return {
    impulses,
    totalDvMs,
    annualDvMs: totalDvMs * (365 / Math.max(1, revs * orbit.periodDays)),
    meanResidualKm: residualSum / revs,
  };
}

function solve3(a: number[][], b: number[]): number[] {
  const m = a.map((row, i) => [...row, b[i]]);
  for (let col = 0; col < 3; col++) {
    let pivot = col;
    for (let row = col + 1; row < 3; row++) if (Math.abs(m[row][col]) > Math.abs(m[pivot][col])) pivot = row;
    [m[col], m[pivot]] = [m[pivot], m[col]];
    const p = m[col][col];
    if (Math.abs(p) < 1e-18) continue;
    for (let j = col; j < 4; j++) m[col][j] /= p;
    for (let row = 0; row < 3; row++) {
      if (row === col) continue;
      const factor = m[row][col];
      if (factor === 0) continue;
      for (let j = col; j < 4; j++) m[row][j] -= factor * m[col][j];
    }
  }
  return [m[0][3], m[1][3], m[2][3]];
}

export const normalizedToKm = (p: Vec3, system: Cr3bpSystem): Vec3 => [
  p[0] * system.distanceKm,
  p[1] * system.distanceKm,
  p[2] * system.distanceKm,
];

export const TU_TO_DAYS = (tu: number, system: Cr3bpSystem): number => (tu * system.timeUnitS) / 86400;

export const clampDv = (dv: number): number => clamp(dv, 0, 50);

export interface CislunarPreset {
  id: 'nrho' | 'em-l1-halo' | 'se-l2-halo';
  label: string;
  subtitle: string;
  system: Cr3bpSystem;
  lpoint: LPoint;
  z0: number;
  family: HaloFamily;
  periodHintTU: number;
  seed: { x0: number; vy0: number };
}

export const CISLUNAR_PRESETS: CislunarPreset[] = [
  {
    id: 'nrho',
    label: 'Gateway NRHO',
    subtitle: 'Earth-Moon L2 · 6.4 d near-rectilinear halo',
    system: EARTH_MOON_SYSTEM,
    lpoint: 'L2',
    z0: 0.18,
    family: 'nrho',
    periodHintTU: 1.48,
    seed: { x0: 1.0190961989535632, vy0: -0.09679466503305346 },
  },
  {
    id: 'em-l1-halo',
    label: 'Earth-Moon L1 Halo',
    subtitle: 'Cislunar gateway approach · 11.5 d halo',
    system: EARTH_MOON_SYSTEM,
    lpoint: 'L1',
    z0: 0.08,
    family: 'halo',
    periodHintTU: 2.64,
    seed: { x0: 0.9617747523342743, vy0: -0.46760196098040413 },
  },
  {
    id: 'se-l2-halo',
    label: 'Sun-Earth L2 Halo',
    subtitle: 'James Webb-class · 180 d halo',
    system: SUN_EARTH_SYSTEM,
    lpoint: 'L2',
    z0: 0.0033,
    family: 'halo',
    periodHintTU: 3.09,
    seed: { x0: 1.0110954517290078, vy0: -0.010323155703069608 },
  },
];
