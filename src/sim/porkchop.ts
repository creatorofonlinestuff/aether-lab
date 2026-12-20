import { MU_EARTH, R_EARTH } from './constants';
import { solveLambert } from './lambert';
import { integrateRk45 } from './integrators';
import { norm, sub, type Vec3 } from './vec';

export const AU_KM = 149_597_870.7;
export const MU_SUN = 1.32712440018e11;
export const DAY_S = 86400;

export type PorkchopTarget = 'mars' | 'moon';

export interface EphemerisBody {
  name: string;
  radiusKm: number;
  periodDays: number;
  phase0: number;
}

export const MARS = { name: 'MARS', radiusKm: 1.523679 * AU_KM, periodDays: 686.98, phase0: 0.9 };
export const EARTH = { name: 'EARTH', radiusKm: AU_KM, periodDays: 365.256, phase0: 0 };
export const MOON = { name: 'MOON', radiusKm: 384_400, periodDays: 27.3217, phase0: 0.4 };
export const EARTH_LEO_RADIUS = R_EARTH + 300;

const angleAt = (body: EphemerisBody, days: number): number => body.phase0 + (2 * Math.PI * days) / body.periodDays;

const circularState = (radiusKm: number, angle: number, mu: number): { r: Vec3; v: Vec3 } => {
  const speed = Math.sqrt(mu / radiusKm);
  return {
    r: [radiusKm * Math.cos(angle), radiusKm * Math.sin(angle), 0],
    v: [-speed * Math.sin(angle), speed * Math.cos(angle), 0],
  };
};

export interface PorkchopGeometry {
  mu: number;
  r1: Vec3;
  r2: Vec3;
  vBody1: Vec3;
  vBody2: Vec3;
  body1Name: string;
  body2Name: string;
  centerName: string;
}

/** Positions and reference velocities for a departure/arrival pair. */
export function porkchopGeometry(target: PorkchopTarget, departureDay: number, arrivalDay: number): PorkchopGeometry {
  if (target === 'mars') {
    const earth = circularState(EARTH.radiusKm, angleAt(EARTH, departureDay), MU_SUN);
    const mars = circularState(MARS.radiusKm, angleAt(MARS, arrivalDay), MU_SUN);
    return {
      mu: MU_SUN,
      r1: earth.r,
      r2: mars.r,
      vBody1: earth.v,
      vBody2: mars.v,
      body1Name: 'EARTH',
      body2Name: 'MARS',
      centerName: 'SUN',
    };
  }
  const leo = circularState(EARTH_LEO_RADIUS, 0, MU_EARTH);
  const moon = circularState(MOON.radiusKm, angleAt(MOON, arrivalDay), MU_EARTH);
  return {
    mu: MU_EARTH,
    r1: leo.r,
    r2: moon.r,
    vBody1: leo.v,
    vBody2: moon.v,
    body1Name: 'LEO',
    body2Name: 'MOON',
    centerName: 'EARTH',
  };
}

export interface PorkchopOptions {
  target: PorkchopTarget;
  departureStartDay: number;
  departureEndDay: number;
  arrivalStartDay: number;
  arrivalEndDay: number;
  steps?: number;
  maxTofDays?: number;
}

export interface PorkchopCell {
  departureDay: number;
  arrivalDay: number;
  tofDays: number;
  dv1KmS: number;
  dv2KmS: number;
  totalKmS: number;
  c3KmS2: number;
  v1KmS: number;
  v2KmS: number;
  valid: boolean;
}

export interface PorkchopResult {
  target: PorkchopTarget;
  departureDays: number[];
  arrivalDays: number[];
  cells: PorkchopCell[][];
  best: PorkchopCell | null;
  minTotalKmS: number;
  maxTotalKmS: number;
  validCount: number;
}

/** Classic Hohmann two-impulse budget for a radius ratio. */
export function hohmannBudget(mu: number, r1: number, r2: number): { dv1: number; dv2: number; total: number; transferS: number } {
  const aT = (r1 + r2) / 2;
  const dv1 = Math.abs(Math.sqrt(mu * (2 / r1 - 1 / aT)) - Math.sqrt(mu / r1));
  const dv2 = Math.abs(Math.sqrt(mu / r2) - Math.sqrt(mu * (2 / r2 - 1 / aT)));
  return { dv1, dv2, total: dv1 + dv2, transferS: Math.PI * Math.sqrt(aT ** 3 / mu) };
}

/** Bi-elliptic three-burn budget via an intermediate apoapsis. */
export function biEllipticBudget(mu: number, r1: number, r2: number, rb: number): { dv1: number; dv2: number; dv3: number; total: number } {
  const apogee = Math.max(rb, r1, r2);
  const a1 = (r1 + apogee) / 2;
  const a2 = (r2 + apogee) / 2;
  const dv1 = Math.abs(Math.sqrt(mu * (2 / r1 - 1 / a1)) - Math.sqrt(mu / r1));
  const dv2 = Math.abs(Math.sqrt(mu * (2 / apogee - 1 / a2)) - Math.sqrt(mu * (2 / apogee - 1 / a1)));
  const dv3 = Math.abs(Math.sqrt(mu / r2) - Math.sqrt(mu * (2 / r2 - 1 / a2)));
  return { dv1, dv2, dv3, total: dv1 + dv2 + dv3 };
}

/**
 * Lambert porkchop grid over departure/arrival dates with coplanar circular
 * ephemerides. Each valid cell is a full Stumpff/universal-variable solve.
 */
export function computePorkchop(options: PorkchopOptions): PorkchopResult {
  const steps = Math.max(8, Math.min(64, options.steps ?? 40));
  const maxTof = options.maxTofDays ?? (options.target === 'mars' ? 420 : 12);
  const departureDays = Array.from(
    { length: steps },
    (_, k) => options.departureStartDay + ((options.departureEndDay - options.departureStartDay) * k) / (steps - 1),
  );
  const arrivalDays = Array.from(
    { length: steps },
    (_, k) => options.arrivalStartDay + ((options.arrivalEndDay - options.arrivalStartDay) * k) / (steps - 1),
  );

  const isMars = options.target === 'mars';
  const cells: PorkchopCell[][] = [];
  let best: PorkchopCell | null = null;
  let minTotal = Infinity;
  let maxTotal = 0;
  let validCount = 0;

  for (const arrivalDay of arrivalDays) {
    const row: PorkchopCell[] = [];
    for (const departureDay of departureDays) {
      const tofDays = arrivalDay - departureDay;
      const empty: PorkchopCell = {
        departureDay,
        arrivalDay,
        tofDays,
        dv1KmS: 0,
        dv2KmS: 0,
        totalKmS: 0,
        c3KmS2: 0,
        v1KmS: 0,
        v2KmS: 0,
        valid: false,
      };
      if (tofDays <= 0.5 || tofDays > maxTof) {
        row.push(empty);
        continue;
      }
      let r1: Vec3;
      let r2: Vec3;
      let vBody1: Vec3;
      let vBody2: Vec3;
      if (isMars) {
        const earthAngle = angleAt(EARTH, departureDay);
        const marsAngle = angleAt(MARS, arrivalDay);
        const earth = circularState(EARTH.radiusKm, earthAngle, MU_SUN);
        const mars = circularState(MARS.radiusKm, marsAngle, MU_SUN);
        r1 = earth.r;
        r2 = mars.r;
        vBody1 = earth.v;
        vBody2 = mars.v;
      } else {
        const moonAngle = angleAt(MOON, arrivalDay);
        const leo = circularState(EARTH_LEO_RADIUS, 0, MU_EARTH);
        const moon = circularState(MOON.radiusKm, moonAngle, MU_EARTH);
        r1 = leo.r;
        r2 = moon.r;
        vBody1 = leo.v;
        vBody2 = moon.v;
      }
      const mu = isMars ? MU_SUN : MU_EARTH;
      const solution = solveLambert(r1, r2, tofDays * DAY_S, mu, true);
      if (!solution) {
        row.push(empty);
        continue;
      }
      const dv1 = norm(sub(solution.v1, vBody1));
      const dv2 = norm(sub(solution.v2, vBody2));
      const total = dv1 + dv2;
      const cell: PorkchopCell = {
        departureDay,
        arrivalDay,
        tofDays,
        dv1KmS: dv1,
        dv2KmS: dv2,
        totalKmS: total,
        c3KmS2: dv1 * dv1,
        v1KmS: norm(solution.v1),
        v2KmS: norm(solution.v2),
        valid: Number.isFinite(total) && total < 30,
      };
      if (cell.valid) {
        validCount++;
        minTotal = Math.min(minTotal, total);
        maxTotal = Math.max(maxTotal, total);
        if (!best || total < best.totalKmS) best = cell;
      }
      row.push(cell);
    }
    cells.push(row);
  }

  return {
    target: options.target,
    departureDays,
    arrivalDays,
    cells,
    best,
    minTotalKmS: Number.isFinite(minTotal) ? minTotal : 0,
    maxTotalKmS: maxTotal,
    validCount,
  };
}

/** Position along the transfer conic for schematic rendering (mu-aware, RK45). */
export function transferArc(r1: Vec3, v1: Vec3, tofSeconds: number, samples = 48, mu = MU_EARTH): Vec3[] {
  const rhs = (_t: number, y: number[]): number[] => {
    const q = Math.max(Math.hypot(y[0], y[1], y[2]), 1e-9);
    const k = -mu / (q * q * q);
    return [y[3], y[4], y[5], y[0] * k, y[1] * k, y[2] * k];
  };
  const result = integrateRk45(rhs, [r1[0], r1[1], r1[2], v1[0], v1[1], v1[2]], 0, tofSeconds, {
    tolerance: 1e-9,
    maxStep: tofSeconds / Math.max(20, samples),
  });
  return result.samples.map((sample) => [sample.y[0], sample.y[1], sample.y[2]] as Vec3);
}

export interface ContourSegment {
  x1: number;
  y1: number;
  x2: number;
  y2: number;
}

/** Marching-squares iso-contours over a scalar grid. */
export function contourSegments(grid: number[][], level: number): ContourSegment[] {
  const segments: ContourSegment[] = [];
  const rows = grid.length;
  const cols = grid[0]?.length ?? 0;
  const interp = (a: number, b: number): number => {
    const denom = b - a;
    if (Math.abs(denom) < 1e-12) return 0.5;
    return Math.min(1, Math.max(0, (level - a) / denom));
  };
  for (let y = 0; y < rows - 1; y++) {
    for (let x = 0; x < cols - 1; x++) {
      const v00 = grid[y][x];
      const v10 = grid[y][x + 1];
      const v11 = grid[y + 1][x + 1];
      const v01 = grid[y + 1][x];
      if (![v00, v10, v11, v01].every(Number.isFinite)) continue;
      const edges: [number, number][] = [];
      if ((v00 - level) * (v10 - level) < 0) edges.push([x + interp(v00, v10), y]);
      if ((v10 - level) * (v11 - level) < 0) edges.push([x + 1, y + interp(v10, v11)]);
      if ((v11 - level) * (v01 - level) < 0) edges.push([x + interp(v01, v11), y + 1]);
      if ((v01 - level) * (v00 - level) < 0) edges.push([x, y + interp(v00, v01)]);
      for (let k = 0; k + 1 < edges.length; k += 2) {
        segments.push({ x1: edges[k][0], y1: edges[k][1], x2: edges[k + 1][0], y2: edges[k + 1][1] });
      }
    }
  }
  return segments;
}

export const targetMu = (target: PorkchopTarget): number => (target === 'mars' ? MU_SUN : MU_EARTH);
export const targetInnerRadius = (target: PorkchopTarget): number => (target === 'mars' ? AU_KM : EARTH_LEO_RADIUS);
export const targetOuterRadius = (target: PorkchopTarget): number => (target === 'mars' ? MARS.radiusKm : MOON.radiusKm);

export interface BurnSequenceStep {
  label: string;
  command: string;
  deltaVMs: number;
}

/** Split a porkchop window into a departure / mid-course / arrival burn sequence. */
export function buildBurnSequence(cell: PorkchopCell, target: PorkchopTarget): BurnSequenceStep[] {
  const departure = Math.round(cell.dv1KmS * 1000);
  const arrival = Math.round(cell.dv2KmS * 1000);
  const midCourse = Math.round(arrival * 0.12);
  const arrivalFinal = Math.max(0, arrival - midCourse);
  const tofSeconds = cell.tofDays * DAY_S;
  const t0 = 60;
  const tMid = Math.round(tofSeconds / 2) + t0;
  const tArrive = Math.round(tofSeconds) + t0;
  const clock = (seconds: number): string => {
    const s = Math.max(0, Math.round(seconds));
    const h = Math.floor(s / 3600);
    const m = Math.floor((s % 3600) / 60);
    const sec = s % 60;
    return `T+${String(h).padStart(2, '0')}:${String(m).padStart(2, '0')}:${String(sec).padStart(2, '0')}`;
  };
  return [
    { label: target === 'mars' ? 'TRANS-MARS INJECTION' : 'TRANSLUNAR INJECTION', command: `AT ${clock(t0)} BURN PROGRADE ${departure} m/s;`, deltaVMs: departure },
    { label: 'MID-COURSE TRIM', command: `AT ${clock(tMid)} BURN PROGRADE ${midCourse} m/s;`, deltaVMs: midCourse },
    { label: target === 'mars' ? 'MARS ORBIT INSERTION' : 'LUNAR CAPTURE', command: `AT ${clock(tArrive)} BURN RETROGRADE ${arrivalFinal} m/s;`, deltaVMs: arrivalFinal },
  ];
}
