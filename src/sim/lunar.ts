import { R_EARTH } from './constants';
import {
  EARTH_MOON_DISTANCE_KM,
  EARTH_MOON_MU,
  EARTH_MOON_TIME_UNIT_S,
  cr3bpDerivative,
  cr3bpInitialState,
  integrateRk45,
  jacobiConstant,
} from './integrators';
import { clamp, dot, norm, type Vec3 } from './vec';

export const MOON_RADIUS_KM = 1737.4;
export const MOON_SOI_KM = 66183;
export const LUNAR_DISTANCE_KM = EARTH_MOON_DISTANCE_KM;
export const LUNAR_V_UNIT = EARTH_MOON_DISTANCE_KM / EARTH_MOON_TIME_UNIT_S;
/** Numerically found translunar injection speed for a returning free-return trajectory. */
export const FREE_RETURN_TLI_VY_KM_S = 10.8936;
export const NOMINAL_CORRIDOR_DEG = -6;
export const CORRIDOR_TOLERANCE_DEG = 1.5;

export interface LunarPoint {
  t: number;
  r: Vec3;
  v: Vec3;
  moon: Vec3;
  moonDistanceKm: number;
  earthDistanceKm: number;
}

export interface LunarMetrics {
  periseleneKm: number;
  soiEntry: boolean;
  corridorDeg: number;
  peakG: number;
  peakHeatFluxMW: number;
  thermalLoadMJ: number;
  durationS: number;
  maxEarthDistanceKm: number;
  returned: boolean;
}

export interface LunarMission {
  points: LunarPoint[];
  metrics: LunarMetrics;
  jacobiDrift: number;
  initialVyKmS: number;
}

const ATMOSPHERE_SCALE_KM = 8.5;

const atmosphereDensity = (altitudeKm: number): number =>
  altitudeKm > 0 ? 1.225 * Math.exp(-altitudeKm / ATMOSPHERE_SCALE_KM) : 1.225;

/**
 * Integrate a translunar injection in the Earth-Moon CR3BP and package the
 * trajectory in Earth-centered inertial km with mission metrics.
 */
export function simulateLunarFreeReturn(vyKmS: number, tolerance = 1e-8, vxKmS = 0): LunarMission | null {
  const mu = EARTH_MOON_MU;
  const y0 = cr3bpInitialState(R_EARTH + 200, vyKmS);
  y0[3] += vxKmS / LUNAR_V_UNIT;
  const rhs = cr3bpDerivative(mu);
  const j0 = jacobiConstant(y0);
  const points: LunarPoint[] = [];
  const durationNormalized = 4.6;
  const chunks = 92;
  const chunk = durationNormalized / chunks;
  let y = y0;
  let t = 0;
  let periseleneKm = Infinity;
  let maxEarthDistanceKm = 0;
  let returned = false;
  let sawOutbound = false;
  let peakG = 0;
  let peakHeatFluxMW = 0;
  let thermalLoadMJ = 0;
  let corridorDeg = 0;
  let stopped = false;
  let lastCapture = -1;
  let lastEntryTime = -1;

  for (let c = 0; c < chunks && !stopped; c++) {
    const result = integrateRk45(rhs, y, t, t + chunk, {
      tolerance,
      maxStep: chunk / 30,
      minStep: 1e-10,
    });
    for (const sample of result.samples) {
      const [x, yy, z, vx, vy, vz] = sample.y;
      const ts = sample.t;
      const c0 = Math.cos(ts);
      const s0 = Math.sin(ts);
      const xe = x + mu;
      const rx = (xe * c0 - yy * s0) * EARTH_MOON_DISTANCE_KM;
      const ry = (xe * s0 + yy * c0) * EARTH_MOON_DISTANCE_KM;
      const rz = z * EARTH_MOON_DISTANCE_KM;
      const vix = vx - yy;
      const viy = vy + xe;
      const vX = (vix * c0 - viy * s0) * LUNAR_V_UNIT;
      const vY = (vix * s0 + viy * c0) * LUNAR_V_UNIT;
      const vZ = vz * LUNAR_V_UNIT;
      const moon: Vec3 = [c0 * EARTH_MOON_DISTANCE_KM, s0 * EARTH_MOON_DISTANCE_KM, 0];
      const earthDistanceKm = Math.hypot(rx, ry, rz);
      const moonDistanceKm = Math.hypot(rx - moon[0], ry - moon[1], rz - moon[2]);
      periseleneKm = Math.min(periseleneKm, moonDistanceKm - MOON_RADIUS_KM);
      maxEarthDistanceKm = Math.max(maxEarthDistanceKm, earthDistanceKm);
      const altitude = earthDistanceKm - R_EARTH;
      const speed = Math.hypot(vX, vY, vZ);

      if (altitude < 300 && altitude > -5) {
        const rho = atmosphereDensity(altitude);
        const speedMs = speed * 1000;
        const dragAccel = (0.5 * rho * speedMs * speedMs) / 110;
        const gravityAccel = (398600.4418 / earthDistanceKm ** 2) * 1000;
        peakG = Math.max(peakG, (dragAccel + gravityAccel) / 9.80665);
        const heatFlux = 1.83e-4 * Math.sqrt(rho / 0.5) * speedMs ** 3;
        peakHeatFluxMW = Math.max(peakHeatFluxMW, heatFlux / 1e6);
        if (lastEntryTime >= 0) {
          const dt = (ts - lastEntryTime) * EARTH_MOON_TIME_UNIT_S;
          thermalLoadMJ += (heatFlux / 1e6) * dt;
        }
        lastEntryTime = ts;
      }

      if (earthDistanceKm > MOON_SOI_KM * 4) sawOutbound = true;
      if (sawOutbound && earthDistanceKm < 30000) returned = true;

      if (sawOutbound && altitude < 130 && altitude > 0 && corridorDeg === 0) {
        const gamma = Math.asin(clamp(dot([rx, ry, rz], [vX, vY, vZ]) / (earthDistanceKm * speed), -1, 1)) * (180 / Math.PI);
        corridorDeg = gamma;
      }
      if (sawOutbound && altitude < 90) {
        stopped = true;
        break;
      }
      if (lastCapture < 0 || ts - lastCapture > 0.002 || altitude < 2000) {
        points.push({ t: ts * EARTH_MOON_TIME_UNIT_S, r: [rx, ry, rz], v: [vX, vY, vZ], moon, moonDistanceKm, earthDistanceKm });
        lastCapture = ts;
      }
    }
    if (stopped) break;
    const last = result.samples[result.samples.length - 1];
    y = last.y;
    t = last.t;
  }

  if (points.length < 10) return null;
  const jEnd = jacobiConstant(y);
  return {
    points,
    metrics: {
      periseleneKm,
      soiEntry: periseleneKm < MOON_SOI_KM,
      corridorDeg,
      peakG,
      peakHeatFluxMW,
      thermalLoadMJ,
      durationS: t * EARTH_MOON_TIME_UNIT_S,
      maxEarthDistanceKm,
      returned,
    },
    jacobiDrift: Math.abs((jEnd - j0) / j0),
    initialVyKmS: vyKmS,
  };
}

/** Interpolate the mission point at an absolute mission time (seconds). */
export function lunarPointAt(mission: LunarMission, t: number): LunarPoint | null {
  const points = mission.points;
  if (points.length === 0) return null;
  if (t <= points[0].t) return points[0];
  if (t >= points[points.length - 1].t) return points[points.length - 1];
  let lo = 0;
  let hi = points.length - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (points[mid].t < t) lo = mid;
    else hi = mid;
  }
  const a = points[lo];
  const b = points[hi];
  const f = (t - a.t) / Math.max(b.t - a.t, 1e-9);
  const mix = (u: Vec3, w: Vec3): Vec3 => [u[0] + (w[0] - u[0]) * f, u[1] + (w[1] - u[1]) * f, u[2] + (w[2] - u[2]) * f];
  return {
    t,
    r: mix(a.r, b.r),
    v: mix(a.v, b.v),
    moon: mix(a.moon, b.moon),
    moonDistanceKm: a.moonDistanceKm + (b.moonDistanceKm - a.moonDistanceKm) * f,
    earthDistanceKm: a.earthDistanceKm + (b.earthDistanceKm - a.earthDistanceKm) * f,
  };
}

export const moonPhaseRad = (t: number): number => (t / EARTH_MOON_TIME_UNIT_S) % (2 * Math.PI);

export const lunarNormalizedOffset = (earthDistanceKm: number): number => earthDistanceKm / EARTH_MOON_DISTANCE_KM;

export const normKm = norm;
