import { DEG, MU_EARTH, RAD, R_EARTH, TWO_PI } from './constants';
import { eciToEcef, elementsAtTime, stateFromElements } from './orbit';
import { groundStationEcef, type GroundStation } from './groundStations';
import { makeSat, type MissionSat } from './constellations';
import { clamp, dot, norm, scale, sub, type Vec3 } from './vec';

/**
 * Walker-Delta shell definition using the standard i : T / P / F notation.
 * T total satellites, P equally spaced planes, F the relative phasing factor.
 */
export interface WalkerSpec {
  inclinationDeg: number;
  totalSats: number;
  planes: number;
  phaseFactor: number;
  altitudeKm: number;
  epoch?: number;
}

export interface CoverageCone {
  altitudeKm: number;
  minElevationDeg: number;
  /** Earth central angle from the sub-satellite point to the horizon of the cone. */
  centralAngleDeg: number;
  footprintRadiusKm: number;
  footprintAreaMkm2: number;
}

export interface StationAccess {
  stationId: string;
  stationName: string;
  visible: number;
  bestElevationDeg: number;
  nearestKm: number;
}

export interface CrosslinkEdge {
  a: string;
  b: string;
  distanceKm: number;
  latencyMs: number;
}

export interface ConstellationSummary {
  count: number;
  planes: number;
  perPlane: number;
  altitudeKm: number;
  periodMin: number;
  crosslinks: number;
  meanLinkKm: number;
  stationAccess: StationAccess[];
}

export function walkerNotation(spec: WalkerSpec): string {
  const planes = Math.max(1, Math.round(spec.planes));
  const perPlane = Math.max(1, Math.floor(Math.max(planes, Math.round(spec.totalSats)) / planes));
  return `${spec.inclinationDeg.toFixed(1)}\u00b0:${planes * perPlane}/${planes}/${spec.phaseFactor}`;
}

/** Build a Walker-Delta constellation with F phasing between adjacent planes. */
export function buildWalkerConstellation(spec: WalkerSpec, color = '#4fd8ff'): MissionSat[] {
  const planes = Math.max(1, Math.round(spec.planes));
  const total = Math.max(planes, Math.round(spec.totalSats));
  const perPlane = Math.max(1, Math.floor(total / planes));
  const a = R_EARTH + Math.max(120, spec.altitudeKm);
  const epoch = spec.epoch ?? 0;
  const sats: MissionSat[] = [];
  for (let p = 0; p < planes; p++) {
    for (let s = 0; s < perPlane; s++) {
      sats.push(
        makeSat(
          `WD-${String(p + 1).padStart(2, '0')}${String.fromCharCode(65 + (s % 26))}`,
          {
            a,
            e: 0.0004,
            i: spec.inclinationDeg * DEG,
            raan: (p / planes) * TWO_PI,
            argp: 0,
            M: ((s / perPlane) + (p * spec.phaseFactor) / total) * TWO_PI,
            epoch,
          },
          'leo',
          color,
          260,
        ),
      );
    }
  }
  return sats;
}

/** Minimum-elevation visibility cone: psi = acos(R cos e / r) - e. */
export function coverageCone(altitudeKm: number, minElevationDeg = 10): CoverageCone {
  const r = R_EARTH + Math.max(0, altitudeKm);
  const eps = clamp(minElevationDeg, -5, 89) * DEG;
  const central = Math.acos(clamp((R_EARTH / r) * Math.cos(eps), -1, 1)) - eps;
  const psi = Math.max(0, central);
  return {
    altitudeKm,
    minElevationDeg,
    centralAngleDeg: psi * RAD,
    footprintRadiusKm: R_EARTH * psi,
    footprintAreaMkm2: 2 * Math.PI * R_EARTH * R_EARTH * (1 - Math.cos(psi)) / 1e6,
  };
}

function satEcef(sat: MissionSat, t: number): Vec3 {
  const el = elementsAtTime(sat.orbit, t);
  return eciToEcef(stateFromElements(el).r, t);
}

/** Ground-station access for every station in the list at time t. */
export function stationAccess(
  sats: MissionSat[],
  stations: GroundStation[],
  t: number,
  minElevationDeg = 10,
): StationAccess[] {
  const positions = sats.map((sat) => ({ id: sat.id, pos: satEcef(sat, t) }));
  return stations.map((station) => {
    const site = groundStationEcef(station);
    const up = scale(site, 1 / Math.max(norm(site), 1e-9));
    let visible = 0;
    let best = -90;
    let nearest = Infinity;
    for (const { pos } of positions) {
      const los = sub(pos, site);
      const range = norm(los);
      if (range < 1e-6) continue;
      const elevation = Math.asin(clamp(dot(los, up) / range, -1, 1)) * RAD;
      if (elevation >= minElevationDeg) visible++;
      best = Math.max(best, elevation);
      nearest = Math.min(nearest, range);
    }
    return {
      stationId: station.id,
      stationName: station.name,
      visible,
      bestElevationDeg: best,
      nearestKm: Number.isFinite(nearest) ? nearest : 0,
    };
  });
}

/** True when the segment a-b does not intersect a sphere of the given radius. */
export function segmentClearsEarth(a: Vec3, b: Vec3, radius = R_EARTH + 80): boolean {
  const d = sub(b, a);
  const len2 = dot(d, d);
  if (len2 < 1e-12) return norm(a) > radius;
  const t = clamp(-dot(a, d) / len2, 0, 1);
  const closest: Vec3 = [a[0] + d[0] * t, a[1] + d[1] * t, a[2] + d[2] * t];
  return norm(closest) > radius;
}

/** Optical inter-satellite links with Earth occultation and range gating. */
export function laserCrosslinks(sats: MissionSat[], t: number, maxRangeKm: number): CrosslinkEdge[] {
  const positions = sats.map((sat) => {
    const el = elementsAtTime(sat.orbit, t);
    return { id: sat.id, pos: stateFromElements(el).r };
  });
  const edges: CrosslinkEdge[] = [];
  for (let i = 0; i < positions.length; i++) {
    for (let j = i + 1; j < positions.length; j++) {
      const a = positions[i];
      const b = positions[j];
      const distanceKm = norm(sub(b.pos, a.pos));
      if (distanceKm > maxRangeKm) continue;
      if (!segmentClearsEarth(a.pos, b.pos)) continue;
      edges.push({ a: a.id, b: b.id, distanceKm, latencyMs: (distanceKm / 299792.458) * 1000 });
    }
  }
  return edges;
}

export function summarizeConstellation(
  spec: WalkerSpec,
  sats: MissionSat[],
  stations: GroundStation[],
  t: number,
  maxRangeKm = 4200,
  minElevationDeg = 10,
): ConstellationSummary {
  const links = laserCrosslinks(sats, t, maxRangeKm);
  const meanLinkKm = links.length === 0 ? 0 : links.reduce((sum, edge) => sum + edge.distanceKm, 0) / links.length;
  const periodMin = (TWO_PI * Math.sqrt((R_EARTH + spec.altitudeKm) ** 3 / MU_EARTH)) / 60;
  return {
    count: sats.length,
    planes: spec.planes,
    perPlane: Math.floor(spec.totalSats / Math.max(1, spec.planes)),
    altitudeKm: spec.altitudeKm,
    periodMin,
    crosslinks: links.length,
    meanLinkKm,
    stationAccess: stationAccess(sats, stations, t, minElevationDeg),
  };
}
