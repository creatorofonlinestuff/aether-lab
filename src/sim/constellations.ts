import { C_LIGHT_KM_S, DEG, MU_EARTH, R_EARTH, TWO_PI } from './constants';
import { eciToEcef, elementsAtTime, stateFromElements, type Orbit } from './orbit';
import type { Vec3 } from './vec';

export type SatelliteKind = 'navic' | 'leo' | 'transfer' | 'kessler' | 'payload' | 'station';

export interface MissionSat {
  id: string;
  name: string;
  kind: SatelliteKind;
  color: string;
  orbit: Orbit;
  massKg: number;
  alive: boolean;
}

let counter = 0;
export const nextSatId = (prefix = 'SAT'): string => `${prefix}-${++counter}`;

export function makeSat(
  name: string,
  orbit: Orbit,
  kind: SatelliteKind,
  color: string,
  massKg = 1500,
  id?: string,
): MissionSat {
  return { id: id ?? nextSatId(kind.toUpperCase()), name, orbit, kind, color, massKg, alive: true };
}

export const NAVIC_COLOR = '#f5a742';
export const LEO_COLOR = '#4fd8ff';
export const TRANSFER_COLOR = '#f5a742';
export const KESSLER_COLOR = '#ff5c7a';
export const PAYLOAD_COLOR = '#34d399';

/** NavIC / IRNSS: 3 GEO + 4 IGSO satellites in the 55 deg / 111.75 deg slots. */
export function navicConstellation(epoch = 0): MissionSat[] {
  const aGeo = 42164.0;
  const sats: MissionSat[] = [];
  const geoSlots = [32.5, 83.0, 131.5, 129.5];
  const geoIds = ['IRNSS-1F', 'IRNSS-1G', 'NVS-02', 'IRNSS-1A'];
  for (let k = 0; k < 3; k++) {
    sats.push(
      makeSat(geoIds[k], {
        a: aGeo,
        e: 0.0012,
        i: 0.6 * DEG,
        raan: 0,
        argp: 0,
        M: geoSlots[k] * DEG,
        epoch,
      }, 'navic', NAVIC_COLOR, 1425),
    );
  }
  const igso = ['IRNSS-1B', 'IRNSS-1C', 'NVS-01', 'IRNSS-1I'];
  for (let k = 0; k < 4; k++) {
    sats.push(
      makeSat(igso[k], {
        a: aGeo,
        e: 0.0024,
        i: 29 * DEG,
        raan: (55 + k * 56.25) * DEG,
        argp: 270 * DEG,
        M: (k * 90 + 20) * DEG,
        epoch,
      }, 'navic', NAVIC_COLOR, 1425),
    );
  }
  return sats;
}

export function navicGroundTrackLongitude(orbit: Orbit, t: number): number {
  const elapsed = t - orbit.epoch;
  const n = Math.sqrt(MU_EARTH / orbit.a ** 3);
  const meanLon = orbit.raan + orbit.argp + orbit.M + n * elapsed;
  const earthRot = 7.2921159e-5 * (t - orbit.epoch);
  let lon = ((meanLon - earthRot) * 180) / Math.PI;
  lon = ((lon + 180) % 360 + 360) % 360 - 180;
  return lon;
}

/** Walker Delta LEO shell with totalSat satellites. */
export function walkerDeltaConstellation(
  planes: number,
  perPlane: number,
  altitudeKm: number,
  inclinationDeg: number,
  epoch = 0,
  color = LEO_COLOR,
): MissionSat[] {
  const a = R_EARTH + altitudeKm;
  const sats: MissionSat[] = [];
  const total = planes * perPlane;
  for (let p = 0; p < planes; p++) {
    for (let s = 0; s < perPlane; s++) {
      sats.push(
        makeSat(
          `LEO-${String(p + 1).padStart(2, '0')}${String.fromCharCode(65 + (s % 26))}`,
          {
            a,
            e: 0.0004,
            i: inclinationDeg * DEG,
            raan: (p / planes) * TWO_PI,
            argp: 0,
            M: (s / perPlane) * TWO_PI + (p / total) * TWO_PI,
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

/** ECEF position of a satellite at time t, given Earth rotation angle. */
export function satelliteEcef(sat: MissionSat, t: number): Vec3 {
  const el = elementsAtTime(sat.orbit, t);
  return eciToEcef(stateFromElements(el).r, t);
}

export const KM_PER_MS_AT_C = C_LIGHT_KM_S / 1000;
