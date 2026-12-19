import { DEG, G0, MU_EARTH, R_EARTH } from './constants';

export interface StageSpec {
  ispSeconds: number;
  wetMassKg: number;
  dryMassKg: number;
}

export interface HohmannResult {
  dv1KmS: number;
  dv2KmS: number;
  totalKmS: number;
  transferTimeS: number;
}

export interface BiEllipticResult extends HohmannResult {
  apogeeRadiusKm: number;
}

export function tsiolkovskyDeltaV(stage: StageSpec): number {
  if (stage.dryMassKg <= 0 || stage.wetMassKg <= stage.dryMassKg) return 0;
  return stage.ispSeconds * G0 * Math.log(stage.wetMassKg / stage.dryMassKg);
}

/** Launch azimuth (from north) from sin(A) = cos(i) / cos(lat). Null when the plane is unreachable. */
export function launchAzimuth(inclinationDeg: number, latitudeDeg: number): number | null {
  const sinAz = Math.cos(inclinationDeg * DEG) / Math.cos(latitudeDeg * DEG);
  if (Math.abs(sinAz) > 1) return null;
  return Math.asin(sinAz) / DEG;
}

export function hohmannTransfer(r1Km: number, r2Km: number): HohmannResult {
  const aTransfer = (r1Km + r2Km) / 2;
  const v1 = Math.sqrt(MU_EARTH / r1Km);
  const v2 = Math.sqrt(MU_EARTH / r2Km);
  const vPerigee = Math.sqrt(MU_EARTH * (2 / r1Km - 1 / aTransfer));
  const vApogee = Math.sqrt(MU_EARTH * (2 / r2Km - 1 / aTransfer));
  const dv1 = Math.abs(vPerigee - v1);
  const dv2 = Math.abs(v2 - vApogee);
  return {
    dv1KmS: dv1,
    dv2KmS: dv2,
    totalKmS: dv1 + dv2,
    transferTimeS: Math.PI * Math.sqrt(aTransfer ** 3 / MU_EARTH),
  };
}

export function biEllipticTransfer(r1Km: number, r2Km: number, apogeeRadiusKm: number): BiEllipticResult {
  const rb = Math.max(apogeeRadiusKm, r1Km, r2Km);
  const a1 = (r1Km + rb) / 2;
  const a2 = (r2Km + rb) / 2;
  const v1 = Math.sqrt(MU_EARTH / r1Km);
  const v2 = Math.sqrt(MU_EARTH / r2Km);
  const v1p = Math.sqrt(MU_EARTH * (2 / r1Km - 1 / a1));
  const vB1 = Math.sqrt(MU_EARTH * (2 / rb - 1 / a1));
  const vB2 = Math.sqrt(MU_EARTH * (2 / rb - 1 / a2));
  const v2a = Math.sqrt(MU_EARTH * (2 / r2Km - 1 / a2));
  const dv1 = Math.abs(v1p - v1);
  const dv2 = Math.abs(vB2 - vB1);
  const dv3 = Math.abs(v2 - v2a);
  const t1 = Math.PI * Math.sqrt(a1 ** 3 / MU_EARTH);
  const t2 = Math.PI * Math.sqrt(a2 ** 3 / MU_EARTH);
  return {
    dv1KmS: dv1,
    dv2KmS: dv2 + 0,
    totalKmS: dv1 + dv2 + dv3,
    transferTimeS: t1 + t2,
    apogeeRadiusKm: rb,
  };
}

export interface LaunchRequest {
  inclinationDeg: number;
  latitudeDeg: number;
  targetAltitudeKm: number;
  stages: StageSpec[];
}

export interface LaunchResponse {
  azimuthDeg: number | null;
  stageDeltaVKmS: number[];
  totalDeltaVKmS: number;
  hohmann: HohmannResult;
  biElliptic: BiEllipticResult;
  feasible: boolean;
  note: string;
}

const LEO_RADIUS = R_EARTH + 200;

export function optimizeLaunch(req: LaunchRequest): LaunchResponse {
  const azimuth = launchAzimuth(req.inclinationDeg, req.latitudeDeg);
  const stageDeltaV = req.stages.map(tsiolkovskyDeltaV);
  const total = stageDeltaV.reduce((a, b) => a + b, 0);
  const targetRadius = R_EARTH + req.targetAltitudeKm;
  const hohmann = hohmannTransfer(LEO_RADIUS, targetRadius);
  const biElliptic = biEllipticTransfer(LEO_RADIUS, targetRadius, targetRadius * 3);
  const feasible = azimuth !== null && total / 1000 >= hohmann.totalKmS;
  return {
    azimuthDeg: azimuth,
    stageDeltaVKmS: stageDeltaV.map((v) => v / 1000),
    totalDeltaVKmS: total / 1000,
    hohmann,
    biElliptic,
    feasible,
    note:
      azimuth === null
        ? 'Inclination below launch-site latitude: plane change during ascent required.'
        : feasible
          ? 'Launch azimuth reachable; stack has sufficient delta-v margin.'
          : 'Stack delta-v below Hohmann requirement: add propellant or stage.',
  };
}
