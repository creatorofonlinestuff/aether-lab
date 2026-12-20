import { R_EARTH } from './constants';
import { clamp, dot, norm, sub, type Vec3 } from './vec';

export const C_KM_S = 299792.458;

/**
 * Relativistic Doppler factor f' = f sqrt((1 - β)/(1 + β)).
 * radialVelocity > 0 means receding (frequency drops), < 0 approaching.
 */
export function relativisticDoppler(emitHz: number, radialVelocityKmS: number): number {
  const beta = radialVelocityKmS / C_KM_S;
  const b = clamp(beta, -0.999, 0.999);
  return emitHz * Math.sqrt((1 - b) / (1 + b));
}

export function classicalDoppler(emitHz: number, radialVelocityKmS: number): number {
  return emitHz * (C_KM_S / (C_KM_S + radialVelocityKmS));
}

/** Radial component of target velocity away from the observer. */
export function radialVelocityKmS(observer: Vec3, target: Vec3, targetVelocity: Vec3): number {
  const rel = sub(target, observer);
  const distance = norm(rel);
  if (distance < 1e-9) return 0;
  return dot(targetVelocity, [rel[0] / distance, rel[1] / distance, rel[2] / distance]);
}

export interface EclipseState {
  factor: number;
  umbra: boolean;
  penumbra: boolean;
}

const SUN_RADIUS_KM = 695700;
const SUN_DISTANCE_KM = 149.6e6;

/**
 * Cylindrical/conical Earth shadow: full umbra blocks the solar disk,
 * penumbra attenuates it, sunlight outside restores full array power.
 */
export function eclipseFactor(
  satPos: Vec3,
  sunDir: Vec3,
  earthRadius = R_EARTH,
  sunRadius = SUN_RADIUS_KM,
  sunDistance = SUN_DISTANCE_KM,
): EclipseState {
  const alongSun = dot(satPos, sunDir);
  if (alongSun >= 0) return { factor: 1, umbra: false, penumbra: false };
  const behind = -alongSun;
  const perpendicular = Math.sqrt(Math.max(0, dot(satPos, satPos) - alongSun * alongSun));
  const umbraRadius = earthRadius - behind * ((sunRadius - earthRadius) / sunDistance);
  const penumbraRadius = earthRadius + behind * ((sunRadius + earthRadius) / sunDistance);
  if (perpendicular <= umbraRadius) return { factor: 0, umbra: true, penumbra: false };
  if (perpendicular >= penumbraRadius) return { factor: 1, umbra: false, penumbra: false };
  const factor = (perpendicular - umbraRadius) / Math.max(penumbraRadius - umbraRadius, 1e-9);
  return { factor: clamp(factor, 0, 1), umbra: false, penumbra: true };
}

export interface PowerTelemetry {
  soc: number;
  tempC: number;
  solarW: number;
  loadW: number;
  netW: number;
  eclipse: EclipseState;
}

const BATTERY_WH = 3200;
const LOAD_W = 380;
const ARRAY_W = 900;

export function initialPower(): PowerTelemetry {
  return {
    soc: 0.92,
    tempC: 18,
    solarW: ARRAY_W,
    loadW: LOAD_W,
    netW: ARRAY_W - LOAD_W,
    eclipse: { factor: 1, umbra: false, penumbra: false },
  };
}

/** Integrate battery state of charge and a first-order thermal model. */
export function stepPower(previous: PowerTelemetry, dtSeconds: number, eclipse: EclipseState): PowerTelemetry {
  const solarW = ARRAY_W * eclipse.factor;
  const netW = solarW - LOAD_W;
  const soc = clamp(previous.soc + (netW * dtSeconds) / 3600 / BATTERY_WH, 0, 1);
  const targetTemp = 16 + 26 * eclipse.factor - 14 * (1 - eclipse.factor);
  const tau = eclipse.umbra ? 2100 : 3600;
  const tempC = previous.tempC + (targetTemp - previous.tempC) * (1 - Math.exp(-dtSeconds / tau));
  return { soc, tempC, solarW, loadW: LOAD_W, netW, eclipse };
}

/** Map an RF carrier shift to an audible tone for the mission sonification. */
export function dopplerTone(emitHz: number, observedHz: number, baseToneHz = 220): number {
  const shift = observedHz - emitHz;
  return baseToneHz + clamp(shift / 40, -80, 120);
}
