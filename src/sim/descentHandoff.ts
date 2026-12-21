/**
 * CR3BP to powered-descent handoff.
 *
 * Converts an Earth-Moon synodic state [r, v] into a Moon-centred local ENU
 * frame suitable for `LunarLandingConfig`. The rotating-frame velocity is
 * corrected by omega x d before the frame rotation, so the local velocity is
 * the true Moon-relative inertial velocity.
 *
 * Units in: normalized CR3BP (distance in system units, time in TU).
 * Units out: km, km/s and a landing configuration in m, m/s.
 */

import { jacobiConstant } from './cr3bp';
import type { Cr3bpSystem } from './cislunar';
import type { LunarLandingConfig, Vec3 } from './lunarLandingGnc';

export interface CislunarHandoff {
  /** Moon-centred position in the local ENU frame (pad is the sub-vehicle point). */
  positionKm: Vec3;
  /** Moon-relative inertial velocity expressed in ENU. */
  velocityKmS: Vec3;
  altitudeKm: number;
  rangeKm: number;
  jacobi: number;
  frame: { east: Vec3; north: Vec3; up: Vec3 };
}

const dot = (a: Vec3, b: Vec3): number => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const norm = (v: Vec3): number => Math.hypot(v[0], v[1], v[2]);
const normalize = (v: Vec3): Vec3 => {
  const n = norm(v) || 1;
  return [v[0] / n, v[1] / n, v[2] / n];
};
const cross = (a: Vec3, b: Vec3): Vec3 => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];

/** Moon-relative state in a local east-north-up frame at the sub-vehicle point. */
export function moonRelativeFromCr3bp(state: number[], system: Cr3bpSystem): CislunarHandoff {
  const mu = system.mu;
  const d: Vec3 = [state[0] - (1 - mu), state[1], state[2]];
  const range = Math.max(norm(d), 1e-12);
  const up = normalize(d);
  let east = cross([0, 0, 1], up);
  if (norm(east) < 1e-9) east = [1, 0, 0];
  east = normalize(east);
  const north = normalize(cross(up, east));
  // Inertial velocity relative to the Moon: v_rot + omega x d, omega = z.
  const relative: Vec3 = [state[3] - d[1], state[4] + d[0], state[5]];
  const positionScale = system.distanceKm;
  const velocityScale = system.distanceKm / system.timeUnitS;
  const altitudeKm = range * positionScale - system.secondaryRadiusKm;
  return {
    positionKm: [0, 0, altitudeKm],
    velocityKmS: [
      dot(relative, east) * velocityScale,
      dot(relative, north) * velocityScale,
      dot(relative, up) * velocityScale,
    ],
    altitudeKm,
    rangeKm: range * positionScale,
    jacobi: jacobiConstant(state.slice(0, 6), mu),
    frame: { east, north, up },
  };
}

export interface HandoffOptions {
  massKg?: number;
  dryMassKg?: number;
  thrustMaxN?: number;
  thrustMinN?: number;
  ispS?: number;
  tiltDeg?: number;
  glideslopeFromVerticalDeg?: number;
  nodes?: number;
}

export interface DescentHandoff {
  config: LunarLandingConfig;
  handoff: CislunarHandoff;
  timeOfFlightHintS: number;
}

/**
 * Build a landing configuration from a CR3BP state. The time-of-flight hint
 * brakes the Moon-relative speed at the available thrust margin and then
 * descends the remaining altitude at a conservative 1 m/s.
 */
export function landingConfigFromCr3bp(state: number[], system: Cr3bpSystem, options: HandoffOptions = {}): DescentHandoff {
  const handoff = moonRelativeFromCr3bp(state, system);
  const massKg = options.massKg ?? 1500;
  const thrustMaxN = options.thrustMaxN ?? 16000;
  const thrustMinN = options.thrustMinN ?? 1000;
  const gravity = 1.625;
  const speedMS = norm(handoff.velocityKmS) * 1000;
  const usableAccel = Math.max(0.2, thrustMaxN / massKg - gravity);
  const altitudeM = Math.max(handoff.altitudeKm * 1000, 50);
  const brakingS = speedMS / usableAccel;
  const descentS = altitudeM / 5; // conservative 5 m/s terminal descent
  const timeOfFlightHintS = Math.min(900, Math.max(120, brakingS + descentS));
  const config: LunarLandingConfig = {
    initialState: {
      positionM: handoff.positionKm.map((value) => value * 1000) as Vec3,
      velocityMS: handoff.velocityKmS.map((value) => value * 1000) as Vec3,
      massKg,
    },
    dryMassKg: options.dryMassKg ?? 700,
    thrustMaxN,
    thrustMinN,
    ispS: options.ispS ?? 311,
    gravityMS2: gravity,
    tiltDeg: options.tiltDeg ?? 35,
    glideslopeFromVerticalDeg: options.glideslopeFromVerticalDeg ?? 75,
    nodes: options.nodes ?? 40,
    timeOfFlightMinS: timeOfFlightHintS * 0.6,
    timeOfFlightMaxS: timeOfFlightHintS * 1.4,
  };
  return { config, handoff, timeOfFlightHintS };
}
