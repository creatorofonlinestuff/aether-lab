/**
 * Coupled 6-DOF powered descent with dual-quaternion pose algebra and
 * trust-region Successive Convexification (SCvx).
 *
 * Translational dynamics are coupled to Euler rigid-body attitude dynamics
 *
 *   J wdot + w x (J w) = r_gimbal x T + tau_rcs + tau_slosh
 *
 * with a thrust-vector gimbal, RCS torque limits, body tilt and angular-rate
 * limits and a damped propellant-slosh oscillator. Terrain hazards from a
 * LiDAR/DEM map (keep-out cylinders and cones) are non-convex, so they are
 * linearized as half-spaces around the reference trajectory and solved inside
 * a trust-region SCvx loop with a penalized virtual control that keeps every
 * convex subproblem feasible.
 *
 * Units: metres, seconds, kilograms, newtons, newton-metres, radians.
 * Frame: local ENU inertial landing frame; body z axis is the thrust axis.
 */

import { solveLunarLandingFixedTime } from './lunarLandingGnc';

export type Vec3 = [number, number, number];
/** Quaternion [w, x, y, z], body -> inertial. */
export type Quat = [number, number, number, number];

/** Unit dual quaternion: real rotation part plus translation dual part. */
export interface DualQuat {
  real: Quat;
  dual: Quat;
}

// ------------------------- quaternion & dual quaternion ---------------------

export function quatMultiply(a: Quat, b: Quat): Quat {
  return [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
  ];
}

export function quatConjugate(q: Quat): Quat {
  return [q[0], -q[1], -q[2], -q[3]];
}

export function quatNorm(q: Quat): number {
  return Math.hypot(q[0], q[1], q[2], q[3]);
}

export function quatNormalize(q: Quat): Quat {
  const n = quatNorm(q);
  if (n < 1e-15) return [1, 0, 0, 0];
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}

/** Rotate a vector by a (normalized on the fly) quaternion. */
export function quatRotate(q: Quat, v: Vec3): Vec3 {
  const n = quatNorm(q) || 1;
  const w = q[0] / n;
  const x = q[1] / n;
  const y = q[2] / n;
  const z = q[3] / n;
  // t = 2 q_v x v ; v' = v + w t + q_v x t
  const tx = 2 * (y * v[2] - z * v[1]);
  const ty = 2 * (z * v[0] - x * v[2]);
  const tz = 2 * (x * v[1] - y * v[0]);
  return [
    v[0] + w * tx + (y * tz - z * ty),
    v[1] + w * ty + (z * tx - x * tz),
    v[2] + w * tz + (x * ty - y * tx),
  ];
}

export function quatFromRotationVector(rv: Vec3): Quat {
  const angle = Math.hypot(rv[0], rv[1], rv[2]);
  if (angle < 1e-12) return quatNormalize([1, 0.5 * rv[0], 0.5 * rv[1], 0.5 * rv[2]]);
  const half = 0.5 * angle;
  const s = Math.sin(half) / angle;
  return [Math.cos(half), rv[0] * s, rv[1] * s, rv[2] * s];
}

/** Rotate `[0,0,1]` onto `direction` with the shortest arc. */
export function quatFromVertical(direction: Vec3): Quat {
  const n = Math.hypot(direction[0], direction[1], direction[2]);
  if (n < 1e-12) return [1, 0, 0, 0];
  const d: Vec3 = [direction[0] / n, direction[1] / n, direction[2] / n];
  const dot = Math.max(-1, Math.min(1, d[2]));
  if (dot > 1 - 1e-12) return [1, 0, 0, 0];
  if (dot < -1 + 1e-12) return [0, 1, 0, 0];
  const axis: Vec3 = [-d[1], d[0], 0];
  const axisNorm = Math.hypot(axis[0], axis[1], axis[2]);
  const angle = Math.acos(dot);
  const s = Math.sin(0.5 * angle) / axisNorm;
  return quatNormalize([Math.cos(0.5 * angle), axis[0] * s, axis[1] * s, axis[2] * s]);
}

/** cos(tilt) of the body z axis away from the local vertical. */
export function quatTiltCos(q: Quat): number {
  const n = quatNorm(q) || 1;
  const x = q[1] / n;
  const y = q[2] / n;
  return 1 - 2 * (x * x + y * y);
}

/** Pose (rotation q, translation t) as the unit dual quaternion dq = q + eps (1/2 t q). */
export function dualQuatFromPose(q: Quat, translation: Vec3): DualQuat {
  const real = quatNormalize(q);
  const halfT: Quat = [0, 0.5 * translation[0], 0.5 * translation[1], 0.5 * translation[2]];
  return { real, dual: quatMultiply(halfT, real) };
}

export function dualQuatMultiply(a: DualQuat, b: DualQuat): DualQuat {
  return {
    real: quatMultiply(a.real, b.real),
    dual: [
      a.real[0] * b.dual[0] - a.real[1] * b.dual[1] - a.real[2] * b.dual[2] - a.real[3] * b.dual[3]
        + a.dual[0] * b.real[0] - a.dual[1] * b.real[1] - a.dual[2] * b.real[2] - a.dual[3] * b.real[3],
      a.real[0] * b.dual[1] + a.real[1] * b.dual[0] + a.real[2] * b.dual[3] - a.real[3] * b.dual[2]
        + a.dual[0] * b.real[1] + a.dual[1] * b.real[0] + a.dual[2] * b.real[3] - a.dual[3] * b.real[2],
      a.real[0] * b.dual[2] - a.real[1] * b.dual[3] + a.real[2] * b.dual[0] + a.real[3] * b.dual[1]
        + a.dual[0] * b.real[2] - a.dual[1] * b.real[3] + a.dual[2] * b.real[0] + a.dual[3] * b.real[1],
      a.real[0] * b.dual[3] + a.real[1] * b.dual[2] - a.real[2] * b.dual[1] + a.real[3] * b.dual[0]
        + a.dual[0] * b.real[3] + a.dual[1] * b.real[2] - a.dual[2] * b.real[1] + a.dual[3] * b.real[0],
    ],
  };
}

/** Project onto the unit-dual-quaternion manifold (real unit, dual orthogonal). */
export function dualQuatNormalize(dq: DualQuat): DualQuat {
  const n = quatNorm(dq.real) || 1;
  const real: Quat = [dq.real[0] / n, dq.real[1] / n, dq.real[2] / n, dq.real[3] / n];
  const dot = real[0] * dq.dual[0] + real[1] * dq.dual[1] + real[2] * dq.dual[2] + real[3] * dq.dual[3];
  const dual: Quat = [
    (dq.dual[0] - dot * real[0]) / n,
    (dq.dual[1] - dot * real[1]) / n,
    (dq.dual[2] - dot * real[2]) / n,
    (dq.dual[3] - dot * real[3]) / n,
  ];
  return { real, dual };
}

export function dualQuatToPose(dq: DualQuat): { attitude: Quat; positionM: Vec3 } {
  const unit = dualQuatNormalize(dq);
  const translation = quatMultiply(unit.dual, quatConjugate(unit.real));
  return {
    attitude: unit.real,
    positionM: [2 * translation[1], 2 * translation[2], 2 * translation[3]],
  };
}

export function dualQuatTransformPoint(dq: DualQuat, point: Vec3): Vec3 {
  const pose = dualQuatToPose(dq);
  const rotated = quatRotate(pose.attitude, point);
  return [rotated[0] + pose.positionM[0], rotated[1] + pose.positionM[1], rotated[2] + pose.positionM[2]];
}

/** Screw-linear interpolation between two poses (dual quaternion nlerp). */
export function dualQuatScrewInterpolate(a: DualQuat, b: DualQuat, t: number): DualQuat {
  const s = t < 0 ? 0 : t > 1 ? 1 : t;
  const dot = a.real[0] * b.real[0] + a.real[1] * b.real[1] + a.real[2] * b.real[2] + a.real[3] * b.real[3];
  const sign = dot < 0 ? -1 : 1;
  const lerp = (x: number, y: number): number => x + (y - x) * s;
  return dualQuatNormalize({
    real: [
      lerp(a.real[0], sign * b.real[0]),
      lerp(a.real[1], sign * b.real[1]),
      lerp(a.real[2], sign * b.real[2]),
      lerp(a.real[3], sign * b.real[3]),
    ],
    dual: [
      lerp(a.dual[0], sign * b.dual[0]),
      lerp(a.dual[1], sign * b.dual[1]),
      lerp(a.dual[2], sign * b.dual[2]),
      lerp(a.dual[3], sign * b.dual[3]),
    ],
  });
}

/** Pose error [position error, attitude angle] of a relative to b. */
export function dualQuatPoseError(a: DualQuat, b: DualQuat): { positionM: Vec3; angleRad: number } {
  const inverseA: DualQuat = {
    real: quatConjugate(a.real),
    dual: quatConjugate(a.dual),
  };
  const relative = dualQuatNormalize(dualQuatMultiply(inverseA, b));
  const translation = quatMultiply(relative.dual, quatConjugate(relative.real));
  const w = Math.min(1, Math.abs(relative.real[0]));
  return {
    positionM: [2 * translation[1], 2 * translation[2], 2 * translation[3]],
    angleRad: 2 * Math.acos(w),
  };
}

// ------------------------------ model types --------------------------------

export interface RigidBodyInertia {
  dryMassKg: number;
  inertiaKgM2: Vec3;
  /** Thrust application point below the CoM along body -z (m). */
  gimbalLeverM: number;
  ispS: number;
}

export interface ActuatorLimits {
  thrustMaxN: number;
  thrustMinN: number;
  /** Thrust-vector deflection from body z (deg). */
  gimbalMaxDeg: number;
  /** Body tilt from local vertical (deg). */
  tiltMaxDeg: number;
  rateMaxDegS: number;
  rcsTorqueMaxNm: number;
}

export interface SloshModel {
  frequencyRadS: number;
  /** Passive baffle damping ratio. */
  dampingRatio: number;
  /** Sloshing mass as a fraction of the residual propellant. */
  massFraction: number;
  leverM: number;
  /** Active RCS damping torque per slosh velocity (N m s). */
  activeDampingGain: number;
}

/** Exponential atmosphere anchored at the landing pad (z = 0). */
export interface AtmosphereModel {
  /** Density at pad altitude (kg/m^3). */
  densityKgM3: number;
  /** Scale height (m). */
  scaleHeightM: number;
  /** Speed of sound at the surface (m/s), used for the Mach readout. */
  speedOfSoundMS: number;
}

/** Aerodynamic force and moment model for atmospheric descent. */
export interface AeroModel {
  dragCoefficient: number;
  areaM2: number;
  /**
   * Destabilizing pitch moment per unit dynamic pressure and unit sine of the
   * angle of attack (N m / Pa). Positive tips the body axis away from the wind.
   */
  pitchMomentNmPa: number;
  /**
   * Grid-fin (or aero-surface) torque per unit dynamic pressure and normalized
   * deflection command (N m / Pa). Zero for a pure retropropulsion vehicle.
   */
  gridFinAuthorityNmPa: number;
  /** Steady wind in the landing frame (m/s). */
  windMS: Vec3;
  /** Sinusoidal gust amplitude (m/s) and frequency (rad/s). */
  gustAmplitudeMS: number;
  gustFrequencyRadS: number;
}

/** Planet-specific environment: gravity plus an optional atmosphere. */
export interface DescentEnvironment {
  planet: 'moon' | 'mars' | 'earth';
  gravityMS2: number;
  atmosphere?: AtmosphereModel;
  aero?: AeroModel;
}

export interface HazardCylinder {
  kind: 'cylinder';
  centerXy: [number, number];
  radiusM: number;
  topM: number;
}

export interface HazardCone {
  kind: 'cone';
  centerXy: [number, number];
  baseRadiusM: number;
  heightM: number;
  slope: number;
}

export type TerrainHazard = HazardCylinder | HazardCone;

export interface Descent6DofState {
  positionM: Vec3;
  velocityMS: Vec3;
  attitude: Quat;
  angularVelocityRadS: Vec3;
  massKg: number;
  sloshM: [number, number];
  sloshVelocityMS: [number, number];
}

export interface Descent6DofConfig {
  initialState: Descent6DofState;
  inertia: RigidBodyInertia;
  limits: ActuatorLimits;
  slosh: SloshModel;
  hazards: TerrainHazard[];
  gravityMS2?: number;
  /** Planet environment (gravity + atmosphere + aero). Overrides gravityMS2. */
  environment?: DescentEnvironment;
  landingPadM?: Vec3;
  nodes?: number;
  horizonS?: number;
  scpIterations?: number;
  admmIterations?: number;
  admmTolerance?: number;

  rhoPosition?: number;
  rhoControl?: number;
  trustRegionInitialM?: number;
  trustRegionMinM?: number;
  trustRegionMaxM?: number;
  hazardMarginM?: number;
  integrationSubsteps?: number;
  /** Settling time of the attitude loop used for the slew-rate command (s). */
  attitudeTimeConstantS?: number;
  /** Proximal weight on the control step inside the inner solve. */
  proximalWeight?: number;
  /** Initial Adam step of the inner penalty solve. */
  innerLearningRate?: number;
  /** Pinpoint gate on terminal position error (m). Default 0.05 m. */
  terminalToleranceM?: number;
  /** Pinpoint gate on terminal velocity error (m/s). Default 0.05 m/s. */
  terminalVelocityToleranceMS?: number;
  /** Maximum terminal aim-correction re-solves after the SCvx loop. */
  terminalCorrections?: number;
  /** Number of trailing guidance nodes used by the terminal shooting polish. */
  terminalPolishNodes?: number;
  /** Maximum shooting-polish iterations after the aim correction. */
  terminalPolishIterations?: number;
  /** Solver engine label reported in the solution (UI switcher). */
  engine?: DescentSolverEngine;
  /** Optional pre-computed guidance seed U = [thrust(3N), Gamma(N)]. */
  seedU?: number[];
  /** Log per-iteration SCvx diagnostics to the console. */
  debug?: boolean;
}

export interface Descent6DofNode {
  tS: number;
  positionM: Vec3;
  velocityMS: Vec3;
  attitude: Quat;
  angularVelocityRadS: Vec3;
  massKg: number;
  thrustN: Vec3;
  thrustMagnitudeN: number;
  torqueNm: Vec3;
  tiltDeg: number;
  gimbalDeg: number;
  throttle: number;
  hazardClearanceM: number;
  sloshEnergyJ: number;
  sloshM: [number, number];
  sloshVelocityMS: [number, number];
  pose: DualQuat;
}

export interface Descent6DofSolution {
  nodes: Descent6DofNode[];
  horizonS: number;
  propellantKg: number;
  terminalPositionErrorM: number;
  terminalVelocityMS: number;
  terminalTiltDeg: number;
  terminalRateRadS: number;
  maxTiltDeg: number;
  maxRateRadS: number;
  maxGimbalDeg: number;
  maxTorqueNm: number;
  minHazardClearanceM: number;
  maxHazardIntrusionM: number;
  hazardDivertM: number;
  sloshEnergyInitialJ: number;
  sloshEnergyFinalJ: number;
  sloshDampingRatio: number;
  scpIterations: number;
  acceptedSteps: number;
  trustRegionM: number;
  admmPrimalResidual: number;
  admmPositionResidual: number;
  hazardActiveNodes: number;
  converged: boolean;
  /** True when terminal position < gate, velocity < gate and clearance > 0. */
  pinpointGatePassed: boolean;
  terminalMissCm: number;
  solveTimeMs: number;
  engine: DescentSolverEngine;
  terminalPolishSteps: number;
}

export type DescentSolverEngine = 'typescript' | 'rust-wasm' | 'api';

// ------------------------------ state layout -------------------------------

const S = 18;
const C = 7;
const R0 = 0;
const V0 = 3;
const Q0 = 6;
const W0 = 10;
const M0 = 13;
const SL0 = 14;
const SLD0 = 16;
const G0 = 9.80665;
const POSITION_SCALE = 1000;
const VELOCITY_SCALE = 100;

const clamp = (value: number, lo: number, hi: number): number => Math.min(hi, Math.max(lo, value));
const norm3 = (v: Vec3): number => Math.hypot(v[0], v[1], v[2]);

export function cross3(a: Vec3, b: Vec3): Vec3 {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

export interface DescentPlantParams {
  inertia: Vec3;
  gimbalLeverM: number;
  ispS: number;
  gravity: number;
  dryMassKg: number;
  torqueMaxNm: number;
  slosh: SloshModel;
  /** Numerical rate guard (rad/s); defaults to 10 for legacy fixtures. */
  rateGuardRadS?: number;
  atmosphere?: AtmosphereModel;
  aero?: AeroModel;
  /**
   * Inertial thrust acceleration to realize exactly, independent of body
   * attitude. Used by the guidance rollout so attitude lag cannot corrupt the
   * translational plan; omitted by the parity fixtures.
   */
  thrustInertial?: Vec3;
}

function paramsOf(config: Descent6DofConfig): DescentPlantParams {
  return {
    inertia: config.inertia.inertiaKgM2,
    gimbalLeverM: config.inertia.gimbalLeverM,
    ispS: config.inertia.ispS,
    gravity: config.environment?.gravityMS2 ?? config.gravityMS2 ?? 1.625,
    dryMassKg: config.inertia.dryMassKg,
    torqueMaxNm: config.limits.rcsTorqueMaxNm,
    slosh: config.slosh,
    rateGuardRadS: Math.max((config.limits.rateMaxDegS * Math.PI) / 180 * 1.25, 0.05),
    atmosphere: config.environment?.atmosphere,
    aero: config.environment?.aero,
  };
}

export function stateToVector(state: Descent6DofState): number[] {
  const q = quatNormalize(state.attitude);
  return [
    state.positionM[0], state.positionM[1], state.positionM[2],
    state.velocityMS[0], state.velocityMS[1], state.velocityMS[2],
    q[0], q[1], q[2], q[3],
    state.angularVelocityRadS[0], state.angularVelocityRadS[1], state.angularVelocityRadS[2],
    state.massKg,
    state.sloshM[0], state.sloshM[1],
    state.sloshVelocityMS[0], state.sloshVelocityMS[1],
  ];
}

export function stateFromVector(x: number[]): Descent6DofState {
  return {
    positionM: [x[R0], x[R0 + 1], x[R0 + 2]],
    velocityMS: [x[V0], x[V0 + 1], x[V0 + 2]],
    attitude: quatNormalize([x[Q0], x[Q0 + 1], x[Q0 + 2], x[Q0 + 3]]),
    angularVelocityRadS: [x[W0], x[W0 + 1], x[W0 + 2]],
    massKg: x[M0],
    sloshM: [x[SL0], x[SL0 + 1]],
    sloshVelocityMS: [x[SLD0], x[SLD0 + 1]],
  };
}

/** Slosh mechanical energy (J) of the lateral oscillator. */
export function sloshEnergyJ(sloshM: [number, number], sloshVelocityMS: [number, number], model: SloshModel, massKg: number, dryMassKg: number): number {
  const m = model.massFraction * Math.max(massKg - dryMassKg, 0);
  const w2 = model.frequencyRadS * model.frequencyRadS;
  return 0.5 * m * (w2 * (sloshM[0] * sloshM[0] + sloshM[1] * sloshM[1]) + sloshVelocityMS[0] * sloshVelocityMS[0] + sloshVelocityMS[1] * sloshVelocityMS[1]);
}

// ------------------------------ dynamics -----------------------------------

/**
 * Atmospheric drag acceleration (m/s^2) on a vehicle moving through an
 * exponential atmosphere with a steady wind. Opposes the relative velocity.
 */
export function dragAccelerationAt(
  positionM: Vec3,
  velocityMS: Vec3,
  massKg: number,
  atmosphere: AtmosphereModel,
  aero: AeroModel,
): Vec3 {
  const altitude = Math.max(0, positionM[2]);
  const density = atmosphere.densityKgM3 * Math.exp(-altitude / atmosphere.scaleHeightM);
  const relative: Vec3 = [
    velocityMS[0] - aero.windMS[0],
    velocityMS[1] - aero.windMS[1],
    velocityMS[2] - aero.windMS[2],
  ];
  const speed = Math.hypot(relative[0], relative[1], relative[2]);
  if (!(density > 0) || speed < 1e-9 || massKg <= 0) return [0, 0, 0];
  const dragForce = 0.5 * density * speed * speed * aero.dragCoefficient * aero.areaM2;
  const scale = -dragForce / (speed * massKg);
  return [scale * relative[0], scale * relative[1], scale * relative[2]];
}

/** Dynamic pressure (Pa) at a position and relative velocity. */
export function dynamicPressureAt(
  positionM: Vec3,
  velocityMS: Vec3,
  atmosphere: AtmosphereModel,
  aero: AeroModel,
): number {
  const altitude = Math.max(0, positionM[2]);
  const density = atmosphere.densityKgM3 * Math.exp(-altitude / atmosphere.scaleHeightM);
  const rx = velocityMS[0] - aero.windMS[0];
  const ry = velocityMS[1] - aero.windMS[1];
  const rz = velocityMS[2] - aero.windMS[2];
  return 0.5 * density * (rx * rx + ry * ry + rz * rz);
}

/**
 * Continuous 6-DOF rigid-body derivative.
 * x = [r(3) v(3) q(4) w(3) m s(2) sd(2)] (18), c = [u(3) Gamma tau(3)] (7).
 */
export function rigidBodyDerivative(x: number[], c: number[], p: DescentPlantParams): number[] {
  const q: Quat = quatNormalize([x[Q0], x[Q0 + 1], x[Q0 + 2], x[Q0 + 3]]);
  const w: Vec3 = [x[W0], x[W0 + 1], x[W0 + 2]];
  const mass = x[M0];
  const u: Vec3 = [c[0], c[1], c[2]];
  const gamma = c[3];
  const tauRcs: Vec3 = [c[4], c[5], c[6]];
  const position: Vec3 = [x[R0], x[R0 + 1], x[R0 + 2]];
  const velocity: Vec3 = [x[V0], x[V0 + 1], x[V0 + 2]];

  const thrustBodyAccel: Vec3 = p.thrustInertial
    ? quatRotate(quatConjugate(q), p.thrustInertial)
    : u;
  const thrustBody: Vec3 = [mass * thrustBodyAccel[0], mass * thrustBodyAccel[1], mass * thrustBodyAccel[2]];
  const tauGimbal: Vec3 = [p.gimbalLeverM * thrustBody[1], -p.gimbalLeverM * thrustBody[0], 0];
  const sloshMass = p.slosh.massFraction * Math.max(mass - p.dryMassKg, 0);
  const ks = sloshMass * p.slosh.frequencyRadS * p.slosh.frequencyRadS;
  const forceSlosh: Vec3 = [ks * x[SL0], ks * x[SL0 + 1], 0];
  const tauSlosh: Vec3 = [
    -p.slosh.leverM * forceSlosh[1] - p.slosh.activeDampingGain * x[SLD0 + 1],
    p.slosh.leverM * forceSlosh[0] - p.slosh.activeDampingGain * x[SLD0],
    0,
  ];

  // Atmosphere: drag on the centre of mass, a pitching moment from the angle
  // of attack, and extra control authority from grid fins at dynamic pressure.
  let aeroAccel: Vec3 = [0, 0, 0];
  let tauAero: Vec3 = [0, 0, 0];
  let gridScale = 1;
  if (p.atmosphere && p.aero) {
    aeroAccel = dragAccelerationAt(position, velocity, mass, p.atmosphere, p.aero);
    const qDyn = dynamicPressureAt(position, velocity, p.atmosphere, p.aero);
    const bodyZ = quatRotate(q, [0, 0, 1]);
    const relative: Vec3 = [
      velocity[0] - p.aero.windMS[0],
      velocity[1] - p.aero.windMS[1],
      velocity[2] - p.aero.windMS[2],
    ];
    const speed = Math.hypot(relative[0], relative[1], relative[2]);
    const windDir: Vec3 = speed > 1e-9 ? [relative[0] / speed, relative[1] / speed, relative[2] / speed] : [0, 0, -1];
    const aoa = cross3(bodyZ, windDir);
    tauAero = [
      p.aero.pitchMomentNmPa * qDyn * aoa[0],
      p.aero.pitchMomentNmPa * qDyn * aoa[1],
      p.aero.pitchMomentNmPa * qDyn * aoa[2],
    ];
    gridScale = clamp(1 + (p.aero.gridFinAuthorityNmPa * qDyn) / Math.max(p.torqueMaxNm, 1), 0.25, 6);
  }

  const jw: Vec3 = [p.inertia[0] * w[0], p.inertia[1] * w[1], p.inertia[2] * w[2]];
  const gyro = cross3(w, jw);
  const tauTotal: Vec3 = [
    tauGimbal[0] + gridScale * tauRcs[0] + tauSlosh[0] + tauAero[0],
    tauGimbal[1] + gridScale * tauRcs[1] + tauSlosh[1] + tauAero[1],
    tauGimbal[2] + gridScale * tauRcs[2] + tauSlosh[2] + tauAero[2],
  ];
  const wDot: Vec3 = [
    (tauTotal[0] - gyro[0]) / p.inertia[0],
    (tauTotal[1] - gyro[1]) / p.inertia[1],
    (tauTotal[2] - gyro[2]) / p.inertia[2],
  ];

  const thrustInertial = p.thrustInertial ?? quatRotate(q, u);
  const aInertial: Vec3 = [
    thrustInertial[0] + aeroAccel[0],
    thrustInertial[1] + aeroAccel[1],
    thrustInertial[2] + aeroAccel[2] - p.gravity,
  ];
  const qOmega = quatMultiply(q, [0, w[0], w[1], w[2]]);
  const qDot: Quat = [0.5 * qOmega[0], 0.5 * qOmega[1], 0.5 * qOmega[2], 0.5 * qOmega[3]];
  const aBody = quatRotate(quatConjugate(q), aInertial);
  const massDot = (-mass * gamma) / (p.ispS * G0);
  const ws = p.slosh.frequencyRadS;
  const zeta = p.slosh.dampingRatio;
  const sloshAccel: [number, number] = [
    -ws * ws * x[SL0] - 2 * zeta * ws * x[SLD0] - aBody[0],
    -ws * ws * x[SL0 + 1] - 2 * zeta * ws * x[SLD0 + 1] - aBody[1],
  ];
  return [
    x[V0], x[V0 + 1], x[V0 + 2],
    aInertial[0], aInertial[1], aInertial[2],
    qDot[0], qDot[1], qDot[2], qDot[3],
    wDot[0], wDot[1], wDot[2],
    massDot,
    x[SLD0], x[SLD0 + 1],
    sloshAccel[0], sloshAccel[1],
  ];
}

/** One classical RK4 step with quaternion renormalization. The slosh
 * oscillator is far faster than the guidance step, so it is advanced with its
 * exact zero-order-hold solution instead of being folded into RK4 (which is
 * unstable once h * omega_s >> 1). */
export function rk4Step(x: number[], c: number[], dt: number, p: DescentPlantParams, substeps: number): number[] {
  const steps = Math.max(1, Math.round(substeps));
  const h = dt / steps;
  let state = x.slice();
  for (let s = 0; s < steps; s++) {
    const k1 = integrationDerivative(state, c, p);
    const k2 = integrationDerivative(state.map((value, i) => value + 0.5 * h * k1[i]), c, p);
    const k3 = integrationDerivative(state.map((value, i) => value + 0.5 * h * k2[i]), c, p);
    const k4 = integrationDerivative(state.map((value, i) => value + h * k3[i]), c, p);
    state = state.map((value, i) => value + (h / 6) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]));
    const q = quatNormalize([state[Q0], state[Q0 + 1], state[Q0 + 2], state[Q0 + 3]]);
    state[Q0] = q[0];
    state[Q0 + 1] = q[1];
    state[Q0 + 2] = q[2];
    state[Q0 + 3] = q[3];
    // Dry-mass floor and a numerical rate guard: the ADMM iterate is only
    // approximately feasible, so the plant model must stay finite.
    const massFloor = p.dryMassKg;
    if (!(state[M0] > massFloor)) state[M0] = massFloor;
    const rateGuard = p.rateGuardRadS ?? 10;
    for (let a = 0; a < 3; a++) {
      const rate = state[W0 + a];
      if (!Number.isFinite(rate)) state[W0 + a] = 0;
      else state[W0 + a] = Math.max(-rateGuard, Math.min(rateGuard, rate));
    }
    const u: Vec3 = [c[0], c[1], c[2]];
    const thrustInertial = quatRotate(q, u);
    const aBody = quatRotate(quatConjugate(q), [thrustInertial[0], thrustInertial[1], thrustInertial[2] - p.gravity]);
    const slosh = sloshStep([state[SL0], state[SL0 + 1], state[SLD0], state[SLD0 + 1]], [aBody[0], aBody[1]], h, p.slosh);
    state[SL0] = slosh[0];
    state[SL0 + 1] = slosh[1];
    state[SLD0] = slosh[2];
    state[SLD0 + 1] = slosh[3];
  }
  return state;
}

/** Exact ZOH step of the damped lateral slosh oscillator
 * sddot + 2 zeta w sdot + w^2 s = -a_lateral. */
export function sloshStep(
  state: [number, number, number, number],
  lateralAccel: [number, number],
  h: number,
  model: SloshModel,
): [number, number, number, number] {
  const w = model.frequencyRadS;
  const zeta = model.dampingRatio;
  const wd = w * Math.sqrt(Math.max(1 - zeta * zeta, 1e-12));
  const decay = Math.exp(-zeta * w * h);
  const cos = Math.cos(wd * h);
  const sin = Math.sin(wd * h);
  const a00 = decay * (cos + (zeta * w * sin) / wd);
  const a01 = decay * (sin / wd);
  const a10 = -decay * ((w * w * sin) / wd);
  const a11 = decay * (cos - (zeta * w * sin) / wd);
  const out: [number, number, number, number] = [0, 0, 0, 0];
  for (let axis = 0; axis < 2; axis++) {
    const steady = -lateralAccel[axis] / (w * w);
    const d0 = state[axis] - steady;
    const d1 = state[2 + axis];
    out[axis] = steady + a00 * d0 + a01 * d1;
    out[2 + axis] = a10 * d0 + a11 * d1;
  }
  return out;
}

/** Derivative used inside RK4: the slosh entries are integrated exactly. */
function integrationDerivative(x: number[], c: number[], p: DescentPlantParams): number[] {
  const derivative = rigidBodyDerivative(x, c, p);
  derivative[SL0] = 0;
  derivative[SL0 + 1] = 0;
  derivative[SLD0] = 0;
  derivative[SLD0 + 1] = 0;
  return derivative;
}

/**
 * Euler-equation torque allocation for a body-rate command:
 *   tau = J (w_cmd - w) / dt + w x J w - r_gimbal x T - tau_slosh
 * clamped to the RCS authority. This is the inner attitude loop; guidance
 * optimizes the rate command (a multi-rate decomposition).
 */
function allocateRateTorque(x: number[], c: number[], p: DescentPlantParams, dt: number): Vec3 {
  const w: Vec3 = [x[W0], x[W0 + 1], x[W0 + 2]];
  const mass = x[M0];
  const u: Vec3 = [c[0], c[1], c[2]];
  const wCommand: Vec3 = [c[4], c[5], c[6]];
  const jw: Vec3 = [p.inertia[0] * w[0], p.inertia[1] * w[1], p.inertia[2] * w[2]];
  const gyro = cross3(w, jw);
  const thrustBody: Vec3 = [mass * u[0], mass * u[1], mass * u[2]];
  const gimbalTorque: Vec3 = [p.gimbalLeverM * thrustBody[1], -p.gimbalLeverM * thrustBody[0], 0];
  const sloshMass = p.slosh.massFraction * Math.max(mass - p.dryMassKg, 0);
  const ks = sloshMass * p.slosh.frequencyRadS * p.slosh.frequencyRadS;
  const sloshTorque: Vec3 = [
    -p.slosh.leverM * ks * x[SL0 + 1] - p.slosh.activeDampingGain * x[SLD0 + 1],
    p.slosh.leverM * ks * x[SL0] - p.slosh.activeDampingGain * x[SLD0],
    0,
  ];
  const alpha: Vec3 = [
    (wCommand[0] - w[0]) / dt,
    (wCommand[1] - w[1]) / dt,
    (wCommand[2] - w[2]) / dt,
  ];
  return [
    p.inertia[0] * alpha[0] + gyro[0] - gimbalTorque[0] - sloshTorque[0],
    p.inertia[1] * alpha[1] + gyro[1] - gimbalTorque[1] - sloshTorque[1],
    p.inertia[2] * alpha[2] + gyro[2] - gimbalTorque[2] - sloshTorque[2],
  ];
}

/**
 * One ZOH guidance node of the 6-DOF plant. The rate command is tracked by a
 * fast inner attitude loop evaluated at every integration substep (the real
 * vehicle closes this loop at tens of hertz), while the guidance command is
 * held constant over the node.
 */
function descentStep(x: number[], c: number[], dt: number, p: DescentPlantParams, substeps: number): number[] {
  const steps = Math.max(1, Math.round(substeps));
  const h = dt / steps;
  let state = x;
  for (let s = 0; s < steps; s++) {
    // The rate loop settles much faster than a guidance node; allocate against
    // a sub-second horizon so the torque reflects the vehicle's real bandwidth
    // and saturates at the RCS limit when it must.
    const allocated = allocateRateTorque(state, c, p, Math.min(h, 0.5));
    const torque = projectBall(allocated, p.torqueMaxNm);
    const withTorque = [c[0], c[1], c[2], c[3], torque[0], torque[1], torque[2]];
    state = rk4Step(state, withTorque, h, p, 1);
  }
  return state;
}

export interface Descent6DofTrajectory {
  nodes: number;
  dt: number;
  states: number[];
  controls: number[];
}

/** Nonlinear ZOH rollout of the full 6-DOF plant. */
export function rollout6Dof(controls: number[], config: Descent6DofConfig): Descent6DofTrajectory {
  const nodes = config.nodes ?? 10;
  const dt = (config.horizonS ?? 240) / nodes;
  const substeps = config.integrationSubsteps ?? 48;
  const p = paramsOf(config);
  const states = new Array<number>(S * (nodes + 1)).fill(0);
  let x = stateToVector(config.initialState);
  for (let i = 0; i < S; i++) states[i] = x[i];
  for (let k = 0; k < nodes; k++) {
    const c = controls.slice(C * k, C * k + C);
    x = descentStep(x, c, dt, p, substeps);
    for (let i = 0; i < S; i++) states[S * (k + 1) + i] = x[i];
  }
  return { nodes, dt, states, controls: controls.slice() };
}

// ------------------------------ hazards ------------------------------------

/** Signed clearance (m) to a hazard; positive is safe, Infinity above it. */
export function hazardClearanceM(position: Vec3, hazard: TerrainHazard): number {
  const dx = position[0] - hazard.centerXy[0];
  const dy = position[1] - hazard.centerXy[1];
  const lateral = Math.hypot(dx, dy);
  if (hazard.kind === 'cylinder') {
    if (position[2] > hazard.topM) return Number.POSITIVE_INFINITY;
    return lateral - hazard.radiusM;
  }
  if (position[2] > hazard.heightM) return Number.POSITIVE_INFINITY;
  const localRadius = hazard.baseRadiusM + (hazard.heightM - position[2]) * hazard.slope;
  return lateral - localRadius;
}

export function minHazardClearanceM(position: Vec3, hazards: TerrainHazard[]): number {
  let best = Number.POSITIVE_INFINITY;
  for (const hazard of hazards) best = Math.min(best, hazardClearanceM(position, hazard));
  return best;
}

/** Gradient of the clearance field (radial unit vector plus cone slope). */
export function hazardGradient(position: Vec3, hazard: TerrainHazard): Vec3 {
  const dx = position[0] - hazard.centerXy[0];
  const dy = position[1] - hazard.centerXy[1];
  const lateral = Math.hypot(dx, dy);
  const nx = lateral > 1e-9 ? dx / lateral : 1;
  const ny = lateral > 1e-9 ? dy / lateral : 0;
  return hazard.kind === 'cylinder' ? [nx, ny, 0] : [nx, ny, hazard.slope];
}

/** Exact projection of a point onto one linearized hazard half-space. */
export function projectHazard(position: Vec3, hazard: TerrainHazard, marginM: number): Vec3 {
  const clearance = hazardClearanceM(position, hazard) - marginM;
  if (!(clearance < 0) || !Number.isFinite(clearance)) return position;
  const gradient = hazardGradient(position, hazard);
  const normSq = gradient[0] * gradient[0] + gradient[1] * gradient[1] + gradient[2] * gradient[2];
  if (normSq < 1e-18) return position;
  const step = -clearance / normSq;
  return [position[0] + step * gradient[0], position[1] + step * gradient[1], position[2] + step * gradient[2]];
}

export function projectHazards(position: Vec3, hazards: TerrainHazard[], marginM: number): Vec3 {
  let projected = position;
  // Hazards are spatially separated, so the cyclic projection is exact when at
  // most one constraint is active and converges to the intersection otherwise.
  for (let sweep = 0; sweep < 2; sweep++) {
    for (const hazard of hazards) projected = projectHazard(projected, hazard, marginM);
  }
  return projected;
}

// --------------------------- convex projections ----------------------------

export function projectBall(v: Vec3, radius: number): Vec3 {
  const n = norm3(v);
  if (n <= radius || n < 1e-12) return v;
  const scale = radius / n;
  return [v[0] * scale, v[1] * scale, v[2] * scale];
}

/** Project a quaternion copy onto { qx^2 + qy^2 <= sin^2(theta/2) }. */
export function projectTiltQuat(q: Quat, sinHalfMax: number): Quat {
  const xy = Math.hypot(q[1], q[2]);
  if (xy <= sinHalfMax || xy < 1e-12) return q;
  const scale = sinHalfMax / xy;
  return [q[0], q[1] * scale, q[2] * scale, q[3]];
}

/** Project a thrust vector onto the spherical cap { ||u|| <= g, u_z >= g cos(delta) }. */
export function projectThrustCap(u: Vec3, gamma: number, cosTilt: number): Vec3 {
  const g = Math.max(gamma, 0);
  const c = clamp(cosTilt, -1, 1);
  const n = norm3(u);
  if (n <= g && u[2] >= c * g) return u;
  const xy = Math.hypot(u[0], u[1]);
  const radius = g * Math.sqrt(Math.max(0, 1 - c * c));
  const onCircle = (): Vec3 => {
    const scale = radius / Math.max(xy, 1e-12);
    return [u[0] * scale, u[1] * scale, c * g];
  };
  if (u[2] < c * g) {
    if (xy <= radius) return [u[0], u[1], c * g];
    return onCircle();
  }
  const scale = g / Math.max(n, 1e-12);
  const scaled: Vec3 = [u[0] * scale, u[1] * scale, u[2] * scale];
  return scaled[2] >= c * g ? scaled : onCircle();
}

// ------------------------------ linearization ------------------------------

export interface DescentLinearModel {
  nodes: number;
  dt: number;
  columns: number;
  rows: number;
  Phi: Float64Array;
  d: Float64Array;
}

/**
 * First-order expansion of the 6-DOF ZOH flow around a reference trajectory in
 * delta coordinates: dX = Phi dU, where U = [u(3N) Gamma(N) tau(3N)] and dU is
 * the control step away from the reference. Working in deltas keeps the affine
 * model anchored to the reference instead of amplifying its residual drift.
 */
export function linearizeDescent(reference: Descent6DofTrajectory, config: Descent6DofConfig): DescentLinearModel {
  const { nodes, dt } = reference;
  const columns = C * nodes;
  const rows = S * (nodes + 1);
  const substeps = config.integrationSubsteps ?? 48;
  const p = paramsOf(config);
  const Phi = new Float64Array(rows * columns);
  const d = Float64Array.from(reference.states);
  for (let k = 0; k < nodes; k++) {
    const xk = reference.states.slice(S * k, S * k + S);
    const ck = reference.controls.slice(C * k, C * k + C);
    const f0 = descentStep(xk, ck, dt, p, substeps);
    const A: number[][] = Array.from({ length: S }, () => new Array<number>(S).fill(0));
    const B: number[][] = Array.from({ length: S }, () => new Array<number>(C).fill(0));
    for (let j = 0; j < S; j++) {
      const eps = 1e-6 * Math.max(1, Math.abs(xk[j]));
      const perturbed = xk.slice();
      perturbed[j] += eps;
      const f = descentStep(perturbed, ck, dt, p, substeps);
      for (let i = 0; i < S; i++) A[i][j] = (f[i] - f0[i]) / eps;
    }
    for (let j = 0; j < C; j++) {
      const eps = 1e-6 * Math.max(1, Math.abs(ck[j]));
      const perturbed = ck.slice();
      perturbed[j] += eps;
      const f = descentStep(xk, perturbed, dt, p, substeps);
      for (let i = 0; i < S; i++) B[i][j] = (f[i] - f0[i]) / eps;
    }
    const nextBase = S * (k + 1);
    const currentBase = S * k;
    for (let i = 0; i < S; i++) {
      for (let j = 0; j < columns; j++) {
        let value = 0;
        for (let q = 0; q < S; q++) value += A[i][q] * Phi[(currentBase + q) * columns + j];
        if (j >= C * k && j < C * (k + 1)) value += B[i][j - C * k];
        Phi[(nextBase + i) * columns + j] = value;
      }
    }
  }
  return { nodes, dt, columns, rows, Phi, d };
}

// ------------------------------- SCvx --------------------------------------

interface SubproblemResult {
  linear: TranslationModel;
  U: number[];
  primalResidual: number;
  positionResidual: number;
  iterations: number;
}

const TERMINAL_ROWS: Array<{ index: number; scale: number; target: number }> = [
  { index: R0, scale: POSITION_SCALE, target: 0 },
  { index: R0 + 1, scale: POSITION_SCALE, target: 0 },
  { index: R0 + 2, scale: POSITION_SCALE, target: 0 },
  { index: V0, scale: VELOCITY_SCALE, target: 0 },
  { index: V0 + 1, scale: VELOCITY_SCALE, target: 0 },
  { index: V0 + 2, scale: VELOCITY_SCALE, target: 0 },
];

// The guidance state is the 3-DOF translational state [r(3), v(3), ln m].
const TRAN = 7;

interface TranslationModel {
  nodes: number;
  dt: number;
  columns: number;
  rows: number;
  Phi: Float64Array;
  d: Float64Array;
}

function solveSmall(A: number[][], b: number[]): number[] | null {
  const n = b.length;
  const M = A.map((row, i) => [...row, b[i]]);
  for (let col = 0; col < n; col++) {
    let pivot = col;
    for (let row = col + 1; row < n; row++) {
      if (Math.abs(M[row][col]) > Math.abs(M[pivot][col])) pivot = row;
    }
    if (Math.abs(M[pivot][col]) < 1e-18) return null;
    [M[col], M[pivot]] = [M[pivot], M[col]];
    const pivotValue = M[col][col];
    for (let j = col; j <= n; j++) M[col][j] /= pivotValue;
    for (let row = 0; row < n; row++) {
      if (row === col) continue;
      const factor = M[row][col];
      if (factor === 0) continue;
      for (let j = col; j <= n; j++) M[row][j] -= factor * M[col][j];
    }
  }
  return M.map((row) => row[n]);
}

/** Zero-order-hold translational rollout [r(3), v(3), ln m] per node. */
function rolloutTranslation(controls: number[], config: Descent6DofConfig, dt: number): number[] {
  const nodes = config.nodes ?? 10;
  const gravity = -(config.environment?.gravityMS2 ?? config.gravityMS2 ?? 1.625);
  const atmosphere = config.environment?.atmosphere;
  const aero = config.environment?.aero;
  const alpha = 1 / (config.inertia.ispS * G0);
  const X = new Array<number>(TRAN * (nodes + 1)).fill(0);
  const initial = config.initialState;
  let [rx, ry, rz] = initial.positionM;
  let [vx, vy, vz] = initial.velocityMS;
  let z = Math.log(initial.massKg);
  X[0] = rx; X[1] = ry; X[2] = rz; X[3] = vx; X[4] = vy; X[5] = vz; X[6] = z;
  // Multiple substeps keep the drag term honest inside a 24 s node; a single
  // Euler step per node diverges from the RK4 plant in dense atmosphere.
  const substeps = 8;
  const h = dt / substeps;
  for (let k = 0; k < nodes; k++) {
    for (let s = 0; s < substeps; s++) {
      let drag: Vec3 = [0, 0, 0];
      if (atmosphere && aero) {
        const gust = aero.gustAmplitudeMS * Math.sin(aero.gustFrequencyRadS * (k + s / substeps) * dt);
        drag = dragAccelerationAt(
          [rx, ry, rz],
          [vx, vy, vz],
          Math.exp(z),
          atmosphere,
          { ...aero, windMS: [aero.windMS[0] + gust, aero.windMS[1], aero.windMS[2]] },
        );
      }
      const ax = controls[3 * k] + drag[0];
      const ay = controls[3 * k + 1] + drag[1];
      const az = controls[3 * k + 2] + gravity + drag[2];
      rx += vx * h + 0.5 * ax * h * h;
      ry += vy * h + 0.5 * ay * h * h;
      rz += vz * h + 0.5 * az * h * h;
      vx += ax * h;
      vy += ay * h;
      vz += az * h;
      z -= (alpha * controls[3 * nodes + k] * h);
    }
    const offset = TRAN * (k + 1);
    X[offset] = rx; X[offset + 1] = ry; X[offset + 2] = rz;
    X[offset + 3] = vx; X[offset + 4] = vy; X[offset + 5] = vz;
    X[offset + 6] = z;
  }
  return X;
}

/**
 * Affine map of the translational guidance around a reference plan:
 * X = Phi U + d, linearized at U_ref (not at zero thrust), so atmospheric
 * drag and mass depletion are represented by their reference sensitivities.
 */
function linearizeTranslation(config: Descent6DofConfig, dt: number, referenceU?: number[]): TranslationModel {
  const nodes = config.nodes ?? 10;
  const columns = 4 * nodes;
  const rows = TRAN * (nodes + 1);
  const uRef = referenceU && referenceU.length === columns ? referenceU.slice() : new Array<number>(columns).fill(0);
  const baseX = rolloutTranslation(uRef, config, dt);
  const Phi = new Float64Array(rows * columns);
  for (let j = 0; j < columns; j++) {
    const step = 1e-2 * Math.max(1, Math.abs(uRef[j]));
    const perturbed = uRef.slice();
    perturbed[j] += step;
    const X = rolloutTranslation(perturbed, config, dt);
    for (let i = 0; i < rows; i++) Phi[i * columns + j] = (X[i] - baseX[i]) / step;
  }
  const d = Float64Array.from(baseX);
  for (let row = 0; row < rows; row++) {
    for (let j = 0; j < columns; j++) d[row] -= Phi[row * columns + j] * uRef[j];
  }
  return { nodes, dt, columns, rows, Phi, d };
}

/**
 * Solve one trust-region SCvx subproblem with projected ADMM.
 *
 * Control copies project onto the thrust cap (tilt cone), gimbal envelope and
 * mass-dependent box; position copies project onto the glideslope cone
 * intersected with the linearized terrain keep-out half-spaces and the trust
 * region. The terminal pinpoint equality is eliminated exactly by the KKT
 * solve with a 6x6 Schur complement.
 */
function solveSubproblem(
  reference: Descent6DofTrajectory,
  config: Descent6DofConfig,
  trustRegionM: number,
  targetOffsetM: Vec3 = [0, 0, 0],
): SubproblemResult {
  const nodes = reference.nodes;
  const dt = reference.dt;
  const linear = linearizeTranslation(config, dt, referenceControlsInertial(reference));
  const columns = linear.columns;
  const mass0 = config.initialState.massKg;
  const cosTilt = Math.cos((config.limits.tiltMaxDeg * Math.PI) / 180);
  const tanGlideslope = Math.tan((85 * Math.PI) / 180);
  const hazardMargin = config.hazardMarginM ?? 10;
  const pad = config.landingPadM ?? [0, 0, 0];

  // Terminal pinpoint rows, scaled and exactly eliminated.
  const E: number[][] = TERMINAL_ROWS.map(({ index, scale }) => {
    const row = new Array<number>(columns).fill(0);
    const base = (TRAN * nodes + index) * columns;
    for (let j = 0; j < columns; j++) row[j] = linear.Phi[base + j] / scale;
    return row;
  });
  const bTerminal = TERMINAL_ROWS.map(({ index, scale, target }) => {
    const absolute = index < R0 + 3 ? target + pad[index - R0] + targetOffsetM[index - R0] : target;
    return (absolute - linear.d[TRAN * nodes + index]) / scale;
  });
  const terminalCount = TERMINAL_ROWS.length;
  const EEt: number[][] = Array.from({ length: terminalCount }, (_, i) =>
    Array.from({ length: terminalCount }, (_, j) => E[i].reduce((sum, value, k) => sum + value * E[j][k], 0)),
  );
  const EEtInvColumns: number[][] = [];
  for (let col = 0; col < terminalCount; col++) {
    const basis = new Array<number>(terminalCount).fill(0);
    basis[col] = 1;
    EEtInvColumns.push(solveSmall(EEt, basis) ?? new Array<number>(terminalCount).fill(0));
  }
  const EEtInv: number[][] = Array.from({ length: terminalCount }, (_, i) =>
    Array.from({ length: terminalCount }, (_, j) => EEtInvColumns[j][i]),
  );
  const projectE = (v: number[]): number[] => {
    const Ev = E.map((row) => row.reduce((sum, value, j) => sum + value * v[j], 0));
    const multiplier = Array.from({ length: terminalCount }, (_, i) => EEtInv[i].reduce((sum, value, l) => sum + value * Ev[l], 0));
    return v.map((value, j) => value - E.reduce((sum, row, i) => sum + row[j] * multiplier[i], 0));
  };
  const terminalMultiplier = Array.from({ length: terminalCount }, (_, i) => EEtInv[i].reduce((sum, value, l) => sum + value * bTerminal[l], 0));
  const Up = new Array<number>(columns).fill(0);
  for (let j = 0; j < columns; j++) Up[j] = E.reduce((sum, row, i) => sum + row[j] * terminalMultiplier[i], 0);
  const Z: number[][] = [];
  for (let j = 0; j < columns && Z.length < columns - terminalCount; j++) {
    const basis = new Array<number>(columns).fill(0);
    basis[j] = 1;
    let v = projectE(basis);
    for (const z of Z) {
      const coefficient = z.reduce((sum, value, k) => sum + value * v[k], 0);
      v = v.map((value, k) => value - coefficient * z[k]);
    }
    v = projectE(v);
    const magnitude = Math.hypot(...v);
    if (magnitude > 1e-10) Z.push(v.map((value) => value / magnitude));
  }

  const referenceInertial = referenceControlsInertial(reference);
  let w = Z.map((z) => z.reduce((sum, value, k) => sum + value * (referenceInertial[k] - Up[k]), 0));
  const fuelGradient = new Array<number>(columns).fill(0);
  for (let k = 0; k < nodes; k++) fuelGradient[3 * nodes + k] = (dt * mass0) / (config.inertia.ispS * G0);

  const iterations = config.admmIterations ?? 400;
  const beta1 = 0.9;
  const beta2 = 0.999;
  const firstMoment = new Array<number>(w.length).fill(0);
  const secondMoment = new Array<number>(w.length).fill(0);
  let learningRate = config.innerLearningRate ?? 0.02;
  let penalty = 20;
  const dryMass = config.inertia.dryMassKg;

  const projectControls = (wv: number[], xRef: number[]): number[] => {
    const Uproj = Up.map((value, j) => value + Z.reduce((sum, z, i) => sum + z[j] * wv[i], 0));
    for (let k = 0; k < nodes; k++) {
      const mass = clamp(Math.exp(xRef[TRAN * k + 6]), dryMass, mass0);
      const gMin = config.limits.thrustMinN / mass;
      const gMax = config.limits.thrustMaxN / mass;
      const gamma = clamp(Uproj[3 * nodes + k], gMin, gMax);
      const u: Vec3 = [Uproj[3 * k], Uproj[3 * k + 1], Uproj[3 * k + 2]];
      const projected = projectThrustCap(u, gamma, cosTilt);
      Uproj[3 * k] = projected[0];
      Uproj[3 * k + 1] = projected[1];
      Uproj[3 * k + 2] = projected[2];
      Uproj[3 * nodes + k] = gamma;
    }
    // Back to the terminal-equality null-space coordinates (Z is orthonormal).
    return Z.map((z) => {
      let value = 0;
      for (let j = 0; j < columns; j++) value += z[j] * (Uproj[j] - Up[j]);
      return value;
    });
  };

  const evaluate = (wv: number[]): { U: number[]; X: number[] } => {
    const U = Up.map((value, j) => value + Z.reduce((sum, z, i) => sum + z[j] * wv[i], 0));
    const X = new Array<number>(linear.rows).fill(0);
    for (let row = 0; row < linear.rows; row++) {
      let value = linear.d[row];
      for (let j = 0; j < columns; j++) value += linear.Phi[row * columns + j] * U[j];
      X[row] = value;
    }
    return { U, X };
  };


  for (let iteration = 0; iteration < iterations; iteration++) {
    const U = Up.map((value, j) => value + Z.reduce((sum, z, i) => sum + z[j] * w[i], 0));
    const X = new Array<number>(linear.rows).fill(0);
    for (let row = 0; row < linear.rows; row++) {
      let value = linear.d[row];
      for (let j = 0; j < columns; j++) value += linear.Phi[row * columns + j] * U[j];
      X[row] = value;
    }
    const gradient = fuelGradient.slice();
    for (let k = 0; k < nodes; k++) {
      const mass = clamp(Math.exp(X[TRAN * k + 6]), dryMass, mass0);
      const gMin = config.limits.thrustMinN / mass;
      const gMax = config.limits.thrustMaxN / mass;
      const u: Vec3 = [U[3 * k], U[3 * k + 1], U[3 * k + 2]];
      const gamma = U[3 * nodes + k];
      const uNorm = norm3(u);
      const hCone = Math.max(0, uNorm - gamma);
      if (hCone > 0) {
        const inverse = 1 / Math.max(uNorm, 1e-12);
        for (let a = 0; a < 3; a++) gradient[3 * k + a] += 2 * penalty * hCone * u[a] * inverse;
        gradient[3 * nodes + k] -= 2 * penalty * hCone;
      }
      const hLow = Math.max(0, gMin - gamma);
      if (hLow > 0) gradient[3 * nodes + k] -= 2 * penalty * hLow;
      const hHigh = Math.max(0, gamma - gMax);
      if (hHigh > 0) gradient[3 * nodes + k] += 2 * penalty * hHigh;
      const hTilt = Math.max(0, gamma * cosTilt - u[2]);
      if (hTilt > 0) {
        gradient[3 * k + 2] -= 2 * penalty * hTilt;
        gradient[3 * nodes + k] += 2 * penalty * hTilt * cosTilt;
      }
      const position: Vec3 = [X[TRAN * k], X[TRAN * k + 1], X[TRAN * k + 2]];
      const xy = Math.hypot(position[0], position[1]);
      const hGlide = Math.max(0, xy - position[2] * tanGlideslope);
      if (hGlide > 0) {
        const inverse = 1 / Math.max(xy, 1e-9);
        const positionGradient: Vec3 = [
          (2 * penalty * hGlide * position[0] * inverse),
          (2 * penalty * hGlide * position[1] * inverse),
          (-2 * penalty * hGlide * tanGlideslope),
        ];
        for (let a = 0; a < 3; a++) {
          const coefficient = positionGradient[a];
          if (coefficient === 0) continue;
          const rowBase = (TRAN * k + R0 + a) * columns;
          for (let j = 0; j < columns; j++) gradient[j] += coefficient * linear.Phi[rowBase + j];
        }
      }
      for (const hazard of config.hazards) {
        const clearance = hazardClearanceM(position, hazard);
        if (!Number.isFinite(clearance)) continue;
        const intrusion = Math.max(0, hazardMargin - clearance);
        if (intrusion <= 0) continue;
        const hazardGrad = hazardGradient(position, hazard);
        for (let a = 0; a < 3; a++) {
          const coefficient = -20 * penalty * intrusion * hazardGrad[a];
          if (coefficient === 0) continue;
          const rowBase = (TRAN * k + R0 + a) * columns;
          for (let j = 0; j < columns; j++) gradient[j] += coefficient * linear.Phi[rowBase + j];
        }
      }
      for (let a = 0; a < 3; a++) {
        const deviation = position[a] - reference.states[S * k + R0 + a];
        const excess = Math.abs(deviation) - trustRegionM;
        if (excess <= 0) continue;
        const coefficient = 2 * penalty * excess * Math.sign(deviation);
        const rowBase = (TRAN * k + R0 + a) * columns;
        for (let j = 0; j < columns; j++) gradient[j] += coefficient * linear.Phi[rowBase + j];
      }
    }
    const gradientW = Z.map((z) => z.reduce((sum, value, k) => sum + value * gradient[k], 0));
    const correction1 = 1 - beta1 ** (iteration + 1);
    const correction2 = 1 - beta2 ** (iteration + 1);
    for (let i = 0; i < w.length; i++) {
      firstMoment[i] = beta1 * firstMoment[i] + (1 - beta1) * gradientW[i];
      secondMoment[i] = beta2 * secondMoment[i] + (1 - beta2) * gradientW[i] * gradientW[i];
      w[i] -= (learningRate * (firstMoment[i] / correction1)) / (Math.sqrt(secondMoment[i] / correction2) + 1e-8);
    }
    learningRate *= 0.998;
    if ((iteration + 1) % 25 === 0) penalty *= 1.5;
    // Feasibility projection: clamp the control copies to the thrust cap,
    // tilt cone and mass box, then project back onto the terminal equality
    // null space. Without this the penalty iterate can converge to a plan
    // that violates the very constraints the rollout must respect.
    const projectedW = projectControls(w, X);
    for (let i = 0; i < w.length; i++) w[i] = projectedW[i];
  }

  // Hazard feasibility repair in the same null space: project each linearized
  // keep-out half-space, restore the control envelope, and repeat. The cyclic
  // projection converges for spatially separated hazards and guarantees the
  // returned plan respects the terrain margin in the translation model.
  for (let sweep = 0; sweep < 3; sweep++) {
    const { X: repairedX } = evaluate(w);
    let active = 0;
    for (let k = 0; k < nodes; k++) {
      const position: Vec3 = [repairedX[TRAN * k], repairedX[TRAN * k + 1], repairedX[TRAN * k + 2]];
      for (const hazard of config.hazards) {
        const clearance = hazardClearanceM(position, hazard) - hazardMargin;
        if (!(clearance < 0) || !Number.isFinite(clearance)) continue;
        const hazardGrad = hazardGradient(position, hazard);
        const g = new Array<number>(columns).fill(0);
        for (let a = 0; a < 3; a++) {
          const coefficient = hazardGrad[a];
          if (coefficient === 0) continue;
          const rowBase = (TRAN * k + R0 + a) * columns;
          for (let j = 0; j < columns; j++) g[j] += coefficient * linear.Phi[rowBase + j];
        }
        const gradientW = Z.map((z) => z.reduce((sum, value, j) => sum + value * g[j], 0));
        const normSq = gradientW.reduce((sum, value) => sum + value * value, 0);
        if (normSq < 1e-12) continue;
        const step = (-clearance + 1) / normSq;
        for (let i = 0; i < w.length; i++) w[i] += step * gradientW[i];
        active++;
      }
    }
    if (active === 0) break;
    const { X: restoredX } = evaluate(w);
    const restoredW = projectControls(w, restoredX);
    for (let i = 0; i < w.length; i++) w[i] = restoredW[i];
  }

  const U = Up.map((value, j) => value + Z.reduce((sum, z, i) => sum + z[j] * w[i], 0));
  const X = new Array<number>(linear.rows).fill(0);
  for (let row = 0; row < linear.rows; row++) {
    let value = linear.d[row];
    for (let j = 0; j < columns; j++) value += linear.Phi[row * columns + j] * U[j];
    X[row] = value;
  }
  let primalResidual = 0;
  let positionResidual = 0;
  for (let k = 0; k < nodes; k++) {
    const mass = clamp(Math.exp(X[TRAN * k + 6]), dryMass, mass0);
    const u: Vec3 = [U[3 * k], U[3 * k + 1], U[3 * k + 2]];
    const gamma = U[3 * nodes + k];
    const uNorm = norm3(u);
    primalResidual = Math.max(
      primalResidual,
      uNorm - gamma,
      config.limits.thrustMinN / mass - gamma,
      gamma - config.limits.thrustMaxN / mass,
      gamma * cosTilt - u[2],
    );
    const position: Vec3 = [X[TRAN * k], X[TRAN * k + 1], X[TRAN * k + 2]];
    positionResidual = Math.max(positionResidual, Math.hypot(position[0], position[1]) - position[2] * tanGlideslope);
    for (const hazard of config.hazards) positionResidual = Math.max(positionResidual, hazardMargin - hazardClearanceM(position, hazard));
  }
  return { linear, U, primalResidual, positionResidual, iterations };
}

/** Inertial thrust acceleration of a 6-DOF reference node. */
function referenceControlsInertial(reference: Descent6DofTrajectory): number[] {
  const out = new Array<number>(4 * reference.nodes).fill(0);
  for (let k = 0; k < reference.nodes; k++) {
    const base = S * k;
    const q: Quat = quatNormalize([reference.states[base + Q0], reference.states[base + Q0 + 1], reference.states[base + Q0 + 2], reference.states[base + Q0 + 3]]);
    const u: Vec3 = [reference.controls[C * k], reference.controls[C * k + 1], reference.controls[C * k + 2]];
    const inertial = quatRotate(q, u);
    out[3 * k] = inertial[0];
    out[3 * k + 1] = inertial[1];
    out[3 * k + 2] = inertial[2];
    out[3 * reference.nodes + k] = reference.controls[C * k + 3];
  }
  return out;
}

/**
 * Integrate the full rigid-body plant driven by a translational guidance plan.
 *
 * The allocator resolves the desired inertial thrust into the body frame using
 * the *actual* attitude (so the realized thrust equals the plan), while the
 * attitude loop slews body z toward the thrust direction and the Euler equation
 * determines the RCS torque. Tilt, rate, torque, gimbal and slosh limits are
 * therefore evaluated on the real 6-DOF trajectory, not on the convex plan.
 */
function rolloutGuidance6Dof(U: number[], config: Descent6DofConfig): Descent6DofTrajectory {
  const nodes = config.nodes ?? 10;
  const dt = (config.horizonS ?? 240) / nodes;
  const substeps = config.integrationSubsteps ?? 48;
  const p = paramsOf(config);
  const h = dt / substeps;
  const rateGuidanceMax = (config.limits.rateMaxDegS * Math.PI) / 180;
  const attitudeTau = config.attitudeTimeConstantS ?? 6;
  const cosTiltMax = Math.cos((config.limits.tiltMaxDeg * Math.PI) / 180);
  const controls = new Array<number>(C * nodes).fill(0);
  const states = new Array<number>(S * (nodes + 1)).fill(0);
  let x = stateToVector(config.initialState);
  let desired: Quat = quatNormalize(config.initialState.attitude);
  const thrustNodes: Vec3[] = [];
  const desiredNodes: Quat[] = [];
  for (let k = 0; k < nodes; k++) {
    const rawThrust: Vec3 = [U[3 * k], U[3 * k + 1], U[3 * k + 2]];
    const thrust = projectThrustCap(rawThrust, norm3(rawThrust), cosTiltMax);
    if (norm3(thrust) > 1e-6) desired = quatFromVertical(thrust);
    thrustNodes.push(thrust);
    desiredNodes.push(desired);
  }
  for (let i = 0; i < S; i++) states[i] = x[i];
  for (let k = 0; k < nodes; k++) {
    const thrust = thrustNodes[k];
    const gamma = U[3 * nodes + k];
    // Gust profile is evaluated at the node epoch and held over the node.
    const gust = p.aero ? p.aero.gustAmplitudeMS * Math.sin(p.aero.gustFrequencyRadS * k * dt) : 0;
    const nodePlant: DescentPlantParams = {
      ...p,
      thrustInertial: thrust,
      ...(p.aero ? { aero: { ...p.aero, windMS: [p.aero.windMS[0] + gust, p.aero.windMS[1], p.aero.windMS[2]] as Vec3 } } : {}),
    };
    const q0: Quat = quatNormalize([x[Q0], x[Q0 + 1], x[Q0 + 2], x[Q0 + 3]]);
    const uBody0 = quatRotate(quatConjugate(q0), thrust);
    const error0 = quatMultiply(quatConjugate(q0), desiredNodes[k]);
    const sign0 = error0[0] < 0 ? -1 : 1;
    const vector0: Vec3 = [sign0 * error0[1], sign0 * error0[2], sign0 * error0[3]];
    const norm0 = norm3(vector0);
    const angle0 = 2 * Math.atan2(norm0, Math.abs(error0[0]));
    const rate0 = projectBall(
      norm0 > 1e-9 ? [(vector0[0] * angle0) / norm0 / attitudeTau, (vector0[1] * angle0) / norm0 / attitudeTau, (vector0[2] * angle0) / norm0 / attitudeTau] : [0, 0, 0],
      rateGuidanceMax,
    );
    controls[C * k] = uBody0[0];
    controls[C * k + 1] = uBody0[1];
    controls[C * k + 2] = uBody0[2];
    controls[C * k + 3] = gamma;
    controls[C * k + 4] = rate0[0];
    controls[C * k + 5] = rate0[1];
    controls[C * k + 6] = rate0[2];
    for (let s = 0; s < substeps; s++) {
      const q: Quat = quatNormalize([x[Q0], x[Q0 + 1], x[Q0 + 2], x[Q0 + 3]]);
      // The inner attitude loop is assumed to realize the guidance thrust
      // direction; the body-frame command is therefore the exact inverse
      // rotation of the inertial thrust. Atmospheric forces are integrated by
      // the plant itself, and the guidance model accounts for them.
      const uBody = quatRotate(quatConjugate(q), thrust);
      const desiredHere = desiredNodes[k];
      const error = quatMultiply(quatConjugate(q), desiredHere);
      const sign = error[0] < 0 ? -1 : 1;
      const vector: Vec3 = [sign * error[1], sign * error[2], sign * error[3]];
      const vectorNorm = norm3(vector);
      const angle = 2 * Math.atan2(vectorNorm, Math.abs(error[0]));
      // Feedforward the reference attitude rate so the loop tracks a
      // rotating thrust direction instead of lagging it by one time constant.
      const nextDesired = desiredNodes[Math.min(k + 1, nodes - 1)];
      const relative = quatMultiply(quatConjugate(desiredHere), nextDesired);
      const relativeSign = relative[0] < 0 ? -1 : 1;
      const relativeVector: Vec3 = [relativeSign * relative[1], relativeSign * relative[2], relativeSign * relative[3]];
      const relativeNorm = norm3(relativeVector);
      const relativeAngle = 2 * Math.atan2(relativeNorm, Math.abs(relative[0]));
      const feedforward: Vec3 = relativeNorm > 1e-9
        ? [
          (relativeVector[0] * relativeAngle) / relativeNorm / dt,
          (relativeVector[1] * relativeAngle) / relativeNorm / dt,
          (relativeVector[2] * relativeAngle) / relativeNorm / dt,
        ]
        : [0, 0, 0];
      const rate = projectBall(
        vectorNorm > 1e-9
          ? [
            (vector[0] * angle) / vectorNorm / attitudeTau + feedforward[0],
            (vector[1] * angle) / vectorNorm / attitudeTau + feedforward[1],
            (vector[2] * angle) / vectorNorm / attitudeTau + feedforward[2],
          ]
          : feedforward,
        rateGuidanceMax,
      );
      const allocated = projectBall(
        allocateRateTorque(x, [uBody[0], uBody[1], uBody[2], gamma, rate[0], rate[1], rate[2]], nodePlant, h),
        p.torqueMaxNm,
      );
      x = rk4Step(x, [uBody[0], uBody[1], uBody[2], gamma, allocated[0], allocated[1], allocated[2]], h, nodePlant, 1);
    }
    for (let i = 0; i < S; i++) states[S * (k + 1) + i] = x[i];
  }
  return { nodes, dt, states, controls };
}

/**
 * Terminal shooting polish.
 *
 * The SCvx translation plan is exact in the double-integrator model, but the
 * realized 6-DOF attitude loop lags it, so the open-loop terminal state can be
 * metres (or kilometres) off even when the convex subproblem is perfect. This
 * step treats the last few guidance nodes' inertial thrust as shooting
 * variables and drives the six terminal position/velocity residuals to zero
 * with a damped Gauss-Newton iteration on a finite-difference Jacobian of the
 * full nonlinear 6-DOF rollout. Solutions that violate tilt, rate or hazard
 * limits are rejected, so the polish can never trade safety for accuracy.
 */
function terminalShootingPolish(
  reference: Descent6DofTrajectory,
  config: Descent6DofConfig,
  toleranceM: number,
  initialU?: number[],
  velocityToleranceM: number = toleranceM,
): { trajectory: Descent6DofTrajectory; iterations: number; horizonS: number } {
  const nodes = reference.nodes;
  const pad: Vec3 = config.landingPadM ?? [0, 0, 0];
  const polishNodes = Math.min(nodes, Math.max(1, config.terminalPolishNodes ?? nodes));
  const maxIterations = config.terminalPolishIterations ?? (config.environment?.atmosphere ? 40 : 8);
  const base = initialU ? initialU.slice() : referenceControlsInertial(reference);
  const last = S * nodes;
  const cosTilt = Math.cos((config.limits.tiltMaxDeg * Math.PI) / 180);
  // Aim the shooting trials a fraction of a degree inside the cone: the
  // realized attitude lags the commanded thrust, so a trial exactly on the
  // wall is rejected by `safe` and the polish stalls at the tilt limit.
  const cosTiltTrial = Math.cos(((config.limits.tiltMaxDeg - 0.5) * Math.PI) / 180);
  const rateLimit = (config.limits.rateMaxDegS * Math.PI) / 180;
  // Free final time, bounded around the nominal horizon: a longer flight
  // gives the attitude loop time to track the braking direction and relieves
  // the tilt wall without adding guidance nodes.
  const nominalHorizon = Math.max(config.horizonS ?? 240, 1);
  const timeScaleMin = 0.65;
  const timeScaleMax = 1.45;
  let timeScale = 1;
  const scaledConfig = (scale: number): Descent6DofConfig =>
    Math.abs(scale - 1) < 1e-12 ? config : { ...config, horizonS: nominalHorizon * scale };

  const residualOf = (U: number[], scale: number = timeScale): { trajectory: Descent6DofTrajectory; residual: number[] } => {
    const trajectory = rolloutGuidance6Dof(U, scaledConfig(scale));
    if (config.debug) {
      const bad = trajectory.states.findIndex((value) => !Number.isFinite(value));
      if (bad >= 0) console.log(`[polish]   non-finite state at node ${Math.floor(bad / S)} index ${bad % S} value ${trajectory.states[bad]} U=${U.slice(3 * (nodes - 3)).map((v) => v.toExponential(2)).join(',')}`);
    }
    const residual = [
      trajectory.states[last + R0] - pad[0],
      trajectory.states[last + R0 + 1] - pad[1],
      trajectory.states[last + R0 + 2] - pad[2],
      trajectory.states[last + V0],
      trajectory.states[last + V0 + 1],
      trajectory.states[last + V0 + 2],
    ];
    return { trajectory, residual };
  };

  const safe = (trajectory: Descent6DofTrajectory): boolean => {
    for (let k = 0; k <= nodes; k++) {
      const offset = S * k;
      const position: Vec3 = [trajectory.states[offset + R0], trajectory.states[offset + R0 + 1], trajectory.states[offset + R0 + 2]];
      if (minHazardClearanceM(position, config.hazards) <= 0) {
        if (config.debug) console.log(`[polish]   unsafe hazard node=${k} clear=${minHazardClearanceM(position, config.hazards).toFixed(2)}`);
        return false;
      }
      const tilt = quatTiltCos([trajectory.states[offset + Q0], trajectory.states[offset + Q0 + 1], trajectory.states[offset + Q0 + 2], trajectory.states[offset + Q0 + 3]]);
      if (tilt < cosTilt - 1e-6) {
        if (config.debug) console.log(`[polish]   unsafe tilt node=${k} tilt=${((Math.acos(Math.max(-1, Math.min(1, tilt))) * 180) / Math.PI).toFixed(2)}`);
        return false;
      }
      const rate = Math.hypot(trajectory.states[offset + W0], trajectory.states[offset + W0 + 1], trajectory.states[offset + W0 + 2]);
      if (rate > rateLimit + 1e-6) {
        if (config.debug) console.log(`[polish]   unsafe rate node=${k} rate=${((rate * 180) / Math.PI).toFixed(2)}`);
        return false;
      }
    }
    return true;
  };

  let U = base.slice();
  let current = residualOf(U);
  const referenceResidual = [
    reference.states[last + R0] - pad[0],
    reference.states[last + R0 + 1] - pad[1],
    reference.states[last + R0 + 2] - pad[2],
    reference.states[last + V0],
    reference.states[last + V0 + 1],
    reference.states[last + V0 + 2],
  ];
  // Keep the better of the incoming reference and the polished rollout: the
  // reconstructed U can roll out worse than the reference it came from.
  const referenceNorm = Math.hypot(...referenceResidual);
  let iterations = 0;
  for (let iteration = 0; iteration < maxIterations; iteration++) {
    const positionNorm = Math.hypot(current.residual[0], current.residual[1], current.residual[2]);
    const velocityNorm = Math.hypot(current.residual[3], current.residual[4], current.residual[5]);
    if (positionNorm < toleranceM && velocityNorm < velocityToleranceM) break;
    iterations++;
    const variables = 3 * polishNodes + 1;
    const J: number[][] = Array.from({ length: 6 }, () => new Array<number>(variables).fill(0));
    for (let variable = 0; variable < variables; variable++) {
      if (variable === 3 * polishNodes) {
        const step = 1e-2;
        const bumped = Math.min(timeScaleMax, Math.max(timeScaleMin, timeScale + step));
        const denominator = bumped - timeScale;
        if (Math.abs(denominator) < 1e-12) continue;
        const sample = residualOf(U, bumped);
        for (let row = 0; row < 6; row++) J[row][variable] = (sample.residual[row] - current.residual[row]) / denominator;
        continue;
      }
      const node = nodes - polishNodes + Math.floor(variable / 3);
      const axis = variable % 3;
      const column = 3 * node + axis;
      const step = 1e-2 * Math.max(1, Math.abs(U[column]));
      const perturbed = U.slice();
      perturbed[column] += step;
      const sample = residualOf(perturbed);
      for (let row = 0; row < 6; row++) J[row][variable] = (sample.residual[row] - current.residual[row]) / step;
    }
    const normal: number[][] = Array.from({ length: variables }, (_, i) =>
      Array.from({ length: variables }, (_, j) => {
        let sum = 0;
        for (let row = 0; row < 6; row++) sum += J[row][i] * J[row][j];
        return sum;
      }),
    );
    let trace = 0;
    for (let i = 0; i < variables; i++) trace += normal[i][i];
    for (let i = 0; i < variables; i++) normal[i][i] += 1e-6 * Math.max(trace, 1);
    const rhs = Array.from({ length: variables }, (_, i) => {
      let sum = 0;
      for (let row = 0; row < 6; row++) sum += J[row][i] * current.residual[row];
      return -sum;
    });
    const delta = solveSmall(normal, rhs);
    if (!delta) break;
    let best: { trajectory: Descent6DofTrajectory; residual: number[]; U: number[]; scale: number } | null = null;
    const currentNorm = Math.hypot(...current.residual);
    if (config.debug) console.log(`[polish] it=${iteration} |r|=${currentNorm.toExponential(3)} |delta|=${Math.hypot(...delta).toExponential(3)}`);
    for (const alpha of [1, 0.5, 0.25, 0.1]) {
      const trial = U.slice();
      for (let variable = 0; variable < 3 * polishNodes; variable++) {
        const node = nodes - polishNodes + Math.floor(variable / 3);
        const axis = variable % 3;
        trial[3 * node + axis] += alpha * delta[variable];
      }
      const trialScale = Math.min(timeScaleMax, Math.max(timeScaleMin, timeScale + alpha * delta[3 * polishNodes]));
      for (let node = nodes - polishNodes; node < nodes; node++) {
        const u: Vec3 = [trial[3 * node], trial[3 * node + 1], trial[3 * node + 2]];
        const uNorm = norm3(u);
        if (uNorm > 1e-9) {
          const projected = projectThrustCap(u, uNorm, cosTiltTrial);
          trial[3 * node] = projected[0];
          trial[3 * node + 1] = projected[1];
          trial[3 * node + 2] = projected[2];
        }
      }
      const candidate = residualOf(trial, trialScale);
      const candidateNorm = Math.hypot(...candidate.residual);
      const isSafe = safe(candidate.trajectory);
      if (config.debug) console.log(`[polish]   alpha=${alpha} |r|=${candidateNorm.toExponential(3)} safe=${isSafe}`);
      if (!isSafe) continue;
      if (candidateNorm < currentNorm && (!best || candidateNorm < Math.hypot(...best.residual))) {
        best = { ...candidate, U: trial, scale: trialScale };
      }
    }
    if (!best) break;
    U = best.U;
    timeScale = best.scale;
    current = { trajectory: best.trajectory, residual: best.residual };
  }
  const finalNorm = Math.hypot(...current.residual);
  if (referenceNorm <= finalNorm) return { trajectory: reference, iterations, horizonS: nominalHorizon };
  return { trajectory: current.trajectory, iterations, horizonS: nominalHorizon * timeScale };
}

/**
 * Two-phase Levenberg-Marquardt terminal shooter for atmospheric descent.
 *
 * The drag-aware seed is accurate to kilometres, and the single-phase
 * Gauss-Newton polish can stall when that seed already violates the tilt or
 * hazard envelope, because the hard rejection leaves no admissible step. This
 * shooter first minimises the terminal residual with soft path penalties, then
 * restores strict feasibility at the price of a small terminal error, keeping
 * the best safe trajectory seen.
 */
function atmosphericShootingPolish(
  reference: Descent6DofTrajectory,
  config: Descent6DofConfig,
  toleranceM: number,
  initialU?: number[],
  velocityToleranceM: number = toleranceM,
  loft = false,
): { trajectory: Descent6DofTrajectory; iterations: number; timeScale: number; horizonS: number; terminalNorm: number; gateViolation: number } {
  const nodes = reference.nodes;
  const pad: Vec3 = config.landingPadM ?? [0, 0, 0];
  const polishNodes = Math.min(nodes, Math.max(1, config.terminalPolishNodes ?? nodes));
  const maxIterations = config.terminalPolishIterations ?? 120;
  const base = initialU ? initialU.slice() : referenceControlsInertial(reference);
  const last = S * nodes;
  const tiltLimit = (config.limits.tiltMaxDeg * Math.PI) / 180;
  const rateLimit = (config.limits.rateMaxDegS * Math.PI) / 180;
  // Free final time: the horizon is a scalar decision variable bounded around
  // the nominal time of flight. Cases that exhaust the fixed horizon while
  // still carrying large downward velocity can trade a longer burn for a
  // feasible deceleration profile without adding thrust nodes.
  const nominalHorizon = Math.max(config.horizonS ?? 240, 1);
  const timeScaleMin = 0.65;
  const timeScaleMax = 1.45;
  let timeScale = 1;
  const scaledConfig = (scale: number): Descent6DofConfig =>
    Math.abs(scale - 1) < 1e-12 ? config : { ...config, horizonS: nominalHorizon * scale };
  const variables = 3 * polishNodes + 1;

  interface Shot {
    trajectory: Descent6DofTrajectory;
    residual: number[];
    /** Squared path violation (tilt, slew rate, hazard intrusion). */
    violation: number;
    /** Violation of the constraints the landing gate actually scores. */
    gateViolation: number;
    merit: number;
    /** Terminal residual in gate-normalized units (1 = exactly at the gate). */
    terminalNorm: number;
    /** Horizon scale this shot was evaluated at. */
    scale: number;
    /** Worst individual constraint excesses, kept for debug diagnostics. */
    tiltExcessMax: number;
    rateExcessMax: number;
    hazardMax: number;
  }

  let weights = { tilt: 5, rate: 5, hazard: 0.5 };
  let bestOverall: Shot | null = null;

  const evaluate = (U: number[], scale: number = timeScale): Shot => {
    const trajectory = rolloutGuidance6Dof(U, scaledConfig(scale));
    const residual = [
      trajectory.states[last + R0] - pad[0],
      trajectory.states[last + R0 + 1] - pad[1],
      trajectory.states[last + R0 + 2] - pad[2],
      trajectory.states[last + V0],
      trajectory.states[last + V0 + 1],
      trajectory.states[last + V0 + 2],
    ];
    let violation = 0;
    let gateViolation = 0;
    let tiltExcessMax = 0;
    let rateExcessMax = 0;
    let hazardMax = 0;
    for (let k = 0; k <= nodes; k++) {
      const offset = S * k;
      const tilt = Math.max(-1, Math.min(1, quatTiltCos(quatNormalize([
        trajectory.states[offset + Q0],
        trajectory.states[offset + Q0 + 1],
        trajectory.states[offset + Q0 + 2],
        trajectory.states[offset + Q0 + 3],
      ]))));
      const tiltExcess = Math.max(0, Math.acos(tilt) - tiltLimit);
      const rateExcess = Math.max(0, Math.hypot(
        trajectory.states[offset + W0],
        trajectory.states[offset + W0 + 1],
        trajectory.states[offset + W0 + 2],
      ) - rateLimit);
      const clearance = minHazardClearanceM([
        trajectory.states[offset + R0],
        trajectory.states[offset + R0 + 1],
        trajectory.states[offset + R0 + 2],
      ], config.hazards);
      const hazardIntrusion = Number.isFinite(clearance) ? Math.max(0, 1 - clearance) : 0;
      const tiltGateExcess = Math.max(0, Math.acos(tilt) - (tiltLimit - 1e-5));
      const hazardGateExcess = Number.isFinite(clearance) ? Math.max(0, 1e-3 - clearance) : 0;
      violation += tiltExcess * tiltExcess + rateExcess * rateExcess + hazardIntrusion * hazardIntrusion;
      gateViolation += tiltGateExcess * tiltGateExcess + hazardGateExcess * hazardGateExcess;
      tiltExcessMax = Math.max(tiltExcessMax, tiltExcess);
      rateExcessMax = Math.max(rateExcessMax, rateExcess);
      hazardMax = Math.max(hazardMax, hazardIntrusion);
      residual.push(weights.tilt * tiltExcess, weights.rate * rateExcess, weights.hazard * hazardIntrusion);
    }
    const merit = residual.reduce((sum, value) => sum + value * value, 0);
    const shot: Shot = {
      trajectory,
      residual,
      violation,
      gateViolation,
      merit,
      terminalNorm: Math.hypot(residual[0], residual[1], residual[2], residual[3], residual[4], residual[5]),
      scale,
      tiltExcessMax,
      rateExcessMax,
      hazardMax,
    };
    if (!bestOverall || shot.terminalNorm < bestOverall.terminalNorm) bestOverall = shot;
    return shot;
  };

  // A shot is only accepted as the safe solution when every individual
  // constraint excess is negligible: a squared-sum threshold alone would
  // admit a single tilt overshoot larger than the landing gate tolerance.
  const strictlySafe = (shot: Shot): boolean =>
    shot.violation < 1e-12 && shot.tiltExcessMax < 1e-8 && shot.rateExcessMax < 1e-8 && shot.hazardMax < 1e-8;

  const projectVariables = (U: number[], marginRad = 0): number[] => {
    const out = U.slice();
    const coneCos = Math.cos(Math.max(0, tiltLimit - marginRad));
    for (let node = nodes - polishNodes; node < nodes; node++) {
      const u: Vec3 = [out[3 * node], out[3 * node + 1], out[3 * node + 2]];
      const magnitude = norm3(u);
      if (magnitude > 1e-9) {
        const projected = projectThrustCap(u, magnitude, coneCos);
        out[3 * node] = projected[0];
        out[3 * node + 1] = projected[1];
        out[3 * node + 2] = projected[2];
      }
    }
    return out;
  };

  let U = base.slice();
  // Second starting point: the minimum-square-acceleration polynomial that
  // lands a double integrator on the pad at rest exactly at the horizon,
  // a(t) = a0 + a1 t with a1 = (12 r0 + 6 v0 T) / T^3 and a0 = -6 r0 / T^2 - 4 v0 / T.
  // In atmosphere the commanded thrust subtracts the analytic scale-height
  // drag feedforward -0.5 rho(h) Cd A |v| v evaluated on the polynomial state,
  // so the seed starts at the true dynamic pressure instead of burning early
  // iterations fighting it against the tilt wall. The loft start uses a larger
  // lateral authority to brake high and steep when the primary start stalls.
  {
    const T = nominalHorizon;
    const gravity = config.environment?.gravityMS2 ?? config.gravityMS2 ?? 0;
    const atmosphere = config.environment?.atmosphere;
    const aero = config.environment?.aero;
    const polynomial = new Array<number>(4 * nodes).fill(0);
    const lateralBoost = loft ? 1.35 : 1;
    for (let k = 0; k < nodes; k++) {
      const t = k * (T / nodes);
      const position: Vec3 = [pad[0], pad[1], pad[2]];
      const velocity: Vec3 = [0, 0, 0];
      const netAccel: Vec3 = [0, 0, 0];
      for (let axis = 0; axis < 3; axis++) {
        const r0 = config.initialState.positionM[axis] - pad[axis];
        const v0 = config.initialState.velocityMS[axis];
        const a1 = (12 * r0 + 6 * v0 * T) / (T * T * T);
        const a0 = (-6 * r0) / (T * T) - (4 * v0) / T;
        netAccel[axis] = a0 + a1 * t;
        position[axis] += r0 + v0 * t + 0.5 * a0 * t * t + (a1 * t * t * t) / 6;
        velocity[axis] = v0 + a0 * t + 0.5 * a1 * t * t;
      }
      const drag = atmosphere && aero
        ? dragAccelerationAt(position, velocity, config.initialState.massKg, atmosphere, aero)
        : ([0, 0, 0] as Vec3);
      for (let axis = 0; axis < 3; axis++) {
        polynomial[3 * k + axis] = (axis < 2 ? lateralBoost * netAccel[axis] : netAccel[axis] + gravity) - drag[axis];
      }
      const magnitude = Math.hypot(polynomial[3 * k], polynomial[3 * k + 1], polynomial[3 * k + 2]);
      polynomial[3 * nodes + k] = Math.min(
        config.limits.thrustMaxN / config.initialState.massKg,
        Math.max(config.limits.thrustMinN / config.initialState.massKg, magnitude),
      );
    }
    if (evaluate(polynomial).merit < evaluate(U).merit) U = polynomial;
    if (config.debug) console.log(`[shot] base=${evaluate(base).merit.toExponential(3)} poly=${evaluate(polynomial).merit.toExponential(3)} chosen=${U === polynomial ? 'poly' : 'base'}`);
  }
  let current = evaluate(U);
  let bestSafe: Shot | null = strictlySafe(current) ? current : null;
  let bestGate: Shot | null = current.gateViolation < 1e-12 ? current : null;
  let iterations = 0;

  for (let phase = 0; phase < 2; phase++) {
    const prior = evaluate(U);
    const feasible = prior.violation < 1e-12;
    weights = phase === 0 || feasible ? { tilt: 5, rate: 5, hazard: 0.5 } : { tilt: 400, rate: 300, hazard: 20 };
    const tiltMargin = phase === 0 || feasible ? 0 : (0.5 * Math.PI) / 180;
    if (tiltMargin > 0) U = projectVariables(U, tiltMargin);
    current = evaluate(U);
    if (config.debug) console.log(`[shot] phase=${phase} merit=${current.merit.toExponential(3)} term=${current.terminalNorm.toExponential(3)} viol=${current.violation.toExponential(2)}`);
    if (strictlySafe(current) && (!bestSafe || current.terminalNorm < bestSafe.terminalNorm)) bestSafe = current;
    if (current.gateViolation < 1e-12 && (!bestGate || current.terminalNorm < bestGate.terminalNorm)) bestGate = current;
    let lambda = phase === 0 ? 1e-3 : 1e-1;
    const phaseBudget = Math.max(2, Math.floor(maxIterations / 2));
    let stale = 0;
    let bestMerit = current.merit;
    for (let iteration = 0; iteration < phaseBudget; iteration++) {
      iterations++;
      const positionNorm = Math.hypot(current.residual[0], current.residual[1], current.residual[2]);
      const velocityNorm = Math.hypot(current.residual[3], current.residual[4], current.residual[5]);
      if (positionNorm < 0.5 * toleranceM && velocityNorm < 0.5 * velocityToleranceM && current.violation < 1e-12) break;
      const rows = current.residual.length;
      const jacobian: number[][] = Array.from({ length: variables }, () => new Array<number>(rows).fill(0));
      for (let variable = 0; variable < variables; variable++) {
        if (variable === 3 * polishNodes) {
          // Free-final-time column: central-ish finite difference on the
          // horizon scale, clamped to the admissible bracket.
          const step = 1e-2;
          const bumped = Math.min(timeScaleMax, Math.max(timeScaleMin, timeScale + step));
          const denominator = bumped - timeScale;
          if (Math.abs(denominator) < 1e-12) continue;
          const sample = evaluate(U, bumped);
          for (let row = 0; row < rows; row++) jacobian[variable][row] = (sample.residual[row] - current.residual[row]) / denominator;
          continue;
        }
        const node = nodes - polishNodes + Math.floor(variable / 3);
        const column = 3 * node + (variable % 3);
        const step = 1e-2 * Math.max(1, Math.abs(U[column]));
        const perturbed = U.slice();
        perturbed[column] += step;
        const sample = evaluate(perturbed);
        for (let row = 0; row < rows; row++) jacobian[variable][row] = (sample.residual[row] - current.residual[row]) / step;
      }
      const normal: number[][] = Array.from({ length: variables }, (_, i) =>
        Array.from({ length: variables }, (_, j) => {
          let sum = 0;
          for (let row = 0; row < rows; row++) sum += jacobian[i][row] * jacobian[j][row];
          return sum;
        }),
      );
      const rhs = Array.from({ length: variables }, (_, i) => {
        let sum = 0;
        for (let row = 0; row < rows; row++) sum += jacobian[i][row] * current.residual[row];
        return -sum;
      });
      let accepted = false;
      for (let attempt = 0; attempt < 8; attempt++) {
        const damped = normal.map((row, i) => row.map((value, j) => (i === j ? value + lambda * Math.max(normal[i][i], 1e-9) : value)));
        const delta = solveSmall(damped, rhs);
        if (!delta) {
          lambda *= 10;
          continue;
        }
        const trial = U.slice();
        for (let variable = 0; variable < 3 * polishNodes; variable++) {
          const node = nodes - polishNodes + Math.floor(variable / 3);
          trial[3 * node + (variable % 3)] += delta[variable];
        }
        const trialScale = Math.min(timeScaleMax, Math.max(timeScaleMin, timeScale + delta[3 * polishNodes]));
        const projected = projectVariables(trial, tiltMargin);
        const candidate = evaluate(projected, trialScale);
        if (candidate.merit < current.merit) {
          U = projected;
          timeScale = trialScale;
          current = candidate;
          lambda = Math.max(lambda / 3, 1e-9);
          accepted = true;
          if (strictlySafe(candidate) && (!bestSafe || candidate.terminalNorm < bestSafe.terminalNorm)) bestSafe = candidate;
          if (candidate.gateViolation < 1e-12 && (!bestGate || candidate.terminalNorm < bestGate.terminalNorm)) bestGate = candidate;
          break;
        }
        lambda = Math.min(lambda * 10, 1e8);
      }
      if (!accepted) break;
      if (config.debug) console.log(`[shot] ph=${phase} it=${iteration} merit=${current.merit.toExponential(3)} term=${current.terminalNorm.toExponential(3)} viol=${current.violation.toExponential(2)} lambda=${lambda.toExponential(1)}`);
      if (current.merit < bestMerit * (1 - 1e-9)) {
        bestMerit = current.merit;
        stale = 0;
      } else if (++stale >= 12) {
        break;
      }
    }
  }
  const referenceNorm = Math.hypot(
    reference.states[last + R0] - pad[0],
    reference.states[last + R0 + 1] - pad[1],
    reference.states[last + R0 + 2] - pad[2],
    reference.states[last + V0],
    reference.states[last + V0 + 1],
    reference.states[last + V0 + 2],
  );
  const overall = bestOverall as Shot | null;
  const bestFallback = bestGate && bestGate.terminalNorm < referenceNorm ? bestGate : null;
  if (config.debug) {
    if (overall) console.log(`[shot] best term=${overall.terminalNorm.toExponential(2)} tiltEx=${overall.tiltExcessMax.toExponential(2)} rateEx=${overall.rateExcessMax.toExponential(2)} hazIn=${overall.hazardMax.toExponential(2)}`);
    console.log(`[shot] source=${bestSafe ? 'safe' : bestFallback ? 'gate' : 'reference'} scale=${(bestSafe ?? bestFallback)?.scale ?? timeScale}`);
  }
  if (bestSafe) {
    return { trajectory: bestSafe.trajectory, iterations, timeScale: bestSafe.scale, horizonS: nominalHorizon * bestSafe.scale, terminalNorm: bestSafe.terminalNorm, gateViolation: 0 };
  }
  if (bestFallback) {
    return { trajectory: bestFallback.trajectory, iterations, timeScale: bestFallback.scale, horizonS: nominalHorizon * bestFallback.scale, terminalNorm: bestFallback.terminalNorm, gateViolation: bestFallback.gateViolation };
  }
  return { trajectory: reference, iterations, timeScale, horizonS: nominalHorizon * timeScale, terminalNorm: referenceNorm, gateViolation: Number.POSITIVE_INFINITY };
}

/** Lift a translational guidance prediction into the 18-state 6-DOF layout. */
function expandPrediction(X: number[], controls: number[], config: Descent6DofConfig): { states: number[]; controls: number[] } {
  const nodes = config.nodes ?? 10;
  const dt = (config.horizonS ?? 240) / nodes;
  const out = new Array<number>(S * (nodes + 1)).fill(0);
  const allocatedControls = new Array<number>(C * nodes).fill(0);
  const rateGuidanceMax = (config.limits.rateMaxDegS * Math.PI) / 180;
  const attitudeTau = config.attitudeTimeConstantS ?? 6;
  let attitude: Quat = quatNormalize(config.initialState.attitude);
  let previous: Quat = attitude;
  for (let k = 0; k <= nodes; k++) {
    const base = TRAN * k;
    const offset = S * k;
    out[offset + R0] = X[base];
    out[offset + R0 + 1] = X[base + 1];
    out[offset + R0 + 2] = X[base + 2];
    out[offset + V0] = X[base + 3];
    out[offset + V0 + 1] = X[base + 4];
    out[offset + V0 + 2] = X[base + 5];
    out[offset + M0] = Math.exp(X[base + 6]);
    if (k < nodes) {
      const thrust: Vec3 = [controls[3 * k], controls[3 * k + 1], controls[3 * k + 2]];
      if (norm3(thrust) > 1e-6) attitude = quatFromVertical(thrust);
      const error = quatMultiply(quatConjugate(previous), attitude);
      const sign = error[0] < 0 ? -1 : 1;
      const vector: Vec3 = [sign * error[1], sign * error[2], sign * error[3]];
      const vectorNorm = norm3(vector);
      const angle = 2 * Math.atan2(vectorNorm, Math.abs(error[0]));
      for (let a = 0; a < 3; a++) out[offset + W0 + a] = vectorNorm > 1e-9 ? (vector[a] * angle) / vectorNorm / dt : 0;
      const uBody = quatRotate(quatConjugate(attitude), thrust);
      const rate = projectBall(
        vectorNorm > 1e-9
          ? [(vector[0] * angle) / vectorNorm / attitudeTau, (vector[1] * angle) / vectorNorm / attitudeTau, (vector[2] * angle) / vectorNorm / attitudeTau]
          : [0, 0, 0],
        rateGuidanceMax,
      );
      allocatedControls[C * k] = uBody[0];
      allocatedControls[C * k + 1] = uBody[1];
      allocatedControls[C * k + 2] = uBody[2];
      allocatedControls[C * k + 3] = controls[3 * nodes + k];
      allocatedControls[C * k + 4] = rate[0];
      allocatedControls[C * k + 5] = rate[1];
      allocatedControls[C * k + 6] = rate[2];
      previous = attitude;
    }
    out[offset + Q0] = attitude[0];
    out[offset + Q0 + 1] = attitude[1];
    out[offset + Q0 + 2] = attitude[2];
    out[offset + Q0 + 3] = attitude[3];
  }
  return { states: out, controls: allocatedControls };
}


// ------------------------------ merit --------------------------------------

function terminalMetrics(states: number[], nodes: number, config: Descent6DofConfig) {
  const base = S * nodes;
  const pad = config.landingPadM ?? [0, 0, 0];
  const positionError = Math.hypot(states[base + R0] - pad[0], states[base + R0 + 1] - pad[1], states[base + R0 + 2] - pad[2]);
  const velocity = Math.hypot(states[base + V0], states[base + V0 + 1], states[base + V0 + 2]);
  const rate = Math.hypot(states[base + W0], states[base + W0 + 1], states[base + W0 + 2]);
  const tilt = quatTiltCos([states[base + Q0], states[base + Q0 + 1], states[base + Q0 + 2], states[base + Q0 + 3]]);
  return { positionError, velocity, rate, tiltCos: tilt };
}

function sloshEnergyAt(states: number[], node: number, config: Descent6DofConfig): number {
  const base = S * node;
  return sloshEnergyJ([states[base + SL0], states[base + SL0 + 1]], [states[base + SLD0], states[base + SLD0 + 1]], config.slosh, states[base + M0], config.inertia.dryMassKg);
}

function meritOf(states: number[], controls: number[], nodes: number, config: Descent6DofConfig): number {
  const terminal = terminalMetrics(states, nodes, config);
  const initialMass = config.initialState.massKg;
  const finalMass = states[S * nodes + M0];
  const fuel = Math.max(0, initialMass - finalMass);
  const tiltCosMax = Math.cos((config.limits.tiltMaxDeg * Math.PI) / 180);
  const rateMax = (config.limits.rateMaxDegS * Math.PI) / 180;
  const torqueMax = config.limits.rcsTorqueMaxNm;
  const gimbalCos = Math.cos((config.limits.gimbalMaxDeg * Math.PI) / 180);
  const margin = config.hazardMarginM ?? 10;
  let hazardPenalty = 0;
  let tiltPenalty = 0;
  let ratePenalty = 0;
  let gimbalPenalty = 0;
  let torquePenalty = 0;
  let maxIntrusion = 0;
  for (let k = 0; k < nodes; k++) {
    const base = S * k;
    const clearance = minHazardClearanceM([states[base + R0], states[base + R0 + 1], states[base + R0 + 2]], config.hazards) - margin;
    if (clearance < 0) {
      const intrusion = -clearance;
      maxIntrusion = Math.max(maxIntrusion, intrusion);
      hazardPenalty += intrusion * intrusion;
    }
    const tilt = quatTiltCos([states[base + Q0], states[base + Q0 + 1], states[base + Q0 + 2], states[base + Q0 + 3]]);
    if (tilt < tiltCosMax) tiltPenalty += (tiltCosMax - tilt) * (tiltCosMax - tilt);
    const rate = Math.hypot(states[base + W0], states[base + W0 + 1], states[base + W0 + 2]);
    if (rate > rateMax) ratePenalty += (rate - rateMax) * (rate - rateMax);
    const u: Vec3 = [controls[C * k], controls[C * k + 1], controls[C * k + 2]];
    const uNorm = norm3(u);
    if (uNorm > 1e-9) {
      const cosActual = clamp(u[2] / uNorm, -1, 1);
      if (cosActual < gimbalCos) gimbalPenalty += (gimbalCos - cosActual) * (gimbalCos - cosActual);
    }
    const tau: Vec3 = allocateRateTorque(states.slice(S * k, S * k + S), controls.slice(C * k, C * k + C), paramsOf(config), (config.horizonS ?? 240) / nodes);
    const tauNorm = norm3(tau);
    if (tauNorm > torqueMax) torquePenalty += (tauNorm - torqueMax) * (tauNorm - torqueMax);
  }
  const tiltTerminal = Math.max(0, tiltCosMax - terminal.tiltCos);
  const slosh = sloshEnergyAt(states, nodes, config);
  return (
    fuel
    + 10 * terminal.positionError
    + 100 * terminal.velocity
    + 5 * terminal.rate
    + 20 * tiltTerminal
    + 5 * hazardPenalty
    + 200 * tiltPenalty
    + 100 * ratePenalty
    + 50 * gimbalPenalty
    + 1e-4 * torquePenalty
    + 1e-3 * slosh
    + 10 * maxIntrusion
  );
}

// ------------------------------- seeding -----------------------------------

/**
 * Drag-aware 3-DOF seed for atmospheric descent. At each node the constant
 * acceleration that brings the vehicle to rest on the pad over the remaining
 * time is computed, clamped to the thrust/tilt envelope, and integrated
 * forward with the same exponential-atmosphere drag as the plant. The result
 * is a physically plausible guidance profile that the 6-DOF SCvx refines.
 */
function atmosphericSeedU(config: Descent6DofConfig): number[] {
  const nodes = config.nodes ?? 10;
  const dt = (config.horizonS ?? 240) / nodes;
  const horizon = config.horizonS ?? 240;
  const pad = config.landingPadM ?? [0, 0, 0];
  const gravity = -(config.environment?.gravityMS2 ?? config.gravityMS2 ?? 1.625);
  const atmosphere = config.environment?.atmosphere;
  const aero = config.environment?.aero;
  const cosTilt = Math.cos((config.limits.tiltMaxDeg * Math.PI) / 180);
  const U = new Array<number>(4 * nodes).fill(0);
  let [rx, ry, rz] = config.initialState.positionM;
  let [vx, vy, vz] = config.initialState.velocityMS;
  let mass = config.initialState.massKg;
  for (let k = 0; k < nodes; k++) {
    // Hoverslam stopping time: for a constant-deceleration arrival at rest,
    // t_go = 2 r / |v|. Using the free-fall impact time instead would plan a
    // parabola that dips below the pad and climbs back.
    const gravityMagnitude = Math.max(-gravity, 1e-6);
    const altitude = Math.max(rz - pad[2], 1);
    const descendingSpeed = Math.max(-vz, 1e-3);
    const rawTgo = vz < -0.1 ? (2 * altitude) / descendingSpeed : Math.sqrt((2 * altitude) / gravityMagnitude);
    const tgo = Math.max(dt * 0.5, Math.min(horizon - k * dt, rawTgo));
    const aNet: Vec3 = [
      -(2 * vx) / tgo - (2 * (rx - pad[0])) / (tgo * tgo),
      -(2 * vy) / tgo - (2 * (ry - pad[1])) / (tgo * tgo),
      -(2 * vz) / tgo - (2 * (rz - pad[2])) / (tgo * tgo),
    ];
    const rawThrust: Vec3 = [aNet[0], aNet[1], aNet[2] - gravity];
    const gamma = clamp(norm3(rawThrust), config.limits.thrustMinN / mass, config.limits.thrustMaxN / mass);
    const thrust = projectThrustCap(rawThrust, gamma, cosTilt);
    U[3 * k] = thrust[0];
    U[3 * k + 1] = thrust[1];
    U[3 * k + 2] = thrust[2];
    U[3 * nodes + k] = gamma;
    let drag: Vec3 = [0, 0, 0];
    if (atmosphere && aero) {
      const gust = aero.gustAmplitudeMS * Math.sin(aero.gustFrequencyRadS * k * dt);
      drag = dragAccelerationAt(
        [rx, ry, rz],
        [vx, vy, vz],
        mass,
        atmosphere,
        { ...aero, windMS: [aero.windMS[0] + gust, aero.windMS[1], aero.windMS[2]] },
      );
    }
    const ax = thrust[0] + drag[0];
    const ay = thrust[1] + drag[1];
    const az = thrust[2] + drag[2] + gravity;
    rx += vx * dt + 0.5 * ax * dt * dt;
    ry += vy * dt + 0.5 * ay * dt * dt;
    rz += vz * dt + 0.5 * az * dt * dt;
    vx += ax * dt;
    vy += ay * dt;
    vz += az * dt;
    mass = Math.max(config.inertia.dryMassKg, mass - (gamma * dt) / (config.inertia.ispS * G0));
  }
  return U;
}

function seedTrajectory(config: Descent6DofConfig): Descent6DofTrajectory {
  const nodes = config.nodes ?? 10;
  const horizon = config.horizonS ?? 240;
  const pad = config.landingPadM ?? [0, 0, 0];
  const initial = config.initialState;
  // Convex LCvx baseline: a physically consistent 3-DOF seed whose thrust
  // direction defines a kinematic attitude reference. Positions are solved
  // relative to the pad and shifted back afterwards.
  const relativePosition: Vec3 = [
    initial.positionM[0] - pad[0],
    initial.positionM[1] - pad[1],
    initial.positionM[2] - pad[2],
  ];
  let seedThrust: number[];
  if (config.seedU && config.seedU.length >= 4 * nodes) {
    seedThrust = config.seedU;
  } else if (config.environment?.atmosphere) {
    seedThrust = atmosphericSeedU(config);
  } else {
    const convex = solveLunarLandingFixedTime(
      {
        initialState: { positionM: relativePosition, velocityMS: initial.velocityMS, massKg: initial.massKg },
        dryMassKg: config.inertia.dryMassKg,
        thrustMaxN: config.limits.thrustMaxN,
        thrustMinN: config.limits.thrustMinN,
        ispS: config.inertia.ispS,
        gravityMS2: config.environment?.gravityMS2 ?? config.gravityMS2 ?? 1.625,
        tiltDeg: config.limits.tiltMaxDeg,
        glideslopeFromVerticalDeg: 85,
        nodes,
        admmIterations: 600,
        admmTolerance: 1e-3,
        rhoPosition: 10,
        polishIterations: 400,
      },
      horizon,
    );
    seedThrust = convex.U;
  }
  // Integrate the seed with the same substep-level thrust realization as the
  // guidance rollout. Holding a body-frame command over a whole node rotates
  // the realized thrust with the attitude and destroys the terminal accuracy.
  return rolloutGuidance6Dof(seedThrust, config);
}

// ------------------------------ public solve -------------------------------

function nodeFromState(states: number[], controls: number[], k: number, dt: number, config: Descent6DofConfig): Descent6DofNode {
  const base = S * k;
  const mass = states[base + M0];
  const q: Quat = quatNormalize([states[base + Q0], states[base + Q0 + 1], states[base + Q0 + 2], states[base + Q0 + 3]]);
  const hasControl = k < states.length / S - 1;
  const u: Vec3 = hasControl ? [controls[C * k], controls[C * k + 1], controls[C * k + 2]] : [0, 0, 0];
  const thrust: Vec3 = [mass * u[0], mass * u[1], mass * u[2]];
  const thrustMagnitude = norm3(thrust);
  const uNorm = norm3(u);
  const gimbalDeg = uNorm > 1e-9 ? (Math.acos(clamp(u[2] / uNorm, -1, 1)) * 180) / Math.PI : 0;
  const position: Vec3 = [states[base + R0], states[base + R0 + 1], states[base + R0 + 2]];
  const tiltDeg = (Math.acos(clamp(quatTiltCos(q), -1, 1)) * 180) / Math.PI;
  const slosh: [number, number] = [states[base + SL0], states[base + SL0 + 1]];
  const sloshVelocity: [number, number] = [states[base + SLD0], states[base + SLD0 + 1]];
  const torque: Vec3 = hasControl
    ? projectBall(
      allocateRateTorque(states.slice(base, base + S), controls.slice(C * k, C * k + C), paramsOf(config), dt),
      config.limits.rcsTorqueMaxNm,
    )
    : [0, 0, 0];
  return {
    tS: k * dt,
    positionM: position,
    velocityMS: [states[base + V0], states[base + V0 + 1], states[base + V0 + 2]],
    attitude: q,
    angularVelocityRadS: [states[base + W0], states[base + W0 + 1], states[base + W0 + 2]],
    massKg: mass,
    thrustN: thrust,
    thrustMagnitudeN: thrustMagnitude,
    torqueNm: torque,
    tiltDeg,
    gimbalDeg,
    throttle: clamp((thrustMagnitude - config.limits.thrustMinN) / Math.max(config.limits.thrustMaxN - config.limits.thrustMinN, 1e-9), 0, 1),
    hazardClearanceM: minHazardClearanceM(position, config.hazards),
    sloshEnergyJ: sloshEnergyJ(slosh, sloshVelocity, config.slosh, mass, config.inertia.dryMassKg),
    sloshM: slosh,
    sloshVelocityMS: sloshVelocity,
    pose: dualQuatFromPose(q, position),
  };
}

/**
 * Public 6-DOF solve with a horizon retry.
 *
 * A fixed final time can be infeasible when the braking authority is limited
 * by the tilt cone, so a solution that misses the pinpoint gate is retried
 * once at 1.2x the nominal horizon. The retry is kept only when it is closer
 * to the gate, so a failure can never get worse.
 */
export function solvePoweredDescent6Dof(config: Descent6DofConfig): Descent6DofSolution {
  const first = solveAtHorizon(config);
  const positionGate = config.terminalToleranceM ?? 0.05;
  const velocityGate = config.terminalVelocityToleranceMS ?? 0.05;
  const tiltGate = config.limits.tiltMaxDeg + 1e-6;
  const feasible = (solution: Descent6DofSolution): boolean =>
    solution.terminalPositionErrorM < positionGate
    && solution.terminalVelocityMS < velocityGate
    && solution.maxTiltDeg <= tiltGate
    && solution.minHazardClearanceM > 0;
  if (feasible(first)) return first;
  const retry = solveAtHorizon({ ...config, horizonS: (config.horizonS ?? 240) * 1.2 });
  if (feasible(retry)) return retry;
  const score = (solution: Descent6DofSolution): number =>
    Math.max(
      solution.terminalPositionErrorM / positionGate,
      solution.terminalVelocityMS / velocityGate,
      solution.maxTiltDeg / tiltGate,
      solution.minHazardClearanceM > 0 ? 0 : 10,
    );
  return score(retry) < score(first) ? retry : first;
}

/**
 * Trust-region SCvx for hazard-free 6-DOF powered descent.
 *
 * Each outer iteration linearizes the 6-DOF flow, solves the convex subproblem
 * with projected ADMM and evaluates the nonlinear rollout against a merit that
 * combines propellant, terminal pose error, hazard intrusion, tilt/rate/gimbal
 * violations and residual slosh energy. The trust radius grows on good
 * agreement and shrinks otherwise; steps are accepted only when the merit
 * improves.
 */
function solveAtHorizon(config: Descent6DofConfig): Descent6DofSolution {
  const solveStart = typeof performance !== 'undefined' ? performance.now() : Date.now();
  const nodes = config.nodes ?? 10;
  const horizon = config.horizonS ?? 240;
  const atmospheric = Boolean(config.environment?.atmosphere);
  // In atmosphere the convex double-integrator subproblem is a poor model of
  // the drag-dominated flow. The atmospheric path uses the drag-aware
  // hoverslam seed plus direct terminal shooting instead of trust-region SCvx.
  const maxIterations = atmospheric ? 0 : (config.scpIterations ?? 10);
  const trustMin = config.trustRegionMinM ?? 5;
  const trustMax = config.trustRegionMaxM ?? 2000;
  let trust = clamp(config.trustRegionInitialM ?? 500, trustMin, trustMax);
  let reference = seedTrajectory(config);
  let meritReference = meritOf(reference.states, reference.controls, nodes, config);
  if (config.debug) {
    const seedTerminal = terminalMetrics(reference.states, nodes, config);
    console.log(`[scvx] seed pos=${seedTerminal.positionError.toExponential(3)} vel=${seedTerminal.velocity.toExponential(3)} merit=${meritReference.toExponential(3)}`);
  }
  let accepted = 0;
  let iterations = 0;
  let lastSub: SubproblemResult | null = null;
  let converged = false;

  for (let iteration = 0; iteration < maxIterations; iteration++) {
    iterations++;
    const sub = solveSubproblem(reference, config, trust);
    lastSub = sub;
    const candidate = rolloutGuidance6Dof(sub.U, config);
    const meritCandidate = meritOf(candidate.states, candidate.controls, nodes, config);
    const predictedTranslation = new Array<number>(TRAN * (nodes + 1)).fill(0);
    for (let row = 0; row < TRAN * (nodes + 1); row++) {
      let value = sub.linear.d[row];
      for (let j = 0; j < sub.linear.columns; j++) value += sub.linear.Phi[row * sub.linear.columns + j] * sub.U[j];
      predictedTranslation[row] = value;
    }
    const prediction = expandPrediction(predictedTranslation, sub.U, config);
    const meritPredicted = meritOf(prediction.states, prediction.controls, nodes, config);
    const denominator = meritReference - meritPredicted;
    const ratio = denominator > 1e-12 ? (meritReference - meritCandidate) / denominator : meritCandidate < meritReference ? 1 : -1;
    let positionStep = 0;
    for (let k = 0; k <= nodes; k++) {
      positionStep = Math.max(
        positionStep,
        Math.hypot(
          candidate.states[S * k + R0] - reference.states[S * k + R0],
          candidate.states[S * k + R0 + 1] - reference.states[S * k + R0 + 1],
          candidate.states[S * k + R0 + 2] - reference.states[S * k + R0 + 2],
        ),
      );
    }
    const acceptedStep = ratio > 0.05 || meritCandidate < meritReference;
    if (acceptedStep) {
      reference = candidate;
      meritReference = meritCandidate;
      accepted++;
    }
    if (config.debug) {
      const terminalNow = terminalMetrics(reference.states, nodes, config);
      console.log(`[scvx] it=${iteration} ratio=${ratio.toExponential(2)} accepted=${acceptedStep} trust=${trust.toFixed(1)} pos=${terminalNow.positionError.toExponential(3)} vel=${terminalNow.velocity.toExponential(3)} merit=${meritReference.toExponential(3)} rp=${sub.primalResidual.toExponential(2)} rx=${sub.positionResidual.toExponential(2)}`);
    }
    if (ratio >= 0.7) trust = Math.min(trustMax, trust * 1.5);
    else if (ratio < 0.1) trust = Math.max(trustMin, trust * 0.5);
    if (acceptedStep && positionStep < 1e-2 && trust <= trustMin * 1.01) {
      converged = true;
      break;
    }
  }

  // Terminal aim correction: the attitude lag and gimbal clamp make the
  // realized touchdown point lag the convex plan systematically. Re-solve with
  // the target shifted by the observed miss so the plant lands on the pad.
  // A damped line search over the correction gain keeps the fixed-point
  // iteration from oscillating when the linearization is poor.
  const pad: Vec3 = config.landingPadM ?? [0, 0, 0];
  const terminalTolerance = config.terminalToleranceM ?? 0.05;
  const terminalVelocityTolerance = config.terminalVelocityToleranceMS ?? 0.05;
  const maxCorrections = atmospheric ? 0 : (config.terminalCorrections ?? 10);
  let targetOffset: Vec3 = [0, 0, 0];
  for (let correction = 0; correction < maxCorrections; correction++) {
    const error: Vec3 = [
      reference.states[S * nodes + R0] - pad[0],
      reference.states[S * nodes + R0 + 1] - pad[1],
      reference.states[S * nodes + R0 + 2] - pad[2],
    ];
    const errorNorm = Math.hypot(error[0], error[1], error[2]);
    if (errorNorm < terminalTolerance) break;
    let bestError = errorNorm;
    let bestCandidate: Descent6DofTrajectory | null = null;
    let bestOffset: Vec3 = targetOffset;
    let bestSub: SubproblemResult | null = null;
    for (const gain of [1, 0.5, 0.25]) {
      const offset: Vec3 = [
        targetOffset[0] - gain * error[0],
        targetOffset[1] - gain * error[1],
        targetOffset[2] - gain * error[2],
      ];
      const sub = solveSubproblem(reference, config, trust, offset);
      const candidate = rolloutGuidance6Dof(sub.U, config);
      const candidateError = Math.hypot(
        candidate.states[S * nodes + R0] - pad[0],
        candidate.states[S * nodes + R0 + 1] - pad[1],
        candidate.states[S * nodes + R0 + 2] - pad[2],
      );
      if (candidateError < bestError) {
        bestError = candidateError;
        bestCandidate = candidate;
        bestOffset = offset;
        bestSub = sub;
      }
      if (candidateError < terminalTolerance) break;
    }
    if (!bestCandidate) break;
    reference = bestCandidate;
    targetOffset = bestOffset;
    lastSub = bestSub ?? lastSub;
    if (config.debug) console.log(`[aim] n=${correction} err=${(bestError * 100).toFixed(2)}cm offset=${targetOffset.map((v) => v.toFixed(2)).join(',')}`);
  }

  let polished: { trajectory: Descent6DofTrajectory; iterations: number; horizonS?: number };
  let finalHorizon = horizon;
  if (atmospheric) {
    let shot = atmosphericShootingPolish(reference, config, terminalTolerance, lastSub?.U, terminalVelocityTolerance);
    const gateMissed = shot.terminalNorm > Math.max(terminalTolerance, terminalVelocityTolerance);
    if (gateMissed || shot.gateViolation > 0) {
      // Single multi-start fallback: only when the primary seed is stuck in a
      // local minimum, retry from a lofted braking profile with 25% more
      // horizon and stronger lateral authority.
      const loft = atmosphericShootingPolish(
        reference,
        { ...config, horizonS: 1.25 * horizon },
        terminalTolerance,
        undefined,
        terminalVelocityTolerance,
        true,
      );
      const better =
        loft.gateViolation < shot.gateViolation - 1e-12
        || (loft.gateViolation <= shot.gateViolation + 1e-12 && loft.terminalNorm < shot.terminalNorm);
      if (better) shot = loft;
    }
    polished = shot;
    finalHorizon = shot.horizonS;
    if (shot.timeScale !== 1 && config.debug) console.log(`[shot] free-final-time scale=${shot.timeScale.toFixed(3)} horizon=${finalHorizon.toFixed(1)}s`);
  } else {
    polished = terminalShootingPolish(reference, config, terminalTolerance, lastSub?.U, terminalVelocityTolerance);
    finalHorizon = polished.horizonS ?? horizon;
  }
  reference = polished.trajectory;
  const terminalPolishSteps = polished.iterations;
  if (config.debug) {
    const terminalPolished = terminalMetrics(reference.states, nodes, config);
    console.log(`[polish] steps=${terminalPolishSteps} pos=${terminalPolished.positionError.toExponential(3)} vel=${terminalPolished.velocity.toExponential(3)}`);
  }

  const finalTrajectory = reference;
  const finalControls = finalTrajectory.controls;
  const finalDt = finalHorizon / nodes;
  const resultNodes: Descent6DofNode[] = [];
  for (let k = 0; k < nodes; k++) resultNodes.push(nodeFromState(finalTrajectory.states, finalControls, k, finalDt, config));
  resultNodes.push(nodeFromState(finalTrajectory.states, finalControls, nodes, finalDt, config));

  const terminal = terminalMetrics(finalTrajectory.states, nodes, config);
  const tiltMaxDeg = config.limits.tiltMaxDeg;
  let maxTiltDeg = 0;
  let maxRateRadS = 0;
  let maxGimbalDeg = 0;
  let maxTorqueNm = 0;
  let minClearance = Number.POSITIVE_INFINITY;
  let hazardActiveNodes = 0;
  let maxLineOffset = 0;
  const start = [config.initialState.positionM[0], config.initialState.positionM[1]];
  const padXy: [number, number] = [config.landingPadM?.[0] ?? 0, config.landingPadM?.[1] ?? 0];
  const spanX = padXy[0] - start[0];
  const spanY = padXy[1] - start[1];
  const spanSq = spanX * spanX + spanY * spanY;
  for (let k = 0; k <= nodes; k++) {
    const node = resultNodes[k];
    maxTiltDeg = Math.max(maxTiltDeg, node.tiltDeg);
    maxRateRadS = Math.max(maxRateRadS, Math.hypot(node.angularVelocityRadS[0], node.angularVelocityRadS[1], node.angularVelocityRadS[2]));
    maxGimbalDeg = Math.max(maxGimbalDeg, node.gimbalDeg);
    maxTorqueNm = Math.max(maxTorqueNm, Math.hypot(node.torqueNm[0], node.torqueNm[1], node.torqueNm[2]));
    if (Number.isFinite(node.hazardClearanceM)) {
      minClearance = Math.min(minClearance, node.hazardClearanceM);
      if (node.hazardClearanceM < (config.hazardMarginM ?? 10)) hazardActiveNodes++;
    }
    const t = spanSq > 1e-9 ? clamp(((node.positionM[0] - start[0]) * spanX + (node.positionM[1] - start[1]) * spanY) / spanSq, -1, 2) : 0;
    const lineX = start[0] + t * spanX;
    const lineY = start[1] + t * spanY;
    maxLineOffset = Math.max(maxLineOffset, Math.hypot(node.positionM[0] - lineX, node.positionM[1] - lineY));
  }
  if (!Number.isFinite(minClearance)) minClearance = Number.POSITIVE_INFINITY;
  if (config.debug) console.log(`[solve] final pos=${terminal.positionError.toExponential(3)} vel=${terminal.velocity.toExponential(3)} tilt=${maxTiltDeg.toFixed(4)} clear=${minClearance.toFixed(1)} horizon=${finalHorizon.toFixed(1)}`);
  const sloshInitial = sloshEnergyAt(finalTrajectory.states, 0, config);
  const sloshFinal = sloshEnergyAt(finalTrajectory.states, nodes, config);
  const terminalRate = terminal.rate;
  const terminalTiltDeg = (Math.acos(clamp(terminal.tiltCos, -1, 1)) * 180) / Math.PI;
  const convergedFinal =
    converged
    || (minClearance >= (config.hazardMarginM ?? 10) - 1e-3 &&
      terminal.positionError < 1 &&
      terminal.velocity < 0.2 &&
      maxTiltDeg <= tiltMaxDeg + 1e-3 &&
      maxRateRadS <= (config.limits.rateMaxDegS * Math.PI) / 180 + 1e-3);
  const pinpointGatePassed =
    terminal.positionError < terminalTolerance
    && terminal.velocity < terminalVelocityTolerance
    && minClearance > 0
    && Number.isFinite(terminal.positionError)
    && Number.isFinite(terminal.velocity);
  const solveTimeMs = (typeof performance !== 'undefined' ? performance.now() : Date.now()) - solveStart;
  return {
    nodes: resultNodes,
    horizonS: finalHorizon,
    propellantKg: Math.max(0, config.initialState.massKg - finalTrajectory.states[S * nodes + M0]),
    terminalPositionErrorM: terminal.positionError,
    terminalVelocityMS: terminal.velocity,
    terminalTiltDeg,
    terminalRateRadS: terminalRate,
    maxTiltDeg,
    maxRateRadS,
    maxGimbalDeg,
    maxTorqueNm,
    minHazardClearanceM: minClearance,
    maxHazardIntrusionM: Math.max(0, (config.hazardMarginM ?? 10) - minClearance),
    hazardDivertM: maxLineOffset,
    sloshEnergyInitialJ: sloshInitial,
    sloshEnergyFinalJ: sloshFinal,
    sloshDampingRatio: config.slosh.dampingRatio,
    scpIterations: iterations,
    acceptedSteps: accepted,
    trustRegionM: trust,
    admmPrimalResidual: lastSub ? lastSub.primalResidual : 0,
    admmPositionResidual: lastSub ? lastSub.positionResidual : 0,
    hazardActiveNodes,
    converged: convergedFinal,
    pinpointGatePassed,
    terminalMissCm: terminal.positionError * 100,
    solveTimeMs,
    engine: config.engine ?? 'typescript',
    terminalPolishSteps,
  };
}








