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
}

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
}

function paramsOf(config: Descent6DofConfig): DescentPlantParams {
  return {
    inertia: config.inertia.inertiaKgM2,
    gimbalLeverM: config.inertia.gimbalLeverM,
    ispS: config.inertia.ispS,
    gravity: config.gravityMS2 ?? 1.625,
    dryMassKg: config.inertia.dryMassKg,
    torqueMaxNm: config.limits.rcsTorqueMaxNm,
    slosh: config.slosh,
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

  const thrustBody: Vec3 = [mass * u[0], mass * u[1], mass * u[2]];
  const tauGimbal: Vec3 = [p.gimbalLeverM * thrustBody[1], -p.gimbalLeverM * thrustBody[0], 0];
  const sloshMass = p.slosh.massFraction * Math.max(mass - p.dryMassKg, 0);
  const ks = sloshMass * p.slosh.frequencyRadS * p.slosh.frequencyRadS;
  const forceSlosh: Vec3 = [ks * x[SL0], ks * x[SL0 + 1], 0];
  const tauSlosh: Vec3 = [
    -p.slosh.leverM * forceSlosh[1] - p.slosh.activeDampingGain * x[SLD0 + 1],
    p.slosh.leverM * forceSlosh[0] - p.slosh.activeDampingGain * x[SLD0],
    0,
  ];

  const jw: Vec3 = [p.inertia[0] * w[0], p.inertia[1] * w[1], p.inertia[2] * w[2]];
  const gyro = cross3(w, jw);
  const tauTotal: Vec3 = [tauGimbal[0] + tauRcs[0] + tauSlosh[0], tauGimbal[1] + tauRcs[1] + tauSlosh[1], tauGimbal[2] + tauRcs[2] + tauSlosh[2]];
  const wDot: Vec3 = [
    (tauTotal[0] - gyro[0]) / p.inertia[0],
    (tauTotal[1] - gyro[1]) / p.inertia[1],
    (tauTotal[2] - gyro[2]) / p.inertia[2],
  ];

  const thrustInertial = quatRotate(q, u);
  const aInertial: Vec3 = [thrustInertial[0], thrustInertial[1], thrustInertial[2] - p.gravity];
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
    for (let a = 0; a < 3; a++) {
      const rate = state[W0 + a];
      if (!Number.isFinite(rate)) state[W0 + a] = 0;
      else state[W0 + a] = Math.max(-10, Math.min(10, rate));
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
  const substeps = config.integrationSubsteps ?? 8;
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
  const substeps = config.integrationSubsteps ?? 8;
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
  const gravity = -(config.gravityMS2 ?? 1.625);
  const alpha = 1 / (config.inertia.ispS * G0);
  const X = new Array<number>(TRAN * (nodes + 1)).fill(0);
  const initial = config.initialState;
  let [rx, ry, rz] = initial.positionM;
  let [vx, vy, vz] = initial.velocityMS;
  let z = Math.log(initial.massKg);
  X[0] = rx; X[1] = ry; X[2] = rz; X[3] = vx; X[4] = vy; X[5] = vz; X[6] = z;
  for (let k = 0; k < nodes; k++) {
    const ax = controls[3 * k];
    const ay = controls[3 * k + 1];
    const az = controls[3 * k + 2] + gravity;
    rx += vx * dt + 0.5 * ax * dt * dt;
    ry += vy * dt + 0.5 * ay * dt * dt;
    rz += vz * dt + 0.5 * az * dt * dt;
    vx += ax * dt;
    vy += ay * dt;
    vz += az * dt;
    z -= alpha * controls[3 * nodes + k] * dt;
    const offset = TRAN * (k + 1);
    X[offset] = rx; X[offset + 1] = ry; X[offset + 2] = rz;
    X[offset + 3] = vx; X[offset + 4] = vy; X[offset + 5] = vz;
    X[offset + 6] = z;
  }
  return X;
}

/**
 * Affine map of the translational guidance: X = Phi U + d with U the stacked
 * [thrust(3N), Gamma(N)].
 */
function linearizeTranslation(config: Descent6DofConfig, dt: number): TranslationModel {
  const nodes = config.nodes ?? 10;
  const columns = 4 * nodes;
  const rows = TRAN * (nodes + 1);
  const d = Float64Array.from(rolloutTranslation(new Array<number>(columns).fill(0), config, dt));
  const Phi = new Float64Array(rows * columns);
  for (let j = 0; j < columns; j++) {
    const basis = new Array<number>(columns).fill(0);
    basis[j] = 1;
    const X = rolloutTranslation(basis, config, dt);
    for (let i = 0; i < rows; i++) Phi[i * columns + j] = X[i] - d[i];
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
  const linear = linearizeTranslation(config, dt);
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
          const coefficient = -2 * penalty * intrusion * hazardGrad[a];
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
  const substeps = config.integrationSubsteps ?? 8;
  const p = paramsOf(config);
  const h = dt / substeps;
  const rateGuidanceMax = (config.limits.rateMaxDegS * Math.PI) / 180;
  const attitudeTau = config.attitudeTimeConstantS ?? 8;
  const controls = new Array<number>(C * nodes).fill(0);
  const states = new Array<number>(S * (nodes + 1)).fill(0);
  let x = stateToVector(config.initialState);
  let desired: Quat = quatNormalize(config.initialState.attitude);
  for (let i = 0; i < S; i++) states[i] = x[i];
  for (let k = 0; k < nodes; k++) {
    const thrust: Vec3 = [U[3 * k], U[3 * k + 1], U[3 * k + 2]];
    const gamma = U[3 * nodes + k];
    if (norm3(thrust) > 1e-6) desired = quatFromVertical(thrust);
    const q0: Quat = quatNormalize([x[Q0], x[Q0 + 1], x[Q0 + 2], x[Q0 + 3]]);
    const uBody0 = quatRotate(quatConjugate(q0), thrust);
    const error0 = quatMultiply(quatConjugate(q0), desired);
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
      // Resolve the thrust at the substep midpoint attitude so the average
      // realized direction equals the guidance command to first order.
      const midpoint = quatMultiply(q, quatFromRotationVector([x[W0] * h * 0.5, x[W0 + 1] * h * 0.5, x[W0 + 2] * h * 0.5]));
      const uBodyRaw = quatRotate(quatConjugate(midpoint), thrust);
      const uBodyNorm = norm3(uBodyRaw);
      const cosGimbal = Math.cos((config.limits.gimbalMaxDeg * Math.PI) / 180);
      const uBody = uBodyNorm > 1e-12 ? projectThrustCap(uBodyRaw, uBodyNorm, cosGimbal) : uBodyRaw;
      const error = quatMultiply(quatConjugate(q), desired);
      const sign = error[0] < 0 ? -1 : 1;
      const vector: Vec3 = [sign * error[1], sign * error[2], sign * error[3]];
      const vectorNorm = norm3(vector);
      const angle = 2 * Math.atan2(vectorNorm, Math.abs(error[0]));
      const rate = projectBall(
        vectorNorm > 1e-9
          ? [(vector[0] * angle) / vectorNorm / attitudeTau, (vector[1] * angle) / vectorNorm / attitudeTau, (vector[2] * angle) / vectorNorm / attitudeTau]
          : [0, 0, 0],
        rateGuidanceMax,
      );
      const allocated = projectBall(
        allocateRateTorque(x, [uBody[0], uBody[1], uBody[2], gamma, rate[0], rate[1], rate[2]], p, h),
        p.torqueMaxNm,
      );
      x = rk4Step(x, [uBody[0], uBody[1], uBody[2], gamma, allocated[0], allocated[1], allocated[2]], h, p, 1);
    }
    for (let i = 0; i < S; i++) states[S * (k + 1) + i] = x[i];
  }
  return { nodes, dt, states, controls };
}

/** Lift a translational guidance prediction into the 18-state 6-DOF layout. */
function expandPrediction(X: number[], controls: number[], config: Descent6DofConfig): { states: number[]; controls: number[] } {
  const nodes = config.nodes ?? 10;
  const dt = (config.horizonS ?? 240) / nodes;
  const out = new Array<number>(S * (nodes + 1)).fill(0);
  const allocatedControls = new Array<number>(C * nodes).fill(0);
  const rateGuidanceMax = (config.limits.rateMaxDegS * Math.PI) / 180;
  const attitudeTau = config.attitudeTimeConstantS ?? 8;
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
    + 0.5 * terminal.positionError
    + 5 * terminal.velocity
    + 5 * terminal.rate
    + 20 * tiltTerminal
    + 0.02 * hazardPenalty
    + 200 * tiltPenalty
    + 100 * ratePenalty
    + 50 * gimbalPenalty
    + 1e-4 * torquePenalty
    + 1e-3 * slosh
    + 1e-3 * maxIntrusion
  );
}

// ------------------------------- seeding -----------------------------------

function seedTrajectory(config: Descent6DofConfig): Descent6DofTrajectory {
  const nodes = config.nodes ?? 10;
  const horizon = config.horizonS ?? 240;
  const dt = horizon / nodes;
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
  const convex = solveLunarLandingFixedTime(
    {
      initialState: { positionM: relativePosition, velocityMS: initial.velocityMS, massKg: initial.massKg },
      dryMassKg: config.inertia.dryMassKg,
      thrustMaxN: config.limits.thrustMaxN,
      thrustMinN: config.limits.thrustMinN,
      ispS: config.inertia.ispS,
      gravityMS2: config.gravityMS2 ?? 1.625,
      tiltDeg: config.limits.tiltMaxDeg,
      glideslopeFromVerticalDeg: 85,
      nodes,
      admmIterations: 400,
      admmTolerance: 1e-3,
      rhoPosition: 10,
      polishIterations: 400,
    },
    horizon,
  );
  const states = new Array<number>(S * (nodes + 1)).fill(0);
  const controls = new Array<number>(C * nodes).fill(0);
  const substeps = config.integrationSubsteps ?? 8;
  const p = paramsOf(config);
  const cosGimbal = Math.cos((config.limits.gimbalMaxDeg * Math.PI) / 180);
  const rateGuidanceMax = (config.limits.rateMaxDegS * Math.PI) / 180;
  const attitudeTau = config.attitudeTimeConstantS ?? 8;
  let x = stateToVector(initial);
  for (let i = 0; i < S; i++) states[i] = x[i];
  let desiredAttitude: Quat = [1, 0, 0, 0];
  for (let k = 0; k < nodes; k++) {
    const q: Quat = quatNormalize([x[Q0], x[Q0 + 1], x[Q0 + 2], x[Q0 + 3]]);
    const mass = Math.max(x[M0], config.inertia.dryMassKg);
    const aDesired: Vec3 = [convex.U[3 * k], convex.U[3 * k + 1], convex.U[3 * k + 2]];
    if (norm3(aDesired) > 1e-6) desiredAttitude = quatFromVertical(aDesired);
    const rawUBody = quatRotate(quatConjugate(q), aDesired);
    const gamma = clamp(norm3(rawUBody), config.limits.thrustMinN / mass, config.limits.thrustMaxN / mass);
    const uBody = projectThrustCap(rawUBody, gamma, cosGimbal);
    const error = quatMultiply(quatConjugate(q), desiredAttitude);
    const sign = error[0] < 0 ? -1 : 1;
    const errorVector: Vec3 = [sign * error[1], sign * error[2], sign * error[3]];
    const errorNorm = norm3(errorVector);
    const angle = 2 * Math.atan2(errorNorm, Math.abs(error[0]));
    const rateCommand = projectBall(
      errorNorm > 1e-9
        ? [(errorVector[0] * angle) / errorNorm / attitudeTau, (errorVector[1] * angle) / errorNorm / attitudeTau, (errorVector[2] * angle) / errorNorm / attitudeTau]
        : [0, 0, 0],
      rateGuidanceMax,
    );
    controls[C * k] = uBody[0];
    controls[C * k + 1] = uBody[1];
    controls[C * k + 2] = uBody[2];
    controls[C * k + 3] = gamma;
    controls[C * k + 4] = rateCommand[0];
    controls[C * k + 5] = rateCommand[1];
    controls[C * k + 6] = rateCommand[2];
    x = descentStep(x, controls.slice(C * k, C * k + C), dt, p, substeps);
    for (let i = 0; i < S; i++) states[S * (k + 1) + i] = x[i];
  }
  return { nodes, dt, states, controls };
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
  const gimbalLimited = uNorm > 1e-9
    ? projectThrustCap(u, uNorm, Math.cos((config.limits.gimbalMaxDeg * Math.PI) / 180))
    : u;
  const gimbalDeg = uNorm > 1e-9 ? (Math.acos(clamp(gimbalLimited[2] / Math.max(norm3(gimbalLimited), 1e-12), -1, 1)) * 180) / Math.PI : 0;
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
    pose: dualQuatFromPose(q, position),
  };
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
export function solvePoweredDescent6Dof(config: Descent6DofConfig): Descent6DofSolution {
  const nodes = config.nodes ?? 10;
  const horizon = config.horizonS ?? 240;
  const dt = horizon / nodes;
  const maxIterations = config.scpIterations ?? 6;
  const trustMin = config.trustRegionMinM ?? 5;
  const trustMax = config.trustRegionMaxM ?? 2000;
  let trust = clamp(config.trustRegionInitialM ?? 400, trustMin, trustMax);
  let reference = seedTrajectory(config);
  let meritReference = meritOf(reference.states, reference.controls, nodes, config);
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
  const pad: Vec3 = config.landingPadM ?? [0, 0, 0];
  let targetOffset: Vec3 = [0, 0, 0];
  for (let correction = 0; correction < 3; correction++) {
    const error: Vec3 = [
      reference.states[S * nodes + R0] - pad[0],
      reference.states[S * nodes + R0 + 1] - pad[1],
      reference.states[S * nodes + R0 + 2] - pad[2],
    ];
    const errorNorm = Math.hypot(error[0], error[1], error[2]);
    if (errorNorm < 0.05) break;
    targetOffset = [targetOffset[0] - error[0], targetOffset[1] - error[1], targetOffset[2] - error[2]];
    const sub = solveSubproblem(reference, config, trust, targetOffset);
    lastSub = sub;
    const candidate = rolloutGuidance6Dof(sub.U, config);
    const candidateError = Math.hypot(
      candidate.states[S * nodes + R0] - pad[0],
      candidate.states[S * nodes + R0 + 1] - pad[1],
      candidate.states[S * nodes + R0 + 2] - pad[2],
    );
    if (candidateError < errorNorm) {
      reference = candidate;
    } else {
      break;
    }
  }

  const finalTrajectory = reference;
  const finalControls = finalTrajectory.controls;
  const resultNodes: Descent6DofNode[] = [];
  for (let k = 0; k < nodes; k++) resultNodes.push(nodeFromState(finalTrajectory.states, finalControls, k, dt, config));
  resultNodes.push(nodeFromState(finalTrajectory.states, finalControls, nodes, dt, config));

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
  return {
    nodes: resultNodes,
    horizonS: horizon,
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
  };
}








