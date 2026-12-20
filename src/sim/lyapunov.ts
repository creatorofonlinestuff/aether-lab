import type { Vec3 } from './vec';

export type Quat = [number, number, number, number];

export interface AttitudeState {
  q: Quat;
  omega: Vec3;
}

export interface LyapunovSample {
  t: number;
  V: number;
  qError: number;
  omegaNorm: number;
}

export const quatNormalize = (q: Quat): Quat => {
  const n = Math.hypot(q[0], q[1], q[2], q[3]) || 1;
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
};

/** Body -> inertial rotation matrix. */
export function quatToMatrix(q: Quat): number[][] {
  const [w, x, y, z] = quatNormalize(q);
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
    [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
    [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
  ];
}

export function quatMultiply(a: Quat, b: Quat): Quat {
  const [aw, ax, ay, az] = a;
  const [bw, bx, by, bz] = b;
  return [
    aw * bw - ax * bx - ay * by - az * bz,
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
  ];
}

export const lyapunovFunction = (state: AttitudeState, inertia: Vec3, kq: number): number => {
  const q = quatNormalize(state.q);
  const q0 = Math.abs(q[0]);
  const qv2 = q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
  const kinetic = 0.5 * (inertia[0] * state.omega[0] ** 2 + inertia[1] * state.omega[1] ** 2 + inertia[2] * state.omega[2] ** 2);
  return kinetic + kq * ((1 - q0) ** 2 + qv2);
};

/**
 * One step of rigid-body Euler dynamics with gravity-gradient torque and a
 * quaternion feedback controller τ = -kq qv - kw ω (Lyapunov-stable).
 */
export function lyapunovStep(
  state: AttitudeState,
  dt: number,
  inertia: Vec3,
  n: number,
  kq = 1.0,
  kw = 3.0,
): AttitudeState {
  const q = quatNormalize(state.q);
  const sign = q[0] < 0 ? -1 : 1;
  const qv: Vec3 = [q[1] * sign, q[2] * sign, q[3] * sign];

  const R = quatToMatrix(q);
  const nadirInertial: Vec3 = [0, 0, -1];
  const o: Vec3 = [
    R[0][0] * nadirInertial[0] + R[1][0] * nadirInertial[1] + R[2][0] * nadirInertial[2],
    R[0][1] * nadirInertial[0] + R[1][1] * nadirInertial[1] + R[2][1] * nadirInertial[2],
    R[0][2] * nadirInertial[0] + R[1][2] * nadirInertial[1] + R[2][2] * nadirInertial[2],
  ];
  const Io: Vec3 = [inertia[0] * o[0], inertia[1] * o[1], inertia[2] * o[2]];
  const ggScale = 3 * n * n;
  const tauGg: Vec3 = [
    ggScale * (o[1] * Io[2] - o[2] * Io[1]),
    ggScale * (o[2] * Io[0] - o[0] * Io[2]),
    ggScale * (o[0] * Io[1] - o[1] * Io[0]),
  ];
  const tauCtrl: Vec3 = [-kq * qv[0] - kw * state.omega[0], -kq * qv[1] - kw * state.omega[1], -kq * qv[2] - kw * state.omega[2]];
  const torque: Vec3 = [tauGg[0] + tauCtrl[0], tauGg[1] + tauCtrl[1], tauGg[2] + tauCtrl[2]];

  const Iw: Vec3 = [inertia[0] * state.omega[0], inertia[1] * state.omega[1], inertia[2] * state.omega[2]];
  const gyro: Vec3 = [
    state.omega[1] * Iw[2] - state.omega[2] * Iw[1],
    state.omega[2] * Iw[0] - state.omega[0] * Iw[2],
    state.omega[0] * Iw[1] - state.omega[1] * Iw[0],
  ];
  const omegaDot: Vec3 = [
    (torque[0] - gyro[0]) / inertia[0],
    (torque[1] - gyro[1]) / inertia[1],
    (torque[2] - gyro[2]) / inertia[2],
  ];
  const omega: Vec3 = [
    state.omega[0] + omegaDot[0] * dt,
    state.omega[1] + omegaDot[1] * dt,
    state.omega[2] + omegaDot[2] * dt,
  ];
  const qDot = quatMultiply(q, [0, omega[0], omega[1], omega[2]]);
  const nextQ: Quat = [
    q[0] + 0.5 * qDot[0] * dt,
    q[1] + 0.5 * qDot[1] * dt,
    q[2] + 0.5 * qDot[2] * dt,
    q[3] + 0.5 * qDot[3] * dt,
  ];
  return { q: quatNormalize(nextQ), omega };
}

/** Integrate and record the Lyapunov function history. */
export function simulateLyapunov(
  initial: AttitudeState,
  inertia: Vec3,
  n: number,
  steps: number,
  dt = 1,
  kq = 1,
  kw = 3,
): LyapunovSample[] {
  let state = initial;
  const samples: LyapunovSample[] = [];
  for (let k = 0; k < steps; k++) {
    state = lyapunovStep(state, dt, inertia, n, kq, kw);
    const q = quatNormalize(state.q);
    samples.push({
      t: k * dt,
      V: lyapunovFunction(state, inertia, kq),
      qError: Math.acos(Math.min(1, Math.abs(q[0]))) * 2,
      omegaNorm: Math.hypot(...state.omega),
    });
  }
  return samples;
}
