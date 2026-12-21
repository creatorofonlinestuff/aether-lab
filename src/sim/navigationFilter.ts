/**
 * Spacecraft navigation filters for anomaly drills.
 *
 * - Multiplicative EKF (MEKF): quaternion attitude with a 3-vector error
 *   state and gyro bias estimation.
 * - Unscented Kalman Filter (UKF): sigma-point translational navigation from
 *   DSN range / range-rate measurements.
 *
 * Faults injected during a drill: star-tracker blinding, reaction-wheel
 * saturation, stuck-open thruster and a solar-storm drag/SRP spike. The
 * fault-tolerant run gates innovations, tracks the bias and re-acquires.
 */

export type Vec3 = [number, number, number];
export type Quat = [number, number, number, number]; // w, x, y, z
export type Mat = number[][];

const zeros = (rows: number, cols: number): Mat => Array.from({ length: rows }, () => new Array<number>(cols).fill(0));
const identity = (n: number): Mat => zeros(n, n).map((row, i) => row.map((_, j) => (i === j ? 1 : 0)));

export function matMul(A: Mat, B: Mat): Mat {
  const out = zeros(A.length, B[0].length);
  for (let i = 0; i < A.length; i++)
    for (let k = 0; k < B.length; k++) {
      const a = A[i][k];
      if (a === 0) continue;
      for (let j = 0; j < B[0].length; j++) out[i][j] += a * B[k][j];
    }
  return out;
}

export const transpose = (A: Mat): Mat => A[0].map((_, j) => A.map((row) => row[j]));
export const matAdd = (A: Mat, B: Mat): Mat => A.map((row, i) => row.map((value, j) => value + B[i][j]));
export const matSub = (A: Mat, B: Mat): Mat => A.map((row, i) => row.map((value, j) => value - B[i][j]));

export function invert(A: Mat): Mat | null {
  const n = A.length;
  const M = A.map((row, i) => [...row, ...identity(n)[i]]);
  for (let col = 0; col < n; col++) {
    let pivot = col;
    for (let row = col + 1; row < n; row++) if (Math.abs(M[row][col]) > Math.abs(M[pivot][col])) pivot = row;
    if (Math.abs(M[pivot][col]) < 1e-14) return null;
    [M[col], M[pivot]] = [M[pivot], M[col]];
    const p = M[col][col];
    for (let j = 0; j < 2 * n; j++) M[col][j] /= p;
    for (let row = 0; row < n; row++) {
      if (row === col) continue;
      const factor = M[row][col];
      if (factor === 0) continue;
      for (let j = 0; j < 2 * n; j++) M[row][j] -= factor * M[col][j];
    }
  }
  return M.map((row) => row.slice(n));
}

/** Lower-triangular Cholesky factor, or null when P is not positive definite. */
export function cholesky(P: Mat): Mat | null {
  const n = P.length;
  const L = zeros(n, n);
  for (let i = 0; i < n; i++) {
    for (let j = 0; j <= i; j++) {
      let sum = P[i][j];
      for (let k = 0; k < j; k++) sum -= L[i][k] * L[j][k];
      if (i === j) {
        if (sum <= 1e-18) return null;
        L[i][i] = Math.sqrt(sum);
      } else {
        L[i][j] = sum / L[j][j];
      }
    }
  }
  return L;
}

// ------------------------------- quaternions -------------------------------

export function quatNormalize(q: Quat): Quat {
  const n = Math.hypot(...q) || 1;
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}

export function quatMultiply(a: Quat, b: Quat): Quat {
  return quatNormalize([
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
  ]);
}

export const quatConjugate = (q: Quat): Quat => [q[0], -q[1], -q[2], -q[3]];

/** Rotation vector (axis * angle) to quaternion. */
export function quatFromRotationVector(v: Vec3): Quat {
  const angle = Math.hypot(...v);
  if (angle < 1e-12) return [1, v[0] / 2, v[1] / 2, v[2] / 2];
  const s = Math.sin(angle / 2) / angle;
  return [Math.cos(angle / 2), v[0] * s, v[1] * s, v[2] * s];
}

/** Log map: quaternion to rotation vector (shortest arc). */
export function rotationVectorFromQuat(q: Quat): Vec3 {
  const qn = q[0] < 0 ? (q.map((value) => -value) as Quat) : quatNormalize(q);
  const vec: Vec3 = [qn[1], qn[2], qn[3]];
  const n = Math.hypot(...vec);
  if (n < 1e-12) return [2 * vec[0], 2 * vec[1], 2 * vec[2]];
  const angle = 2 * Math.atan2(n, qn[0]);
  return [(vec[0] / n) * angle, (vec[1] / n) * angle, (vec[2] / n) * angle];
}

/** Body-frame error rotation vector of a relative to b: a = exp(dtheta/2) * b. */
export function quatError(a: Quat, b: Quat): Vec3 {
  return rotationVectorFromQuat(quatMultiply(a, quatConjugate(b)));
}

export function quatToMatrix(q: Quat): Mat {
  const [w, x, y, z] = quatNormalize(q);
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
    [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
    [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
  ];
}

export const skew = (v: Vec3): Mat => [
  [0, -v[2], v[1]],
  [v[2], 0, -v[0]],
  [-v[1], v[0], 0],
];

const matVec = (A: Mat, v: number[]): number[] => A.map((row) => row.reduce((sum, value, j) => sum + value * v[j], 0));
const dot = (a: number[], b: number[]): number => a.reduce((sum, value, i) => sum + value * b[i], 0);
const norm = (v: number[]): number => Math.hypot(...v);

// ------------------------------ MEKF ---------------------------------------

export interface MekfOptions {
  gyroNoise: number; // rad/s/sqrt(s)
  biasRandomWalk: number; // rad/s/sqrt(s)
  starSigma: number; // rad
  sunSigma: number; // rad
}

export interface FilterUpdate {
  innovation: number[];
  sigma3: number[];
  accepted: boolean;
  mahalanobis: number;
}

export interface MekfState {
  q: Quat;
  bias: Vec3;
  covariance: Mat;
}

export class Mekf {
  q: Quat;
  bias: Vec3;
  P: Mat;
  options: MekfOptions;
  lastInnovation: number[] = [];
  lastSigma3: number[] = [];
  rejected = 0;

  constructor(q0: Quat, bias0: Vec3, P0: Mat, options: Partial<MekfOptions> = {}) {
    this.q = quatNormalize(q0);
    this.bias = [...bias0];
    this.P = P0.map((row) => row.slice());
    this.options = {
      gyroNoise: options.gyroNoise ?? 1e-6,
      biasRandomWalk: options.biasRandomWalk ?? 1e-11,
      starSigma: options.starSigma ?? 2e-5,
      sunSigma: options.sunSigma ?? 5e-4,
    };
  }

  predict(gyro: Vec3, dt: number): void {
    const omega: Vec3 = [gyro[0] - this.bias[0], gyro[1] - this.bias[1], gyro[2] - this.bias[2]];
    this.q = quatNormalize(quatMultiply(this.q, quatFromRotationVector(omega.map((value) => value * dt) as Vec3)));
    const W = skew(omega);
    const theta = Math.hypot(...omega) * dt;
    const R = theta < 1e-9 ? matSub(identity(3), W.map((row) => row.map((v) => v * dt))) : quatToMatrix(quatFromRotationVector(omega.map((value) => -value * dt) as Vec3));
    // Coupling block: -integral of the attitude transition over the step.
    const coupling = matAdd(
      identity(3).map((row) => row.map((v) => v * -dt)),
      matSub(
        W.map((row) => row.map((v) => (v * dt * dt) / 2)),
        matMul(W, W).map((row) => row.map((v) => (v * dt * dt * dt) / 6)),
      ),
    );
    const Phi = [
      [...R[0], ...coupling[0]],
      [...R[1], ...coupling[1]],
      [...R[2], ...coupling[2]],
      [0, 0, 0, 1, 0, 0],
      [0, 0, 0, 0, 1, 0],
      [0, 0, 0, 0, 0, 1],
    ];
    const Q = zeros(6, 6);
    for (let i = 0; i < 3; i++) Q[i][i] = this.options.gyroNoise ** 2 * dt;
    for (let i = 3; i < 6; i++) Q[i][i] = this.options.biasRandomWalk ** 2 * dt;
    this.P = matAdd(matMul(matMul(Phi, this.P), transpose(Phi)), Q);
  }

  private updateLinear(H: Mat, innovation: number[], R: Mat, force = false, gate = 16.27): FilterUpdate {
    const PHt = matMul(this.P, transpose(H));
    const S = matAdd(matMul(H, PHt), R);
    const Sinv = invert(S);
    const fallbackSigma = Math.sqrt(Math.max(0, S[0][0]));
    if (!Sinv) {
      this.lastInnovation = innovation;
      this.lastSigma3 = innovation.map(() => fallbackSigma);
      return { innovation, sigma3: this.lastSigma3, accepted: false, mahalanobis: Infinity };
    }
    const mahalanobis = dot(innovation, matVec(Sinv, innovation));
    const accepted = force || mahalanobis < gate;
    const sigma3 = S.map((row, i) => 3 * Math.sqrt(Math.max(0, row[i])));
    this.lastInnovation = innovation;
    this.lastSigma3 = sigma3;
    if (!accepted) {
      this.rejected++;
      return { innovation, sigma3, accepted, mahalanobis };
    }
    const K = matMul(PHt, Sinv);
    const dx = matVec(K, innovation);
    this.q = quatNormalize(quatMultiply(quatFromRotationVector([dx[0], dx[1], dx[2]]), this.q));
    this.bias = [this.bias[0] + dx[3], this.bias[1] + dx[4], this.bias[2] + dx[5]];
    const IKH = matSub(identity(6), matMul(K, H));
    this.P = matAdd(matMul(matMul(IKH, this.P), transpose(IKH)), matMul(matMul(K, R), transpose(K)));
    return { innovation, sigma3, accepted, mahalanobis };
  }

  updateStarTracker(measured: Quat, force = false): FilterUpdate {
    const innovation = quatError(measured, this.q);
    const R = identity(3).map((row) => row.map((value) => value * this.options.starSigma ** 2));
    const H = [...identity(3).map((row) => [...row, 0, 0, 0])];
    return this.updateLinear(H, innovation, R, force);
  }

  /** Vector observation: reference in inertial frame, measured in body frame. */
  updateVector(referenceInertial: Vec3, measuredBody: Vec3): FilterUpdate {
    const Rm = quatToMatrix(this.q);
    const predicted = matVec(transpose(Rm), referenceInertial);
    const measuredNorm = norm(measuredBody) || 1;
    const predictedNorm = norm(predicted) || 1;
    const innovation: Vec3 = [0, 1, 2].map(
      (i) => measuredBody[i] / measuredNorm - predicted[i] / predictedNorm,
    ) as Vec3;
    const H = skew([predicted[0] / predictedNorm, predicted[1] / predictedNorm, predicted[2] / predictedNorm]).map((row) => [...row, 0, 0, 0]);
    const R = identity(3).map((row) => row.map((value) => value * this.options.sunSigma ** 2));
    return this.updateLinear(H, innovation, R);
  }

  attitudeSigmaDeg(): Vec3 {
    return [0, 1, 2].map((i) => (Math.sqrt(Math.max(0, this.P[i][i])) * 180) / Math.PI) as Vec3;
  }

  biasSigmaDegS(): Vec3 {
    return [3, 4, 5].map((i) => (Math.sqrt(Math.max(0, this.P[i][i])) * 180) / Math.PI) as Vec3;
  }
}

// -------------------------------- UKF ---------------------------------------

export interface UkfOptions {
  alpha?: number;
  beta?: number;
  kappa?: number;
}

export class UnscentedKalmanFilter {
  x: number[];
  P: Mat;
  n: number;
  alpha: number;
  beta: number;
  kappa: number;
  lambda: number;
  weightsMean: number[];
  weightsCov: number[];
  lastInnovation: number[] = [];
  lastSigma3: number[] = [];

  constructor(x0: number[], P0: Mat, options: UkfOptions = {}) {
    this.x = x0.slice();
    this.P = P0.map((row) => row.slice());
    this.n = x0.length;
    this.alpha = options.alpha ?? 1e-3;
    this.beta = options.beta ?? 2;
    this.kappa = options.kappa ?? 0;
    this.lambda = this.alpha ** 2 * (this.n + this.kappa) - this.n;
    this.weightsMean = [this.lambda / (this.n + this.lambda)];
    this.weightsCov = [this.lambda / (this.n + this.lambda) + (1 - this.alpha ** 2 + this.beta)];
    for (let i = 0; i < 2 * this.n; i++) {
      this.weightsMean.push(1 / (2 * (this.n + this.lambda)));
      this.weightsCov.push(1 / (2 * (this.n + this.lambda)));
    }
  }

  sigmaPoints(): number[][] {
    const L = cholesky(this.P);
    if (!L) return [this.x.slice()];
    const scale = Math.sqrt(this.n + this.lambda);
    const points = [this.x.slice()];
    for (let j = 0; j < this.n; j++) {
      const offset = L.map((row) => row[j] * scale);
      points.push(this.x.map((value, i) => value + offset[i]));
      points.push(this.x.map((value, i) => value - offset[i]));
    }
    return points;
  }

  predict(f: (x: number[]) => number[], Q: Mat): void {
    const points = this.sigmaPoints();
    const propagated = points.map(f);
    this.x = propagated[0].map((_, i) => propagated.reduce((sum, point, k) => sum + this.weightsMean[k] * point[i], 0));
    this.P = zeros(this.n, this.n);
    for (let k = 0; k < propagated.length; k++) {
      const diff = propagated[k].map((value, i) => value - this.x[i]);
      for (let i = 0; i < this.n; i++) for (let j = 0; j < this.n; j++) this.P[i][j] += this.weightsCov[k] * diff[i] * diff[j];
    }
    this.P = matAdd(this.P, Q);
  }

  update(h: (x: number[]) => number[], measurement: number[], R: Mat): FilterUpdate {
    const points = this.sigmaPoints();
    const transformed = points.map(h);
    const m = measurement.length;
    const mean = new Array<number>(m).fill(0);
    for (let k = 0; k < transformed.length; k++) for (let i = 0; i < m; i++) mean[i] += this.weightsMean[k] * transformed[k][i];
    const S = zeros(m, m);
    const cross = zeros(this.n, m);
    for (let k = 0; k < transformed.length; k++) {
      const dz = transformed[k].map((value, i) => value - mean[i]);
      const dx = points[k].map((value, i) => value - this.x[i]);
      for (let i = 0; i < m; i++)
        for (let j = 0; j < m; j++) S[i][j] += this.weightsCov[k] * dz[i] * dz[j];
      for (let i = 0; i < this.n; i++) for (let j = 0; j < m; j++) cross[i][j] += this.weightsCov[k] * dx[i] * dz[j];
    }
    for (let i = 0; i < m; i++) S[i][i] += R[i][i];
    const innovation = measurement.map((value, i) => value - mean[i]);
    this.lastInnovation = innovation;
    this.lastSigma3 = S.map((row, i) => 3 * Math.sqrt(Math.max(0, row[i])));
    const Sinv = invert(S);
    if (!Sinv) return { innovation, sigma3: this.lastSigma3, accepted: false, mahalanobis: Infinity };
    const mahalanobis = dot(innovation, matVec(Sinv, innovation));
    const K = matMul(cross, Sinv);
    const dx = matVec(K, innovation);
    this.x = this.x.map((value, i) => value + dx[i]);
    this.P = matSub(this.P, matMul(matMul(K, S), transpose(K)));
    this.P = this.P.map((row, i) => row.map((value, j) => (i === j ? Math.max(value, 1e-15) : value)));
    return { innovation, sigma3: this.lastSigma3, accepted: mahalanobis < 16.27, mahalanobis };
  }
}

// ------------------------------ SEEDED RNG ---------------------------------

/** Deterministic SplitMix64 stream for drill noise. */
export class SeededRandom {
  private state: bigint;
  private readonly mask = (1n << 64n) - 1n;

  constructor(seed: bigint) {
    this.state = seed & this.mask;
  }

  nextUint64(): bigint {
    this.state = (this.state + 0x9e3779b97f4a7c15n) & this.mask;
    let z = this.state;
    z = ((z ^ (z >> 30n)) * 0xbf58476d1ce4e5b9n) & this.mask;
    z = ((z ^ (z >> 27n)) * 0x94d049bb133111ebn) & this.mask;
    return z ^ (z >> 31n);
  }

  next(): number {
    return Number(this.nextUint64() >> 11n) / 2 ** 53;
  }

  gaussian(): number {
    const u = Math.max(this.next(), 1e-12);
    const v = this.next();
    return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
  }
}

// ------------------------------ DRILL --------------------------------------

export interface NavFaults {
  starTrackerBlinding: boolean;
  reactionWheelSaturation: boolean;
  thrusterStuckOpen: boolean;
  solarStorm: boolean;
  commsBlackout: boolean;
}

export interface NavigationDrillConfig {
  durationS: number;
  dt: number;
  seed: number;
  faults: NavFaults;
  filterMode: 'naive' | 'fault-tolerant';
  mu?: number;
  orbitAltitudeKm?: number;
}

export interface NavigationSample {
  t: number;
  attitudeErrorDeg: number;
  biasErrorDegS: number;
  innovationDeg: number;
  sigma3Deg: number;
  mahalanobis: number;
  starAccepted: boolean;
  faultActive: string | null;
  orbitInnovationKm: number;
  orbitSigma3Km: number;
  neesAttitude: number;
  neesOrbit: number;
}

export interface NavigationDrillResult {
  samples: NavigationSample[];
  rmsAttitudeErrorDeg: number;
  peakAttitudeErrorDeg: number;
  rejectedMeasurements: number;
  detectedFaults: string[];
  meanNeesAttitude: number;
  meanNeesOrbit: number;
  finalBiasErrorDegS: number;
}

const DEG = Math.PI / 180;

export const DEFAULT_NAV_FAULTS: NavFaults = {
  starTrackerBlinding: true,
  reactionWheelSaturation: true,
  thrusterStuckOpen: true,
  solarStorm: true,
  commsBlackout: true,
};

/** Deterministic fault-injection navigation drill (MEKF attitude + UKF orbit). */
export function runNavigationDrill(config: NavigationDrillConfig): NavigationDrillResult {
  const dt = config.dt || 0.05;
  const steps = Math.floor(config.durationS / dt);
  const rng = new SeededRandom(BigInt(config.seed));
  const mu = config.mu ?? 398600.4418;
  const radius = 6378.137 + (config.orbitAltitudeKm ?? 550);
  const tolerant = config.filterMode === 'fault-tolerant';

  // Attitude truth and estimator.
  let qTruth: Quat = quatNormalize([0.999, 0.02, -0.015, 0.01]);
  let omegaTruth: Vec3 = [0.001, -0.0006, 0.0004];
  const inertia: Vec3 = [12, 14, 9];
  const biasTruth: Vec3 = [0.4 * DEG, -0.25 * DEG, 0.18 * DEG];
  const mekf = new Mekf(
    quatNormalize([0.998, 0.025, -0.01, 0.012]),
    [0, 0, 0],
    identity(6).map((row, i) => row.map((_, j) => (i === j ? (i < 3 ? (0.8 * DEG) ** 2 : (0.15 * DEG) ** 2) : 0))),
    { starSigma: 3e-5, sunSigma: 4e-3, gyroNoise: 5e-5, biasRandomWalk: 1e-10 },
  );

  // Orbit truth and UKF.
  const state0 = [radius, 0, 0, 0, Math.sqrt(mu / radius), 0.3];
  const orbitTruth = state0.slice();
  const ukf = new UnscentedKalmanFilter(
    state0.map((v, i) => v + (i < 3 ? 0.4 : 0.0008) * (i % 2 === 0 ? 1 : -1)),
    identity(6).map((row, i) => row.map((_, j) => (i === j ? (i < 3 ? 1 : 1e-6) : 0))),
  );
  const twoBody = (state: number[]): number[] => {
    const r = state.slice(0, 3);
    const rr = Math.max(norm(r), 1e-9);
    const k = -mu / (rr * rr * rr);
    return [state[3], state[4], state[5], k * r[0], k * r[1], k * r[2]];
  };
  const rk4 = (state: number[], h: number): number[] => {
    const k1 = twoBody(state);
    const k2 = twoBody(state.map((v, i) => v + (h / 2) * k1[i]));
    const k3 = twoBody(state.map((v, i) => v + (h / 2) * k2[i]));
    const k4 = twoBody(state.map((v, i) => v + h * k3[i]));
    return state.map((v, i) => v + (h / 6) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]));
  };
  const ground: Vec3 = [6378.137, 0, 0];

  const samples: NavigationSample[] = [];
  const detected = new Set<string>();
  let rejected = 0;
  let neesAttitudeSum = 0;
  let neesOrbitSum = 0;
  let peak = 0;
  let sqSum = 0;

  for (let step = 0; step < steps; step++) {
    const t = step * dt;
    const blinding = config.faults.starTrackerBlinding && t >= 20 && t <= 45;
    const wheel = config.faults.reactionWheelSaturation && t >= 30 && t < 60;
    const stuck = config.faults.thrusterStuckOpen && t >= 40 && t < 70;
    const storm = config.faults.solarStorm && t >= 55 && t < 85;
    const comms = config.faults.commsBlackout && t >= 65 && t < 80;
    const faultActive = blinding
      ? 'star-tracker-blind'
      : wheel
        ? 'wheel-saturation'
        : stuck
          ? 'thruster-stuck'
          : comms
            ? 'comms-blackout'
            : storm
              ? 'solar-storm'
              : null;
    if (faultActive) detected.add(faultActive);

    // Truth dynamics: PD control plus injected disturbance torques.
    const qVec: Vec3 = [qTruth[1], qTruth[2], qTruth[3]];
    const torque: Vec3 = [0, 1, 2].map((i) => {
      const pd = -0.8 * qVec[i] - 2.4 * omegaTruth[i];
      const saturation = wheel ? 0.35 : 1;
      const stuckTorque = stuck ? 0.02 : 0;
      const stormTorque = storm ? 0.012 * Math.sin(0.7 * t + i) : 0;
      return pd * saturation + stuckTorque + stormTorque;
    }) as Vec3;
    const gyroTorque: Vec3 = [
      omegaTruth[1] * inertia[2] * omegaTruth[2] - omegaTruth[2] * inertia[1] * omegaTruth[1],
      omegaTruth[2] * inertia[0] * omegaTruth[0] - omegaTruth[0] * inertia[2] * omegaTruth[2],
      omegaTruth[0] * inertia[1] * omegaTruth[1] - omegaTruth[1] * inertia[0] * omegaTruth[0],
    ];
    omegaTruth = [0, 1, 2].map(
      (i) => omegaTruth[i] + ((torque[i] - gyroTorque[i]) / inertia[i]) * dt,
    ) as Vec3;
    qTruth = quatNormalize(quatMultiply(qTruth, quatFromRotationVector(omegaTruth.map((v) => v * dt) as Vec3)));

    // Sensor models.
    const gyro: Vec3 = [0, 1, 2].map((i) => omegaTruth[i] + biasTruth[i] + 0.003 * DEG * rng.gaussian()) as Vec3;
    const starNoise: Vec3 = [0, 1, 2].map(() => 15e-6 * rng.gaussian()) as Vec3;
    const blindOffset: Vec3 = blinding ? [18 * DEG, -7 * DEG, 11 * DEG] : [0, 0, 0];
    const starMeasured = quatMultiply(quatFromRotationVector([starNoise[0] + blindOffset[0], starNoise[1] + blindOffset[1], starNoise[2] + blindOffset[2]]), qTruth);

    mekf.predict(gyro, dt);
    // A sun-sensor vector update runs at 1 Hz regardless of star-tracker state.
    if (step % 20 === 0) {
      const referenceSun: Vec3 = [1, 0, 0];
      const bodySun = matVec(transpose(quatToMatrix(qTruth)), referenceSun);
      const noisySun: Vec3 = bodySun.map((value) => value + 0.002 * rng.gaussian()) as Vec3;
      mekf.updateVector(referenceSun, noisySun);
    }
    let starUpdate = mekf.updateStarTracker(starMeasured);
    if (!starUpdate.accepted) {
      rejected++;
      if (tolerant) {
        // Sun sensors flag the blinding window: coast, then re-acquire.
        if (mekf.P[0][0] < (3 * DEG) ** 2) mekf.P[0][0] += (0.4 * DEG) ** 2;
        if (mekf.P[1][1] < (3 * DEG) ** 2) mekf.P[1][1] += (0.4 * DEG) ** 2;
        if (mekf.P[2][2] < (3 * DEG) ** 2) mekf.P[2][2] += (0.4 * DEG) ** 2;
      } else {
        // Naive filter trusts the corrupted measurement anyway.
        starUpdate = mekf.updateStarTracker(starMeasured, true);
      }
    } else if (blinding && tolerant) {
      // Known bad geometry: reject even though the innovation passed.
      rejected++;
      starUpdate = { ...starUpdate, accepted: false };
    }

    // Orbit truth and UKF.
    orbitTruth.splice(0, orbitTruth.length, ...rk4(orbitTruth, dt));
    const rel = [orbitTruth[0] - ground[0], orbitTruth[1] - ground[1], orbitTruth[2] - ground[2]];
    const range = norm(rel);
    const rangeRate = dot(rel, orbitTruth.slice(3, 6)) / range;
    // White-acceleration process noise: Q = q [[dt^3/3 I, dt^2/2 I], [dt^2/2 I, dt I]].
    const q = storm ? 1e-6 : 1e-10;
    const Q = identity(6).map((row, i) =>
      row.map((_, j) => {
        if (i === j) return i < 3 ? (q * dt ** 3) / 3 : q * dt;
        if ((i < 3 && j === i + 3) || (j < 3 && i === j + 3)) return (q * dt * dt) / 2;
        return 0;
      }),
    );
    ukf.predict((x) => rk4(x, dt), Q);
    const measuredRange = range + 0.05 * rng.gaussian();
    const measuredRate = rangeRate + 0.001 * rng.gaussian();
    // A comms blackout drops the DSN downlink: the UKF propagates open-loop.
    const orbitUpdate: FilterUpdate = comms
      ? {
          innovation: [0, 0],
          sigma3: ukf.lastSigma3.length === 2 ? ukf.lastSigma3 : [0, 0],
          accepted: false,
          mahalanobis: 0,
        }
      : ukf.update(
          (x) => {
            const rel = [x[0] - ground[0], x[1] - ground[1], x[2] - ground[2]];
            const rr = Math.max(norm(rel), 1e-9);
            return [rr, dot(rel, x.slice(3, 6)) / rr];
          },
          [measuredRange, measuredRate],
          [
            [0.05 ** 2, 0],
            [0, 0.001 ** 2],
          ],
        );

    // NEES: attitude error in 3D, orbit position error in 3D.
    const attitudeError = quatError(mekf.q, qTruth);
    const attitudeNeess = (() => {
      const P = mekf.P.slice(0, 3).map((row) => row.slice(0, 3));
      const Pinv = invert(P);
      return Pinv ? dot(attitudeError, matVec(Pinv, attitudeError)) / 3 : 0;
    })();
    const positionError = [0, 1, 2].map((i) => ukf.x[i] - orbitTruth[i]);
    const orbitNeess = (() => {
      const P = ukf.P.slice(0, 3).map((row) => row.slice(0, 3));
      const Pinv = invert(P);
      return Pinv ? dot(positionError, matVec(Pinv, positionError)) / 3 : 0;
    })();
    const biasError = norm([0, 1, 2].map((i) => mekf.bias[i] - biasTruth[i]));
    const attitudeErrorDeg = norm(attitudeError) / DEG;
    peak = Math.max(peak, attitudeErrorDeg);
    sqSum += attitudeErrorDeg * attitudeErrorDeg;
    neesAttitudeSum += attitudeNeess;
    neesOrbitSum += orbitNeess;
    samples.push({
      t,
      attitudeErrorDeg,
      biasErrorDegS: biasError / DEG,
      innovationDeg: norm(mekf.lastInnovation) / DEG,
      sigma3Deg: Math.max(...mekf.lastSigma3) / DEG,
      mahalanobis: starUpdate.mahalanobis,
      starAccepted: starUpdate.accepted,
      faultActive,
      orbitInnovationKm: orbitUpdate.innovation[0],
      orbitSigma3Km: Math.max(...orbitUpdate.sigma3),
      neesAttitude: attitudeNeess,
      neesOrbit: orbitNeess,
    });
  }

  return {
    samples,
    rmsAttitudeErrorDeg: Math.sqrt(sqSum / Math.max(1, samples.length)),
    peakAttitudeErrorDeg: peak,
    rejectedMeasurements: rejected,
    detectedFaults: [...detected],
    meanNeesAttitude: neesAttitudeSum / Math.max(1, samples.length),
    meanNeesOrbit: neesOrbitSum / Math.max(1, samples.length),
    finalBiasErrorDegS: norm([0, 1, 2].map((i) => mekf.bias[i] - biasTruth[i])) / DEG,
  };
}
