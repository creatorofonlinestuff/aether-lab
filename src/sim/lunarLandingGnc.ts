/**
 * Powered-descent guidance for a lunar south-pole landing.
 *
 * Acikmese-Ploen lossless convexification (LCvx): the nonconvex lower thrust
 * bound is represented by a slack Gamma, the linear dynamics are eliminated
 * into an affine map of the control, and projected ADMM alternates between an
 * equality-constrained QP (exact KKT solve) and exact Euclidean projections
 * onto the thrust cap and glideslope cone. An outer bisection finds the
 * shortest feasible time of flight.
 *
 * Units: metres, seconds, kilograms, newtons. u is acceleration (m/s^2),
 * Gamma = |u|, z = ln(mass / kg).
 */

export type Vec3 = [number, number, number];

export interface LunarLandingConfig {
  initialState: { positionM: Vec3; velocityMS: Vec3; massKg: number };
  dryMassKg: number;
  thrustMaxN: number;
  thrustMinN: number;
  ispS: number;
  gravityMS2?: number;
  glideslopeFromVerticalDeg?: number;
  tiltDeg?: number;
  nodes?: number;
  finalPositionToleranceM?: number;
  finalVelocityToleranceMS?: number;
  timeOfFlightMinS?: number;
  timeOfFlightMaxS?: number;
  admmIterations?: number;
  admmTolerance?: number;
  rhoControl?: number;
  rhoPosition?: number;
  bisectionSteps?: number;
  polishIterations?: number;
}

export interface LandingNode {
  tS: number;
  positionM: Vec3;
  velocityMS: Vec3;
  massKg: number;
  thrustN: Vec3;
  thrustMagnitudeN: number;
  throttle: number;
  glideslopeSlackM: number;
}

export type LandingInfeasibility =
  | 'terminal-position'
  | 'terminal-velocity'
  | 'thrust-cone'
  | 'glideslope'
  | 'dry-mass'
  | 'admm-primal'
  | 'admm-dual'
  | 'diverged';

/** Dual and primal state that can warm-start another fixed-time solve. */
export interface LandingWarmStart {
  U: number[];
  W: number[];
  Rcopy: number[];
  lambdaC: number[];
  lambdaR: number[];
}

export interface LandingSolution {
  nodes: LandingNode[];
  infeasibility: LandingInfeasibility[];
  timeOfFlightS: number;
  propellantKg: number;
  terminalPositionErrorM: number;
  terminalVelocityMS: number;
  maxGlideslopeViolationM: number;
  maxThrustViolationN: number;
  maxConeViolation: number;
  admmIterations: number;
  primalResidual: number;
  dualResidual: number;
  converged: boolean;
}

export interface FixedTimeResult {
  timeOfFlightS: number;
  nodes: number;
  dt: number;
  X: number[];
  U: number[];
  iterations: number;
  primalResidual: number;
  dualResidual: number;
  propellantKg: number;
  maxConeViolation: number;
  maxThrustViolationN: number;
  maxGlideslopeViolationM: number;
  terminalPositionErrorM: number;
  terminalVelocityMS: number;
  finalMassKg: number;
  feasible: boolean;
  infeasibility: LandingInfeasibility[];
  diverged: boolean;
  warmStart: LandingWarmStart;
}

const G0 = 9.80665;
// Non-dimensionalise the copy constraints so the KKT matrix is well scaled:
// positions in km, velocities in 100 m/s.
const POSITION_SCALE = 1000;
const VELOCITY_SCALE = 100;
const clamp = (value: number, lo: number, hi: number): number => Math.min(hi, Math.max(lo, value));
const norm3 = (v: Vec3): number => Math.hypot(v[0], v[1], v[2]);

// ----------------------------- dense linalg -------------------------------

export function cholesky(A: number[][]): number[][] | null {
  const n = A.length;
  const L = Array.from({ length: n }, () => new Array<number>(n).fill(0));
  for (let i = 0; i < n; i++) {
    for (let j = 0; j <= i; j++) {
      let sum = A[i][j];
      for (let k = 0; k < j; k++) sum -= L[i][k] * L[j][k];
      if (i === j) {
        if (sum <= 1e-14) return null;
        L[i][i] = Math.sqrt(sum);
      } else {
        L[i][j] = sum / L[j][j];
      }
    }
  }
  return L;
}

export function choleskySolve(L: number[][], b: number[]): number[] {
  const n = b.length;
  const y = new Array<number>(n).fill(0);
  for (let i = 0; i < n; i++) {
    let sum = b[i];
    for (let k = 0; k < i; k++) sum -= L[i][k] * y[k];
    y[i] = sum / L[i][i];
  }
  const x = new Array<number>(n).fill(0);
  for (let i = n - 1; i >= 0; i--) {
    let sum = y[i];
    for (let k = i + 1; k < n; k++) sum -= L[k][i] * x[k];
    x[i] = sum / L[i][i];
  }
  return x;
}

export function solveSmall(A: number[][], b: number[]): number[] | null {
  const n = b.length;
  const M = A.map((row, i) => [...row, b[i]]);
  for (let col = 0; col < n; col++) {
    let pivot = col;
    for (let row = col + 1; row < n; row++) {
      if (Math.abs(M[row][col]) > Math.abs(M[pivot][col])) pivot = row;
    }
    if (Math.abs(M[pivot][col]) < 1e-18) return null;
    [M[col], M[pivot]] = [M[pivot], M[col]];
    const p = M[col][col];
    for (let j = col; j <= n; j++) M[col][j] /= p;
    for (let row = 0; row < n; row++) {
      if (row === col) continue;
      const factor = M[row][col];
      if (factor === 0) continue;
      for (let j = col; j <= n; j++) M[row][j] -= factor * M[col][j];
    }
  }
  return M.map((row) => row[n]);
}

// --------------------------- discretisation -------------------------------

interface Layout {
  nodes: number;
  dt: number;
  alpha: number;
  columns: number;
  rows: number;
}

function layoutOf(config: LunarLandingConfig, timeOfFlightS: number): Layout {
  const nodes = config.nodes ?? 40;
  return {
    nodes,
    dt: timeOfFlightS / nodes,
    alpha: 1 / (config.ispS * G0),
    columns: 4 * nodes,
    rows: 7 * (nodes + 1),
  };
}

/** State [r(3), v(3), z] at every node for U = [u(3N), Gamma(N)]. */
export function rolloutLanding(U: number[], config: LunarLandingConfig, layout: Layout): number[] {
  const { nodes, dt, alpha } = layout;
  const gravity = -(config.gravityMS2 ?? 1.625);
  const X = new Array<number>(layout.rows).fill(0);
  let [rx, ry, rz] = config.initialState.positionM;
  let [vx, vy, vz] = config.initialState.velocityMS;
  let z = Math.log(config.initialState.massKg);
  X[0] = rx; X[1] = ry; X[2] = rz; X[3] = vx; X[4] = vy; X[5] = vz; X[6] = z;
  for (let k = 0; k < nodes; k++) {
    const ux = U[3 * k];
    const uy = U[3 * k + 1];
    const uz = U[3 * k + 2];
    const gamma = U[3 * nodes + k];
    const ax = ux;
    const ay = uy;
    const az = uz + gravity;
    rx += vx * dt + 0.5 * ax * dt * dt;
    ry += vy * dt + 0.5 * ay * dt * dt;
    rz += vz * dt + 0.5 * az * dt * dt;
    vx += ax * dt;
    vy += ay * dt;
    vz += az * dt;
    z -= alpha * gamma * dt;
    const offset = 7 * (k + 1);
    X[offset] = rx; X[offset + 1] = ry; X[offset + 2] = rz;
    X[offset + 3] = vx; X[offset + 4] = vy; X[offset + 5] = vz;
    X[offset + 6] = z;
  }
  return X;
}

interface AffineModel {
  layout: Layout;
  Phi: Float64Array;
  d: Float64Array;
  R: Float64Array;
  dR: Float64Array;
  E: number[][];
  bTerminal: number[];
  c: number[];
}

function buildAffine(config: LunarLandingConfig, layout: Layout): AffineModel {
  const { nodes, columns, rows } = layout;
  const zero = new Array<number>(columns).fill(0);
  const d = Float64Array.from(rolloutLanding(zero, config, layout));
  const Phi = new Float64Array(rows * columns);
  for (let j = 0; j < columns; j++) {
    const basis = new Array<number>(columns).fill(0);
    basis[j] = 1;
    const X = rolloutLanding(basis, config, layout);
    for (let i = 0; i < rows; i++) Phi[i * columns + j] = X[i] - d[i];
  }
  const R = new Float64Array(3 * nodes * columns);
  const dR = new Float64Array(3 * nodes);
  for (let k = 0; k < nodes; k++) {
    for (let a = 0; a < 3; a++) {
      dR[3 * k + a] = d[7 * k + a] / POSITION_SCALE;
      for (let j = 0; j < columns; j++) R[(3 * k + a) * columns + j] = Phi[(7 * k + a) * columns + j] / POSITION_SCALE;
    }
  }
  const E = Array.from({ length: 6 }, (_, i) => {
    const row = new Array<number>(columns).fill(0);
    const scale = i < 3 ? POSITION_SCALE : VELOCITY_SCALE;
    for (let j = 0; j < columns; j++) row[j] = Phi[(7 * nodes + i) * columns + j] / scale;
    return row;
  });
  const bTerminal = Array.from({ length: 6 }, (_, i) => -d[7 * nodes + i] / (i < 3 ? POSITION_SCALE : VELOCITY_SCALE));
  const c = new Array<number>(columns).fill(0);
  for (let k = 0; k < nodes; k++) c[3 * nodes + k] = layout.dt;
  return { layout, Phi, d, R, dR, E, bTerminal, c };
}

// ------------------------------ projections -------------------------------

/** Euclidean projection onto { ||r_xy|| <= r_z tan(theta), r_z >= 0 }. */
export function projectGlideslope(r: Vec3, tanTheta: number): Vec3 {
  const slope = Math.max(tanTheta, 1e-9);
  const xy = Math.hypot(r[0], r[1]);
  const y = r[2] * slope;
  if (xy <= y && y >= 0) return r;
  if (y <= -xy) return [0, 0, 0];
  const t = 0.5 * (xy + y);
  const scale = t / Math.max(xy, 1e-12);
  return [r[0] * scale, r[1] * scale, t / slope];
}

/** Exact projection of u onto the spherical cap { ||u|| <= gamma, u_z >= gamma cos(theta) }. */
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

export interface ThrustSetPoint {
  u: Vec3;
  gamma: number;
}

/** Thrust cap intersected with the mass-dependent box Tmin/m <= Gamma <= Tmax/m. */
export function projectThrustSet(u: Vec3, gamma: number, z: number, config: LunarLandingConfig): ThrustSetPoint {
  // Keep the mass estimate physical during the first ADMM sweeps; a transient
  // over-thrust must not underflow exp(z) and turn the box bounds into Infinity.
  const mass = Math.exp(Math.max(z, Math.log(Math.max(config.dryMassKg, 1e-6))));
  const gMin = config.thrustMinN / mass;
  const gMax = config.thrustMaxN / mass;
  const g = clamp(gamma, gMin, gMax);
  const cosTilt = Math.cos(((config.tiltDeg ?? 35) * Math.PI) / 180);
  return { u: projectThrustCap(u, g, cosTilt), gamma: g };
}

// ------------------------------- ADMM --------------------------------------

/**
 * Solve the fixed-time LCvx problem with projected ADMM. Exported for parity.
 * An optional warm start reuses the primal/dual state of a nearby time of
 * flight; omitting it keeps the deterministic cold path used by the shared
 * cross-language fixture.
 */
export function solveLunarLandingFixedTime(
  config: LunarLandingConfig,
  timeOfFlightS: number,
  warmStart?: LandingWarmStart,
): FixedTimeResult {
  if (!(timeOfFlightS > 0)) throw new Error('lunar-landing: time of flight must be positive');
  const layout = layoutOf(config, timeOfFlightS);
  const affine = buildAffine(config, layout);
  const { nodes, columns } = layout;
  const rhoControl = config.rhoControl ?? 1;
  const rhoPosition = config.rhoPosition ?? 1;

  const H = Array.from({ length: columns }, (_, i) =>
    Array.from({ length: columns }, (_, j) => (i === j ? rhoControl : 0)),
  );
  for (let k = 0; k < nodes; k++) {
    for (let a = 0; a < 3; a++) {
      const offset = (3 * k + a) * columns;
      for (let i = 0; i < columns; i++) {
        const value = affine.R[offset + i];
        if (value === 0) continue;
        for (let j = 0; j < columns; j++) H[i][j] += rhoPosition * value * affine.R[offset + j];
      }
    }
  }
  for (let i = 0; i < columns; i++) H[i][i] += 1e-9;
  const L = cholesky(H);
  if (!L) throw new Error('lunar-landing: KKT matrix is not positive definite');
  const HinvEt: number[][] = Array.from({ length: columns }, () => new Array<number>(6).fill(0));
  for (let col = 0; col < 6; col++) {
    const solution = choleskySolve(L, affine.E[col]);
    for (let i = 0; i < columns; i++) HinvEt[i][col] = solution[i];
  }
  const S = Array.from({ length: 6 }, (_, i) =>
    Array.from({ length: 6 }, (_, j) => affine.E[i].reduce((sum, value, k) => sum + value * HinvEt[k][j], 0)),
  );

  const initialMass = config.initialState.massKg;
  // Seed with a critically damped PD rollout: u = -w^2 r - 2w v - g,
  // w = 4/tf. It converges to the pad without undershoot, unlike a cubic that
  // only matches the endpoints and can dip below the surface mid-arc.
  const gravity = -(config.gravityMS2 ?? 1.625);
  const omega = 4 / timeOfFlightS;
  const kp = omega * omega;
  const kd = 2 * omega;
  let seedR = config.initialState.positionM.slice() as Vec3;
  let seedV = config.initialState.velocityMS.slice() as Vec3;
  let U = new Array<number>(columns).fill(0);
  for (let k = 0; k < nodes; k++) {
    const u: Vec3 = [0, 1, 2].map((axis) => -kp * seedR[axis] - kd * seedV[axis] - (axis === 2 ? gravity : 0)) as Vec3;
    U[3 * k] = u[0];
    U[3 * k + 1] = u[1];
    U[3 * k + 2] = u[2];
    U[3 * nodes + k] = norm3(u);
    seedR = [
      seedR[0] + seedV[0] * layout.dt + 0.5 * u[0] * layout.dt * layout.dt,
      seedR[1] + seedV[1] * layout.dt + 0.5 * u[1] * layout.dt * layout.dt,
      seedR[2] + seedV[2] * layout.dt + 0.5 * (u[2] + gravity) * layout.dt * layout.dt,
    ];
    seedV = [seedV[0] + u[0] * layout.dt, seedV[1] + u[1] * layout.dt, seedV[2] + (u[2] + gravity) * layout.dt];
  }
  let W = U.slice();
  let X = rolloutLanding(U, config, layout);
  let Rcopy = new Float64Array(3 * nodes);
  for (let k = 0; k < nodes; k++) {
    for (let a = 0; a < 3; a++) {
      let sum = affine.dR[3 * k + a];
      for (let j = 0; j < columns; j++) sum += affine.R[(3 * k + a) * columns + j] * U[j];
      Rcopy[3 * k + a] = sum;
    }
  }
  // Warm-start the Gamma multiplier at the optimal -dt. Starting at zero leaves
  // a small mismatch that drifts Gamma upward in the null direction until the
  // upper box bound is hit and mass collapses.
  let lambdaC = new Array<number>(columns).fill(0);
  for (let k = 0; k < nodes; k++) lambdaC[3 * nodes + k] = -layout.dt / rhoControl;
  let lambdaR = new Float64Array(3 * nodes);
  if (warmStart && warmStart.U.length === columns) {
    U = warmStart.U.slice();
    W = warmStart.W.slice();
    Rcopy = Float64Array.from(warmStart.Rcopy);
    lambdaC = warmStart.lambdaC.slice();
    lambdaR = Float64Array.from(warmStart.lambdaR);
    // The Gamma multiplier scales with dt, so re-anchor it for the new TOF.
    for (let k = 0; k < nodes; k++) lambdaC[3 * nodes + k] = -layout.dt / rhoControl;
    X = rolloutLanding(U, config, layout);
  }
  const tanTheta = Math.tan(((config.glideslopeFromVerticalDeg ?? 75) * Math.PI) / 180);
  const maxIterations = config.admmIterations ?? 400;
  const tolerance = config.admmTolerance ?? 1e-3;
  let primalResidual = Infinity;
  let dualResidual = Infinity;
  let iterations = 0;
  let diverged = false;

  for (; iterations < maxIterations; iterations++) {
    const rhs = new Array<number>(columns).fill(0);
    for (let j = 0; j < columns; j++) rhs[j] = -affine.c[j] + rhoControl * (W[j] - lambdaC[j]);
    const target = new Float64Array(3 * nodes);
    for (let i = 0; i < 3 * nodes; i++) target[i] = Rcopy[i] - affine.dR[i] - lambdaR[i];
    const RtTarget = new Array<number>(columns).fill(0);
    for (let k = 0; k < nodes; k++) {
      for (let a = 0; a < 3; a++) {
        const value = target[3 * k + a];
        if (value === 0) continue;
        const offset = (3 * k + a) * columns;
        for (let j = 0; j < columns; j++) RtTarget[j] += affine.R[offset + j] * value;
      }
    }
    for (let j = 0; j < columns; j++) rhs[j] += rhoPosition * RtTarget[j];

    const U0 = choleskySolve(L, rhs);
    if (!U0.every(Number.isFinite)) {
      diverged = true;
      break;
    }
    const eta = affine.E.map((row) => row.reduce((sum, value, j) => sum + value * U0[j], 0));
    const nu = solveSmall(S, eta.map((value, i) => value - affine.bTerminal[i]));
    if (!nu) {
      diverged = true;
      break;
    }
    const nextU = U0.map((value, j) => value - HinvEt[j].reduce((sum, column, i) => sum + column * nu[i], 0));
    if (!nextU.every(Number.isFinite)) {
      diverged = true;
      break;
    }

    const Wprev = W.slice();
    const Rprev = Float64Array.from(Rcopy);
    const nextX = rolloutLanding(nextU, config, layout);
    W = new Array<number>(columns).fill(0);
    for (let k = 0; k < nodes; k++) {
      const projected = projectThrustSet(
        [nextU[3 * k], nextU[3 * k + 1], nextU[3 * k + 2]],
        nextU[3 * nodes + k],
        nextX[7 * k + 6],
        config,
      );
      W[3 * k] = projected.u[0];
      W[3 * k + 1] = projected.u[1];
      W[3 * k + 2] = projected.u[2];
      W[3 * nodes + k] = projected.gamma;
    }
    const RU = new Float64Array(3 * nodes);
    for (let k = 0; k < nodes; k++) {
      for (let a = 0; a < 3; a++) {
        let sum = affine.dR[3 * k + a];
        for (let j = 0; j < columns; j++) sum += affine.R[(3 * k + a) * columns + j] * nextU[j];
        RU[3 * k + a] = sum;
      }
    }
    for (let k = 0; k < nodes; k++) {
      // Project in metres, store the copy back in scaled units.
      const projected = projectGlideslope(
        [
          (RU[3 * k] + lambdaR[3 * k]) * POSITION_SCALE,
          (RU[3 * k + 1] + lambdaR[3 * k + 1]) * POSITION_SCALE,
          (RU[3 * k + 2] + lambdaR[3 * k + 2]) * POSITION_SCALE,
        ],
        tanTheta,
      );
      Rcopy[3 * k] = projected[0] / POSITION_SCALE;
      Rcopy[3 * k + 1] = projected[1] / POSITION_SCALE;
      Rcopy[3 * k + 2] = projected[2] / POSITION_SCALE;
    }
    for (let j = 0; j < columns; j++) lambdaC[j] += nextU[j] - W[j];
    for (let i = 0; i < 3 * nodes; i++) lambdaR[i] += RU[i] - Rcopy[i];

    let controlResidual = 0;
    let positionResidual = 0;
    for (let j = 0; j < columns; j++) controlResidual = Math.max(controlResidual, Math.abs(nextU[j] - W[j]));
    for (let i = 0; i < 3 * nodes; i++)
      positionResidual = Math.max(positionResidual, Math.abs(RU[i] - Rcopy[i]) * POSITION_SCALE);
    let controlDual = 0;
    let positionDual = 0;
    for (let j = 0; j < columns; j++) controlDual = Math.max(controlDual, Math.abs(W[j] - Wprev[j]));
    for (let i = 0; i < 3 * nodes; i++)
      positionDual = Math.max(positionDual, Math.abs(Rcopy[i] - Rprev[i]) * POSITION_SCALE);
    primalResidual = Math.max(controlResidual, positionResidual);
    dualResidual = Math.max(rhoControl * controlDual, rhoPosition * positionDual);
    U = nextU;
    X = nextX;
    if (primalResidual < tolerance && dualResidual < tolerance) {
      iterations++;
      break;
    }
  }

  // Feasibility polish: parameterise the terminal-affine set exactly as
  // U = U_p + Z w (Z an orthonormal null-space basis of E), then run Adam on a
  // quadratic penalty over the thrust-cone and glideslope residuals. Terminal
  // accuracy is preserved by construction at every iterate.
  const polishIterations = config.polishIterations ?? 4000;
  if (polishIterations > 0) {
    const EEt = Array.from({ length: 6 }, (_, i) =>
      Array.from({ length: 6 }, (_, j) => affine.E[i].reduce((sum, value, k) => sum + value * affine.E[j][k], 0)),
    );
    const EEtInvCols: number[][] = [];
    for (let col = 0; col < 6; col++) {
      const basis = new Array<number>(6).fill(0);
      basis[col] = 1;
      EEtInvCols.push(solveSmall(EEt, basis) ?? new Array<number>(6).fill(0));
    }
    const EEtInv = Array.from({ length: 6 }, (_, i) => Array.from({ length: 6 }, (_, j) => EEtInvCols[j][i]));
    const projectE = (v: number[]): number[] => {
      const Ev = affine.E.map((row) => row.reduce((sum, value, j) => sum + value * v[j], 0));
      const mult = Array.from({ length: 6 }, (_, i) => EEtInv[i].reduce((sum, value, l) => sum + value * Ev[l], 0));
      return v.map((value, j) => value - affine.E.reduce((sum, row, i) => sum + row[j] * mult[i], 0));
    };
    const terminalMultiplier = Array.from({ length: 6 }, (_, i) =>
      EEtInv[i].reduce((sum, value, l) => sum + value * affine.bTerminal[l], 0),
    );
    const Up = new Array<number>(columns).fill(0);
    for (let j = 0; j < columns; j++) Up[j] = affine.E.reduce((sum, row, i) => sum + row[j] * terminalMultiplier[i], 0);
    const Z: number[][] = [];
    for (let j = 0; j < columns && Z.length < columns - 6; j++) {
      const basis = new Array<number>(columns).fill(0);
      basis[j] = 1;
      let v = projectE(basis);
      for (const z of Z) {
        const coefficient = z.reduce((sum, value, k) => sum + value * v[k], 0);
        v = v.map((value, k) => value - coefficient * z[k]);
      }
      v = projectE(v);
      const magnitude = Math.hypot(...v);
      if (magnitude > 1e-8) Z.push(v.map((value) => value / magnitude));
    }
    const w = Z.map((z) => z.reduce((sum, value, k) => sum + value * (U[k] - Up[k]), 0));
    const firstMoment = new Array<number>(w.length).fill(0);
    const secondMoment = new Array<number>(w.length).fill(0);
    const beta1 = 0.9;
    const beta2 = 0.999;
    let penalty = 10;
    let learningRate = 0.02;
    const polishCosTilt = Math.cos(((config.tiltDeg ?? 35) * Math.PI) / 180);
    const polishTan = Math.tan(((config.glideslopeFromVerticalDeg ?? 75) * Math.PI) / 180);
    const gsScale = 100; // normalise metres so the penalty matches the cone units
    for (let iteration = 0; iteration < polishIterations; iteration++) {
      const current = Up.map((value, j) => value + w.reduce((sum, weight, i) => sum + weight * Z[i][j], 0));
      const Xp = rolloutLanding(current, config, layout);
      const meritGradient = affine.c.slice();
      for (let k = 0; k < nodes; k++) {
        const mass = Math.exp(Math.max(Xp[7 * k + 6], Math.log(Math.max(config.dryMassKg, 1e-6))));
        const gMin = config.thrustMinN / mass;
        const gMax = config.thrustMaxN / mass;
        const u: Vec3 = [current[3 * k], current[3 * k + 1], current[3 * k + 2]];
        const gamma = current[3 * nodes + k];
        const magnitude = norm3(u);
        const unit: Vec3 = magnitude > 1e-12 ? [u[0] / magnitude, u[1] / magnitude, u[2] / magnitude] : [0, 0, 1];
        const hCone = Math.max(0, magnitude - gamma);
        const hLow = Math.max(0, gMin - gamma);
        const hHigh = Math.max(0, gamma - gMax);
        const hTilt = Math.max(0, gamma * polishCosTilt - u[2]);
        meritGradient[3 * k] += penalty * hCone * unit[0];
        meritGradient[3 * k + 1] += penalty * hCone * unit[1];
        meritGradient[3 * k + 2] += penalty * (hCone * unit[2] - hTilt);
        meritGradient[3 * nodes + k] += penalty * (-hCone - hLow + hHigh + hTilt * polishCosTilt);
        const xy = Math.hypot(Xp[7 * k], Xp[7 * k + 1]);
        const hGs = Math.max(0, xy - Xp[7 * k + 2] * polishTan) / gsScale;
        if (hGs > 0) {
          const inverse = 1 / Math.max(xy, 1e-9);
          const gradR: Vec3 = [
            (penalty * hGs * Xp[7 * k] * inverse) / gsScale,
            (penalty * hGs * Xp[7 * k + 1] * inverse) / gsScale,
            (-penalty * hGs * polishTan) / gsScale,
          ];
          for (let a = 0; a < 3; a++) {
            for (let j = 0; j < columns; j++) {
              meritGradient[j] += gradR[a] * affine.R[(3 * k + a) * columns + j] * POSITION_SCALE;
            }
          }
        }
      }
      const gradientW = Z.map((z) => z.reduce((sum, value, k) => sum + value * meritGradient[k], 0));
      const correction = 1 - beta1 ** (iteration + 1);
      const correction2 = 1 - beta2 ** (iteration + 1);
      for (let i = 0; i < w.length; i++) {
        firstMoment[i] = beta1 * firstMoment[i] + (1 - beta1) * gradientW[i];
        secondMoment[i] = beta2 * secondMoment[i] + (1 - beta2) * gradientW[i] * gradientW[i];
        w[i] -= (learningRate * (firstMoment[i] / correction)) / (Math.sqrt(secondMoment[i] / correction2) + 1e-8);
      }
      learningRate *= 0.999;
      if ((iteration + 1) % 250 === 0) penalty *= 2;
    }
    U = Up.map((value, j) => value + w.reduce((sum, weight, i) => sum + weight * Z[i][j], 0));
    X = rolloutLanding(U, config, layout);
  }

  let maxConeViolation = 0;
  let maxThrustViolationN = 0;
  let maxGlideslopeViolationM = 0;
  const cosTilt = Math.cos(((config.tiltDeg ?? 35) * Math.PI) / 180);
  for (let k = 0; k < nodes; k++) {
    const mass = Math.exp(X[7 * k + 6]);
    const u: Vec3 = [U[3 * k], U[3 * k + 1], U[3 * k + 2]];
    const gamma = U[3 * nodes + k];
    const magnitude = norm3(u);
    maxConeViolation = Math.max(
      maxConeViolation,
      magnitude - gamma,
      config.thrustMinN / mass - gamma,
      gamma - config.thrustMaxN / mass,
      gamma * cosTilt - u[2],
    );
    maxThrustViolationN = Math.max(
      maxThrustViolationN,
      (magnitude - gamma) * mass,
      config.thrustMinN - mass * gamma,
      mass * gamma - config.thrustMaxN,
      (gamma * cosTilt - u[2]) * mass,
    );
    const xy = Math.hypot(X[7 * k], X[7 * k + 1]);
    maxGlideslopeViolationM = Math.max(maxGlideslopeViolationM, xy - X[7 * k + 2] * tanTheta);
  }
  const terminalPositionErrorM = Math.hypot(X[7 * nodes], X[7 * nodes + 1], X[7 * nodes + 2]);
  const terminalVelocityMS = Math.hypot(X[7 * nodes + 3], X[7 * nodes + 4], X[7 * nodes + 5]);
  const finalMassKg = Math.exp(X[7 * nodes + 6]);
  const infeasibility: LandingInfeasibility[] = [];
  if (terminalPositionErrorM > (config.finalPositionToleranceM ?? 0.5)) infeasibility.push('terminal-position');
  if (terminalVelocityMS > (config.finalVelocityToleranceMS ?? 0.1)) infeasibility.push('terminal-velocity');
  if (maxConeViolation > 1e-3) infeasibility.push('thrust-cone');
  if (maxGlideslopeViolationM > 1e-3) infeasibility.push('glideslope');
  if (finalMassKg < config.dryMassKg) infeasibility.push('dry-mass');
  if (primalResidual > tolerance) infeasibility.push('admm-primal');
  if (dualResidual > tolerance) infeasibility.push('admm-dual');
  if (diverged) infeasibility.push('diverged');
  // ADMM residuals are diagnostics: a physically feasible iterate may still
  // have a dual residual above tolerance at the iteration cap.
  const feasible = !infeasibility.some((code) => code !== 'admm-primal' && code !== 'admm-dual');
  return {
    timeOfFlightS,
    nodes,
    dt: layout.dt,
    X,
    U,
    iterations,
    primalResidual,
    dualResidual,
    propellantKg: initialMass - finalMassKg,
    maxConeViolation,
    maxThrustViolationN,
    maxGlideslopeViolationM,
    terminalPositionErrorM,
    terminalVelocityMS,
    finalMassKg,
    feasible,
    infeasibility,
    diverged,
    warmStart: {
      U: U.slice(),
      W: W.slice(),
      Rcopy: Array.from(Rcopy),
      lambdaC: lambdaC.slice(),
      lambdaR: Array.from(lambdaR),
    },
  };
}

/** Convert the raw fixed-time iterate into the display/contract node list. */
export function landingNodesFromFixedTime(result: FixedTimeResult, config: LunarLandingConfig): LandingNode[] {
  const { nodes, dt, X, U } = result;
  const tanTheta = Math.tan(((config.glideslopeFromVerticalDeg ?? 75) * Math.PI) / 180);
  const list: LandingNode[] = [];
  for (let k = 0; k < nodes; k++) {
    const mass = Math.exp(X[7 * k + 6]);
    const thrust: Vec3 = [mass * U[3 * k], mass * U[3 * k + 1], mass * U[3 * k + 2]];
    const magnitude = norm3(thrust);
    list.push({
      tS: k * dt,
      positionM: [X[7 * k], X[7 * k + 1], X[7 * k + 2]],
      velocityMS: [X[7 * k + 3], X[7 * k + 4], X[7 * k + 5]],
      massKg: mass,
      thrustN: thrust,
      thrustMagnitudeN: magnitude,
      throttle: clamp((magnitude - config.thrustMinN) / Math.max(config.thrustMaxN - config.thrustMinN, 1e-9), 0, 1),
      glideslopeSlackM: X[7 * k + 2] * tanTheta - Math.hypot(X[7 * k], X[7 * k + 1]),
    });
  }
  const last = 7 * nodes;
  list.push({
    tS: result.timeOfFlightS,
    positionM: [X[last], X[last + 1], X[last + 2]],
    velocityMS: [X[last + 3], X[last + 4], X[last + 5]],
    massKg: Math.exp(X[last + 6]),
    thrustN: [0, 0, 0],
    thrustMagnitudeN: 0,
    throttle: 0,
    glideslopeSlackM: X[last + 2] * tanTheta - Math.hypot(X[last], X[last + 1]),
  });
  return list;
}

function toSolution(result: FixedTimeResult, config: LunarLandingConfig, converged: boolean): LandingSolution {
  return {
    nodes: landingNodesFromFixedTime(result, config),
    timeOfFlightS: result.timeOfFlightS,
    propellantKg: result.propellantKg,
    terminalPositionErrorM: result.terminalPositionErrorM,
    terminalVelocityMS: result.terminalVelocityMS,
    maxGlideslopeViolationM: result.maxGlideslopeViolationM,
    maxThrustViolationN: result.maxThrustViolationN,
    maxConeViolation: result.maxConeViolation,
    admmIterations: result.iterations,
    primalResidual: result.primalResidual,
    dualResidual: result.dualResidual,
    converged,
    infeasibility: result.infeasibility,
  };
}

/** Bisection on time of flight: keep the shortest feasible descent. */
export function solveLunarLanding(config: LunarLandingConfig): LandingSolution {
  let lo = config.timeOfFlightMinS ?? 120;
  let hi = config.timeOfFlightMaxS ?? 900;
  if (!(hi > lo)) throw new Error('lunar-landing: time-of-flight bracket must be increasing');
  let best = solveLunarLandingFixedTime(config, hi);
  if (!best.feasible) return toSolution(best, config, false);
  const steps = config.bisectionSteps ?? 10;
  for (let step = 0; step < steps && hi - lo > 1e-2 * hi; step++) {
    const mid = 0.5 * (lo + hi);
    const trial = solveLunarLandingFixedTime(config, mid, best.warmStart);
    if (trial.feasible) {
      hi = mid;
      best = trial;
    } else {
      lo = mid;
    }
  }
  return toSolution(best, config, true);
}
