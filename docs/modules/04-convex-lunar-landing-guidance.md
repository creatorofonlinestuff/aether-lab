# 04 · Convex Lunar Landing Guidance

> **Status: shipped.** TypeScript: `src/sim/lunarLandingGnc.ts` (ADMM core,
> feasibility polish, TOF bisection) with `src/sim/__tests__/lunarLandingGnc.test.ts`.
> Parity cores: `api/py/lunar_landing.py` and `rust-orbital/src/lib.rs`, verified
> against `shared/astro-vectors.json` at `1e-9`. Dispersion:
> `src/sim/monteCarloDispersion.ts` and `internal/dispersion/montecarlo.go`.
> The listing in §4.1 is the blueprint form of the algorithm; the runtime file
> adds the null-space feasibility polish described in §5.

## 1. Purpose & Aerospace Problem Solved

A powered descent from a lunar transfer orbit to a pinpoint south-pole landing
must answer: *given a thrust-limited, mass-depleting vehicle, what thrust
history reaches the pad with zero velocity while respecting a glideslope, a
thrust cone and propellant limits?*

The direct problem is nonconvex because thrust magnitude has both a lower and
an upper bound and the mass appears in the acceleration. Acikmese & Ploen
(2007) showed that the **lossless convexification (LCvx)** relaxation replaces
the nonconvex lower bound by a slack variable `Gamma`, solves the resulting
second-order-cone program (SOCP), and recovers the exact original solution when
the relaxed optimum satisfies the lower bound. The remaining engineering
problem is *solving the SOCP reliably in embedded JavaScript* without an
external interior-point solver.

This blueprint uses **Projected ADMM**:

- the linear dynamics and terminal equality are eliminated into an
  equality-constrained quadratic program (KKT system solved by a Cholesky
  factor computed once per time of flight);
- the non-smooth constraints (thrust cone, tilt cone, mass-dependent thrust
  box, glideslope cone) are decoupled copies projected exactly;
- an outer **bisection over time of flight** finds the shortest feasible
  descent.

The result is a deterministic, library-free solver with explicit numerical
guards, plus a Monte Carlo dispersion stage that quantifies arrival
ellipsoids.

## 2. Architecture & Data Flow Diagram

```
  LunarLandingConfig
  (r0, v0, m0, Tmin, Tmax, Isp, glideslope, tilt, N=40)
            │
            ▼
  ┌──────────────────────────── bisection on tf ────────────────────────────┐
  │  lo = tf_min                                            hi = tf_max     │
  │  while (hi - lo) > tol:                                                  │
  │      mid = (lo + hi) / 2                                                 │
  │      result = solveFixedTime(mid)                                        │
  │      if feasible: hi = mid  else: lo = mid                               │
  └──────────────────────────────────┬──────────────────────────────────────┘
                                     ▼
  solveFixedTime(tf):
    layout: dt = tf/N, alpha = 1/(Isp g0), cols = 4N
    affine rollout:  X = Phi U + d      (X in R^{7(N+1)})
    KKT factor:      H = rho_c I + rho_r R^T R  (Cholesky once)
    ┌──────────────────── ADMM iterations (150) ────────────────────┐
    │ U  ← argmin  c^T U + penalties,  s.t. E U = b_terminal          │
    │     (pre-factored Cholesky + 6x6 Schur complement)              │
    │ W  ← Proj_thrust-cone(U + lambda_c)      per node, mass m_k     │
    │ Rc ← Proj_glideslope(R U + d_R + lambda_r) per node             │
    │ lambda_c += U - W;  lambda_r += R U + d_R - Rc                  │
    │ stop when ||primal|| < tol and ||dual|| < tol                   │
    └────────────────────────────────────────────────────────────────┘
                                     │
              ┌──────────────────────┴───────────────────────┐
              ▼                                              ▼
      LandingNode[] (r, v, m, T, throttle)          convergence metrics
              │                                      (terminal error, cone
              ▼                                       and glideslope slack)
      LANDING / SEP tab in Cislunar Mission Control
              │
              ▼
      runDispersion (shipped) ──▶ 1σ/3σ arrival ellipses
```

## 3. Public Contracts, Governing Equations & `1e-9` Parity Rules

### 3.1 Contracts

```ts
export interface LunarLandingConfig {
  initialState: { positionM: Vec3; velocityMS: Vec3; massKg: number };
  dryMassKg: number;
  thrustMaxN: number;
  thrustMinN: number;
  ispS: number;
  gravityMS2?: number;                 // default 1.625 (lunar south pole)
  glideslopeFromVerticalDeg?: number;  // default 75
  tiltDeg?: number;                    // default 35
  nodes?: number;                     // default 40
  finalPositionToleranceM?: number;    // default 0.5
  finalVelocityToleranceMS?: number;   // default 0.1
  timeOfFlightMinS?: number;
  timeOfFlightMaxS?: number;
  admmIterations?: number;            // default 150
  admmTolerance?: number;             // default 1e-3
  rhoControl?: number;               // default 1
  rhoPosition?: number;              // default 1e-4
}

export interface LandingNode {
  tS: number;
  positionM: Vec3;
  velocityMS: Vec3;
  massKg: number;
  thrustN: Vec3;
  thrustMagnitudeN: number;
  throttle: number;          // 0 at Tmin, 1 at Tmax
  glideslopeSlackM: number;   // r_z tan(theta) - ||r_xy||, positive inside
}

export interface LandingSolution {
  nodes: LandingNode[];
  timeOfFlightS: number;
  propellantKg: number;
  terminalPositionErrorM: number;
  terminalVelocityMS: number;
  maxGlideslopeViolationM: number;
  maxThrustViolationN: number;
  admmIterations: number;
  converged: boolean;
}
```

**Units:** metres, seconds, kilograms, newtons. `u` is acceleration
(`m/s^2`), `Gamma` is its magnitude, `z = ln(m/kg)`.

### 3.2 Discretisation (zero-order hold, `N = 40`)

\[
\mathbf r_{k+1}=\mathbf r_k+\mathbf v_k\Delta t+\tfrac12\left(\mathbf g+\mathbf u_k\right)\Delta t^2,
\]

\[
\mathbf v_{k+1}=\mathbf v_k+\left(\mathbf g+\mathbf u_k\right)\Delta t,
\qquad
z_{k+1}=z_k-\alpha\Gamma_k\Delta t,\quad
\alpha=\frac{1}{I_{sp}g_0}.
\]

With `g = [0,0,-1.625] m/s²`, `m_k = exp(z_k)` and `T_k = m_k Gamma_k`.

### 3.3 Constraints

Terminal pinpoint (hard in the QP):

\[
\mathbf r_N=\mathbf 0,\qquad \mathbf v_N=\mathbf 0,
\]

with a soft-touchdown acceptance of `||v_N|| < 0.1 m/s` and
`||r_N|| < 0.5 m`.

Thrust magnitude, mass-dependent box, and tilt cone:

\[
\frac{T_{\min}}{m_k}\le \Gamma_k\le \frac{T_{\max}}{m_k},
\qquad
\lVert\mathbf u_k\rVert\le\Gamma_k,
\qquad
u_{k,z}\ge \Gamma_k\cos\theta_{\text{tilt}} .
\]

Glideslope cone (`theta` measured from the local vertical):

\[
\lVert \mathbf r_{k,xy}\rVert \le r_{k,z}\tan\theta_{\text{gs}},
\qquad r_{k,z}\ge 0.
\]

Dry-mass floor: `exp(z_N) >= m_dry`.

Objective: minimise propellant, which is monotone in

\[
J=\sum_{k=0}^{N-1}\Gamma_k\Delta t
\quad\Longleftrightarrow\quad
m_N=m_0\exp\!\left(-\alpha J\right).
\]

### 3.4 Lossless convexification

The nonconvex constraint is the *lower* thrust bound. LCvx solves the relaxed
problem with `||u_k|| <= Gamma_k` and a box on `Gamma_k`, then relies on the
theorem (Acikmese & Ploen 2007; Blackmore, Acikmese & Carson 2010) that the
relaxed optimum satisfies `||u_k|| = Gamma_k` at every node under the standard
assumptions (nonzero minimum thrust is handled by the slack, pointing
constraint, terminal constraints). The reference solver therefore optimises
over the convex feasible set and reports the residual `max_k(||u_k||-Gamma_k)`
as a losslessness certificate.

### 3.5 ADMM splitting

Eliminate the state: `X = Phi U + d`, where
`U = [u_0..u_{N-1}, Gamma_0..Gamma_{N-1}]` is `4N`-dimensional. Introduce
copies `W` (thrust cone) and `Rc` (glideslope positions):

\[
\min_U\; c^TU
+\frac{\rho_c}{2}\lVert U-W+\lambda_c\rVert^2
+\frac{\rho_r}{2}\lVert R U+d_R-Rc+\lambda_r\rVert^2
\quad\text{s.t.}\quad EU=b .
\]

The `U`-update is the equality-constrained QP

\[
\begin{bmatrix}H & E^T\\ E & 0\end{bmatrix}
\begin{bmatrix}U\\ \nu\end{bmatrix}
=
\begin{bmatrix}-c+\rho_c(W-\lambda_c)+\rho_r R^T(Rc-d_R-\lambda_r)\\ b\end{bmatrix},
\qquad
H=\rho_c I+\rho_r R^TR .
\]

`H` is constant for a given `tf` and penalty pair, so its Cholesky factor,
`H^{-1}E^T` and the 6×6 Schur complement are computed **once**; each ADMM
iteration is one triangular solve plus the projections. The projections are
exact:

- **Thrust cap** `{||u|| <= Gamma, u_z >= Gamma cos theta}`: project onto the
  spherical cap (plane point if it remains inside the disk, otherwise the
  boundary circle), then intersect with the mass box by clamping `Gamma`.
- **Glideslope** `{||r_xy|| <= r_z tan theta}`: scale `y = r_z tan theta`,
  project onto the standard ice-cream cone, and unscale.

### 3.6 Parity rules

- **P2:** `LandingNode` fields must agree across TS/Rust/Python within
  `1e-9 * max(1, |value|)` for a fixed `tf` and fixed iteration count.
- **P1 (ADMM iteration count):** the stopping decision is discrete. Compare
  the final `U` at a fixed iteration cap, never the number of iterations.
- **P1 (codec):** the links/DOP packet is Elias-Fano encoded, so parity is
  byte-exact (see blueprint 05).
- **Angles (P3):** glideslope and tilt are compared in radians after wrapping.
- **Monte Carlo:** arrival ellipses are random variables. Compare the golden
  fixture at `1e-9` for a fixed seed, and compare physical checks
  (containment fraction) statistically.

## 4. Core Reference Implementation Code

### 4.1 Complete TypeScript reference (`src/sim/lunarLandingGnc.ts`; runtime adds the polish stage)

```ts
/**
 * Powered-descent guidance for a lunar south-pole landing.
 *
 * Convex relaxation (LCvx): the nonconvex lower thrust bound is represented by
 * a slack Gamma, the state is eliminated into an affine map of the control,
 * and projected ADMM alternates between an equality-constrained QP and exact
 * projections onto the thrust cap and glideslope cone. An outer bisection
 * finds the shortest feasible time of flight.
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

export interface LandingSolution {
  nodes: LandingNode[];
  timeOfFlightS: number;
  propellantKg: number;
  terminalPositionErrorM: number;
  terminalVelocityMS: number;
  maxGlideslopeViolationM: number;
  maxThrustViolationN: number;
  admmIterations: number;
  converged: boolean;
}

const G0 = 9.80665;
const clamp = (value: number, lo: number, hi: number): number => Math.min(hi, Math.max(lo, value));
const norm3 = (v: Vec3): number => Math.hypot(v[0], v[1], v[2]);

// ----------------------------- dense linalg -------------------------------

function cholesky(A: number[][]): number[][] | null {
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

function choleskySolve(L: number[][], b: number[]): number[] {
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

/** State [r(3), v(3), z] at every node for a control sequence U = [u(3N), Gamma(N)]. */
function rollout(U: number[], config: LunarLandingConfig, layout: Layout): number[] {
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
  Phi: Float64Array;   // rows x columns
  d: Float64Array;     // rows
  R: Float64Array;     // 3N x columns (positions at nodes 0..N-1)
  dR: Float64Array;    // 3N
  E: number[][];       // 6 x columns (terminal position + velocity)
  bTerminal: number[];
  c: number[];         // objective coefficients
}

function buildAffine(config: LunarLandingConfig, layout: Layout): AffineModel {
  const { nodes, columns, rows } = layout;
  const zero = new Array<number>(columns).fill(0);
  const d = Float64Array.from(rollout(zero, config, layout));
  const Phi = new Float64Array(rows * columns);
  for (let j = 0; j < columns; j++) {
    const basis = new Array<number>(columns).fill(0);
    basis[j] = 1;
    const X = rollout(basis, config, layout);
    for (let i = 0; i < rows; i++) Phi[i * columns + j] = X[i] - d[i];
  }
  const R = new Float64Array(3 * nodes * columns);
  const dR = new Float64Array(3 * nodes);
  for (let k = 0; k < nodes; k++) {
    for (let a = 0; a < 3; a++) {
      dR[3 * k + a] = d[7 * k + a];
      for (let j = 0; j < columns; j++) R[(3 * k + a) * columns + j] = Phi[(7 * k + a) * columns + j];
    }
  }
  const E = Array.from({ length: 6 }, (_, i) => {
    const row = new Array<number>(columns).fill(0);
    for (let j = 0; j < columns; j++) row[j] = Phi[(7 * nodes + i) * columns + j];
    return row;
  });
  const bTerminal = Array.from({ length: 6 }, (_, i) => -d[7 * nodes + i]);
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

interface ThrustSetPoint {
  u: Vec3;
  gamma: number;
}

/** Thrust cap intersected with the mass-dependent box Tmin/m <= Gamma <= Tmax/m. */
export function projectThrustSet(u: Vec3, gamma: number, z: number, config: LunarLandingConfig): ThrustSetPoint {
  const mass = Math.exp(z);
  const gMin = config.thrustMinN / mass;
  const gMax = config.thrustMaxN / mass;
  const g = clamp(gamma, gMin, gMax);
  const cosTilt = Math.cos(((config.tiltDeg ?? 35) * Math.PI) / 180);
  return { u: projectThrustCap(u, g, cosTilt), gamma: g };
}

// ------------------------------- ADMM --------------------------------------

interface FixedTimeResult {
  timeOfFlightS: number;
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
  feasible: boolean;
}

function solveFixedTime(config: LunarLandingConfig, timeOfFlightS: number): FixedTimeResult {
  const layout = layoutOf(config, timeOfFlightS);
  const affine = buildAffine(config, layout);
  const { nodes, columns } = layout;
  const rhoControl = config.rhoControl ?? 1;
  const rhoPosition = config.rhoPosition ?? 1e-4;

  // H = rho_c I + rho_r R^T R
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
  // H^-1 E^T: column `col` is H^-1 (row `col` of E)^T.
  const HinvEt: number[][] = Array.from({ length: columns }, () => new Array<number>(6).fill(0));
  for (let col = 0; col < 6; col++) {
    const solution = choleskySolve(L, affine.E[col]);
    for (let i = 0; i < columns; i++) HinvEt[i][col] = solution[i];
  }
  const S = Array.from({ length: 6 }, (_, i) =>
    Array.from({ length: 6 }, (_, j) => affine.E[i].reduce((sum, value, k) => sum + value * HinvEt[k][j], 0)),
  );

  const initialMass = config.initialState.massKg;
  const gMin0 = config.thrustMinN / initialMass;
  const gMax0 = config.thrustMaxN / initialMass;
  let U = new Array<number>(columns).fill(0);
  for (let k = 0; k < nodes; k++) U[3 * nodes + k] = 0.5 * (gMin0 + gMax0);
  let W = U.slice();
  let X = rollout(U, config, layout);
  let Rcopy = new Float64Array(3 * nodes);
  for (let k = 0; k < nodes; k++) {
    for (let a = 0; a < 3; a++) {
      let sum = affine.dR[3 * k + a];
      for (let j = 0; j < columns; j++) sum += affine.R[(3 * k + a) * columns + j] * U[j];
      Rcopy[3 * k + a] = sum;
    }
  }
  let lambdaC = new Array<number>(columns).fill(0);
  let lambdaR = new Float64Array(3 * nodes);
  const tanTheta = Math.tan(((config.glideslopeFromVerticalDeg ?? 75) * Math.PI) / 180);
  const maxIterations = config.admmIterations ?? 150;
  const tolerance = config.admmTolerance ?? 1e-3;
  let primalResidual = Infinity;
  let dualResidual = Infinity;
  let iterations = 0;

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
    const eta = affine.E.map((row) => row.reduce((sum, value, j) => sum + value * U0[j], 0));
    const nu = solveSmall(S, eta.map((value, i) => value - affine.bTerminal[i]));
    if (!nu) break;
    const nextU = U0.map((value, j) => value - HinvEt[j].reduce((sum, column, i) => sum + column * nu[i], 0));

    const Wprev = W.slice();
    const Rprev = Float64Array.from(Rcopy);
    const nextX = rollout(nextU, config, layout);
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
      const projected = projectGlideslope(
        [RU[3 * k] + lambdaR[3 * k], RU[3 * k + 1] + lambdaR[3 * k + 1], RU[3 * k + 2] + lambdaR[3 * k + 2]],
        tanTheta,
      );
      Rcopy[3 * k] = projected[0];
      Rcopy[3 * k + 1] = projected[1];
      Rcopy[3 * k + 2] = projected[2];
    }
    for (let j = 0; j < columns; j++) lambdaC[j] += nextU[j] - W[j];
    for (let i = 0; i < 3 * nodes; i++) lambdaR[i] += RU[i] - Rcopy[i];

    let controlResidual = 0;
    let positionResidual = 0;
    for (let j = 0; j < columns; j++) controlResidual = Math.max(controlResidual, Math.abs(nextU[j] - W[j]));
    for (let i = 0; i < 3 * nodes; i++) positionResidual = Math.max(positionResidual, Math.abs(RU[i] - Rcopy[i]));
    let controlDual = 0;
    let positionDual = 0;
    for (let j = 0; j < columns; j++) controlDual = Math.max(controlDual, Math.abs(W[j] - Wprev[j]));
    for (let i = 0; i < 3 * nodes; i++) positionDual = Math.max(positionDual, Math.abs(Rcopy[i] - Rprev[i]));
    primalResidual = Math.max(controlResidual, positionResidual);
    dualResidual = Math.max(rhoControl * controlDual, rhoPosition * positionDual);
    U = nextU;
    X = nextX;
    if (primalResidual < tolerance && dualResidual < tolerance) {
      iterations++;
      break;
    }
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
    // The same residuals expressed in newtons for the UI contract.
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
  const finalMass = Math.exp(X[7 * nodes + 6]);
  const feasible =
    maxConeViolation <= 1e-3 &&
    maxGlideslopeViolationM <= 1e-3 &&
    terminalPositionErrorM <= (config.finalPositionToleranceM ?? 0.5) &&
    terminalVelocityMS <= (config.finalVelocityToleranceMS ?? 0.1) &&
    finalMass >= config.dryMassKg;
  return {
    timeOfFlightS,
    X,
    U,
    iterations,
    primalResidual,
    dualResidual,
    propellantKg: initialMass - finalMass,
    maxConeViolation,
    maxThrustViolationN,
    maxGlideslopeViolationM,
    terminalPositionErrorM,
    terminalVelocityMS,
    feasible,
  };
}

// ------------------------------- public ------------------------------------

function toSolution(result: FixedTimeResult, config: LunarLandingConfig, converged: boolean): LandingSolution {
  const nodes = layoutOf(config, result.timeOfFlightS).nodes;
  const dt = result.timeOfFlightS / nodes;
  const tanTheta = Math.tan(((config.glideslopeFromVerticalDeg ?? 75) * Math.PI) / 180);
  const list: LandingNode[] = [];
  for (let k = 0; k < nodes; k++) {
    const mass = Math.exp(result.X[7 * k + 6]);
    const thrust: Vec3 = [mass * result.U[3 * k], mass * result.U[3 * k + 1], mass * result.U[3 * k + 2]];
    const magnitude = norm3(thrust);
    list.push({
      tS: k * dt,
      positionM: [result.X[7 * k], result.X[7 * k + 1], result.X[7 * k + 2]],
      velocityMS: [result.X[7 * k + 3], result.X[7 * k + 4], result.X[7 * k + 5]],
      massKg: mass,
      thrustN: thrust,
      thrustMagnitudeN: magnitude,
      throttle: clamp((magnitude - config.thrustMinN) / Math.max(config.thrustMaxN - config.thrustMinN, 1e-9), 0, 1),
      glideslopeSlackM: result.X[7 * k + 2] * tanTheta - Math.hypot(result.X[7 * k], result.X[7 * k + 1]),
    });
  }
  const last = 7 * nodes;
  list.push({
    tS: result.timeOfFlightS,
    positionM: [result.X[last], result.X[last + 1], result.X[last + 2]],
    velocityMS: [result.X[last + 3], result.X[last + 4], result.X[last + 5]],
    massKg: Math.exp(result.X[last + 6]),
    thrustN: [0, 0, 0],
    thrustMagnitudeN: 0,
    throttle: 0,
    glideslopeSlackM: result.X[last + 2] * tanTheta - Math.hypot(result.X[last], result.X[last + 1]),
  });
  return {
    nodes: list,
    timeOfFlightS: result.timeOfFlightS,
    propellantKg: result.propellantKg,
    terminalPositionErrorM: result.terminalPositionErrorM,
    terminalVelocityMS: result.terminalVelocityMS,
    maxGlideslopeViolationM: result.maxGlideslopeViolationM,
    maxThrustViolationN: result.maxThrustViolationN,
    admmIterations: result.iterations,
    converged,
  };
}

/** Bisection on time of flight: keep the shortest feasible descent. */
export function solveLunarLanding(config: LunarLandingConfig): LandingSolution {
  let lo = config.timeOfFlightMinS ?? 120;
  let hi = config.timeOfFlightMaxS ?? 900;
  if (!(hi > lo)) throw new Error('lunar-landing: time-of-flight bracket must be increasing');
  let best = solveFixedTime(config, hi);
  if (!best.feasible) return toSolution(best, config, false);
  for (let step = 0; step < 12 && hi - lo > 1e-2 * hi; step++) {
    const mid = 0.5 * (lo + hi);
    const trial = solveFixedTime(config, mid);
    if (trial.feasible) {
      hi = mid;
      best = trial;
    } else {
      lo = mid;
    }
  }
  return toSolution(best, config, true);
}
```

### 4.2 Python parity: projection and comparison

```python
# api/py/lunar_landing.py (parity surface)
import math


def project_glideslope(r, tan_theta):
    slope = max(tan_theta, 1e-9)
    xy = math.hypot(r[0], r[1])
    y = r[2] * slope
    if xy <= y and y >= 0:
        return list(r)
    if y <= -xy:
        return [0.0, 0.0, 0.0]
    t = 0.5 * (xy + y)
    scale = t / max(xy, 1e-12)
    return [r[0] * scale, r[1] * scale, t / slope]


def parity(ts, py, tol=1e-9):
    return all(abs(a - b) <= tol * max(1.0, abs(a), abs(b)) for a, b in zip(ts, py))
```

### 4.3 Rust parity: thrust-cap projection

```rust
// rust-orbital/src/lib.rs (parity surface)
pub fn project_thrust_cap(u: [f64; 3], gamma: f64, cos_tilt: f64) -> [f64; 3] {
    let g = gamma.max(0.0);
    let c = cos_tilt.clamp(-1.0, 1.0);
    let n = (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt();
    if n <= g && u[2] >= c * g {
        return u;
    }
    let xy = (u[0] * u[0] + u[1] * u[1]).sqrt();
    let radius = g * (1.0 - c * c).max(0.0).sqrt();
    let circle = || {
        let s = radius / xy.max(1e-12);
        [u[0] * s, u[1] * s, c * g]
    };
    if u[2] < c * g {
        return if xy <= radius { [u[0], u[1], c * g] } else { circle() };
    }
    let s = g / n.max(1e-12);
    let scaled = [u[0] * s, u[1] * s, u[2] * s];
    if scaled[2] >= c * g { scaled } else { circle() }
}
```

### 4.4 Acceptance test skeleton (blueprint invariants)

```ts
// src/sim/__tests__/lunarLandingGnc.test.ts
import { describe, expect, it } from 'vitest';
import { solveLunarLanding, type LunarLandingConfig } from '../lunarLandingGnc';

const CONFIG: LunarLandingConfig = {
  initialState: { positionM: [6000, 3000, 2200], velocityMS: [-45, -25, -30], massKg: 1500 },
  dryMassKg: 700,
  thrustMaxN: 16000,
  thrustMinN: 4000,
  ispS: 311,
  nodes: 40,
  timeOfFlightMinS: 120,
  timeOfFlightMaxS: 900,
};

describe('lunar landing guidance', () => {
  it('pinpoints the pad and nulls the touchdown velocity', () => {
    const solution = solveLunarLanding(CONFIG);
    expect(solution.converged).toBe(true);
    expect(solution.terminalPositionErrorM).toBeLessThan(0.5);
    expect(solution.terminalVelocityMS).toBeLessThan(0.1);
  });

  it('never violates thrust, tilt or glideslope bounds', () => {
    const solution = solveLunarLanding(CONFIG);
    expect(solution.maxThrustViolationN).toBeLessThan(1e-3);
    expect(solution.maxGlideslopeViolationM).toBeLessThan(1e-3);
    for (const node of solution.nodes.slice(0, -1)) {
      expect(node.thrustMagnitudeN).toBeGreaterThanOrEqual(CONFIG.thrustMinN - 1e-6);
      expect(node.thrustMagnitudeN).toBeLessThanOrEqual(CONFIG.thrustMaxN + 1e-6);
      expect(node.massKg).toBeGreaterThanOrEqual(CONFIG.dryMassKg);
      expect(node.glideslopeSlackM).toBeGreaterThanOrEqual(-1e-3);
    }
  });

  it('is deterministic', () => {
    const a = solveLunarLanding(CONFIG);
    const b = solveLunarLanding(CONFIG);
    expect(a.propellantKg).toBe(b.propellantKg);
    expect(a.admmIterations).toBe(b.admmIterations);
  });
});
```

### 4.5 Shipped dispersion Monte Carlo

The arrival-ellipse machinery already exists and is the dispersion half of this
blueprint:

```ts
// src/sim/monteCarloDispersion.ts
export function ellipseFromCovariance(covariance: number[][], projected: Float64Array, sigma: number): DispersionEllipse {
  const c11 = covariance[0][0];
  const c22 = covariance[1][1];
  const c12 = covariance[0][1];
  const mean = (c11 + c22) / 2;
  const radius = Math.hypot((c11 - c22) / 2, c12);
  const lambdaMajor = Math.max(mean + radius, 0);
  const lambdaMinor = Math.max(mean - radius, 0);
  const angleRad = 0.5 * Math.atan2(2 * c12, c11 - c22);
  // count samples inside the k-sigma ellipse by Mahalanobis distance
  return { semiMajorKm: sigma * Math.sqrt(lambdaMajor), semiMinorKm: sigma * Math.sqrt(lambdaMinor), angleRad, containedFraction };
}
```

The 32-bit LCG and RK4 are deliberately integer/float reproducible so that
`internal/dispersion/montecarlo.go` matches the TypeScript exactly.

## 5. Failure Modes, Numerical Bounds & Test Invariants

| Failure mode | Mechanism | Guard / bound | Acceptance invariant |
| --- | --- | --- | --- |
| ADMM stalls | Penalty mismatch between control (`m/s²`) and position (`m`) | Separate `rhoControl`, `rhoPosition`; 150-iteration cap | `primalResidual < 1e-3` and `dualResidual < 1e-3`, or explicit `converged=false` |
| Infeasible TOF | Too little time to brake | Bisection brackets feasibility; `hi` starts feasible | `converged=true` only when the final fixed-time solve is feasible |
| Pad miss | Terminal equality not eliminated correctly | Hard `E U = b` in the KKT system | `terminalPositionErrorM < 0.5` |
| Hard touchdown | Terminal velocity equality | Hard `v_N = 0` | `terminalVelocityMS < 0.1` |
| Thrust over/under | Mass-dependent box ignored | `Gamma` clamped to `Tmin/m..Tmax/m` each projection | `maxThrustViolationN < 1e-3` |
| Tilt violation | Cap projection wrong | Exact spherical-cap projection | `u_z >= Gamma cos(theta_tilt) - 1e-9` |
| Glideslope violation | Cone copy not projected | Ice-cream-cone projection | `maxGlideslopeViolationM < 1e-3` |
| Negative mass | Unchecked `z_N` | Dry-mass floor in feasibility | `massKg >= dryMassKg` at every node |
| KKT not PD | Duplicate/degenerate rows | Cholesky failure is explicit | Throws `lunar-landing: KKT matrix is not positive definite` |
| Non-determinism | Hidden RNG or unordered iteration | Fixed loops, no RNG | Two runs return identical `propellantKg` and `admmIterations` |
| Losslessness unproven | Relaxed optimum has `||u|| < Gamma` | Report the certificate | `max_k(||u_k|| - Gamma_k) < 1e-3` |
| Dispersion fixture drift | Different PRNG or rounding | 32-bit LCG, exact sample order | Go golden parity at `1e-9` for ellipse axes, `1e-8` for positions |

## 6. 6-DOF coupled descent with terrain-hazard avoidance (shipped)

> **Status: shipped.** `src/sim/poweredDescent6dof.ts` (dual-quaternion pose
> algebra, Euler rigid-body plant, hazard map, trust-region SCvx), UI
> `src/components/LandingSepPanel.tsx`, parity kernels in
> `api/py/descent_6dof.py`, `rust-orbital/src/lib.rs` and
> `internal/descent6dof/`, golden fixture `shared/descent6dof-vectors.json`.

### 6.1 Why a second layer on top of LCvx

The LCvx solver is a 3-DOF point-mass guidance law: it knows thrust, mass and
a glideslope, but not which way the vehicle points, how fast it can rotate, how
much RCS torque it can spend, or that a boulder field sits across the nominal
path. The 6-DOF layer keeps the convex solution as its seed and adds:

- a rigid-body attitude with inertia and gyroscopic coupling;
- a thrust vector that can only act along the body axis (plus a gimbal);
- actuator limits: thrust box, gimbal envelope, tilt envelope, angular-rate
  limit, RCS torque limit;
- propellant slosh with passive baffle damping and an active RCS damper;
- a LiDAR/DEM hazard map of keep-out cylinders and cones.

### 6.2 Plant model (18 states)

```text
x = [ r(3) v(3) q(4) omega(3) m s(2) sdot(2) ]     18 states
c = [ u(3) Gamma tau_rcs(3) ]                       7 controls
```

- Translation `vdot = R(q) u + g`, `rdot = v`, `mdot = -m Gamma / (Isp g0)`.
- Euler rigid body
  `J omegadot + omega x (J omega) = r_gimbal x T + tau_rcs + tau_slosh`,
  with `T = m u` and `r_gimbal = [0, 0, -lever]`.
- Slosh oscillator `sddot + 2 zeta omega_s sdot + omega_s^2 s = -a_body,xy`
  with spring force `k_s s` feeding back into the attitude torque and an
  active damping torque `-k_d sdot`.
- Integration: classical RK4 with quaternion renormalization, a dry-mass floor
  and a rate guard. The slosh oscillator is **not** integrated with RK4: at
  guidance step sizes `h omega_s >> 1`, RK4 is unconditionally unstable for the
  oscillator. It uses the exact ZOH solution
  `x(h) = x_ss + exp(M h)(x0 - x_ss)` instead, which is stable for any `h`.

### 6.3 Multi-rate attitude loop

Guidance nodes are tens of seconds apart; the attitude loop must settle in
seconds. The descent plant therefore runs a fast inner loop at every
integration substep (default `h = 0.5 s`):

1. resolve the desired inertial thrust into the body frame with the current
   (or substep-midpoint) attitude;
2. slew body z toward the thrust direction with a bounded rate command;
3. allocate the RCS torque from the Euler equation
   `tau = J (omega_cmd - omega)/h + omega x J omega - r_gimbal x T - tau_slosh`,
   clamped to the RCS limit;
4. clamp the engine deflection to the gimbal envelope.

The guidance itself is a trust-region SCvx over the translational state
`[r, v, ln m]` with control `[thrust(3N), Gamma(N)]`, which is the same affine
ZOH structure as the LCvx solver. The attitude is slaved to the thrust
direction, and its limits are evaluated on the integrated 6-DOF trajectory.

### 6.4 Terrain hazard map and successive convexification

```ts
export type TerrainHazard =
  | { kind: 'cylinder'; centerXy: [number, number]; radiusM: number; topM: number }
  | { kind: 'cone'; centerXy: [number, number]; baseRadiusM: number; heightM: number; slope: number };

export function hazardClearanceM(position: Vec3, hazard: TerrainHazard): number;
export function projectHazards(position: Vec3, hazards: TerrainHazard[], marginM: number): Vec3;
```

The keep-out condition `|| r_xy - c || >= R` is non-convex. At each SCvx
iteration it is linearized at the reference point as the half-space
`n^T (r - c) >= R` with `n = (r_ref - c) / ||r_ref - c||` (the outer
approximation, i.e. conservative), and the convex subproblem includes:
thrust cap `||u|| <= Gamma`, tilt cone `u_z >= Gamma cos(theta_max)`,
mass-dependent thrust box, glideslope cone, hazard half-spaces, a position
trust region and a proximity term on the control step.

The subproblem is solved as a penalty-SCvx: the terminal pinpoint equality is
handled through a null-space parameterization `dU = Up + Z w` (with a virtual
control slack `Up` from a large terminal penalty), and `w` is optimized by
deterministic Adam on an increasing quadratic penalty. The outer loop accepts a
step only when the nonlinear 6-DOF merit improves and adapts the trust radius
from the predicted-versus-actual reduction ratio. A final aim-correction pass
shifts the target by the observed miss so the realized attitude lag does not
bias the touchdown point.

### 6.5 Dual quaternions

Poses are represented as unit dual quaternions `dq = q + eps (1/2 t q)`.
`dualQuatFromPose`, `dualQuatMultiply`, `dualQuatNormalize`, `dualQuatToPose`,
`dualQuatTransformPoint`, `dualQuatScrewInterpolate` and `dualQuatPoseError`
are the pose algebra used by the solver output, the terminal pose error and the
UI. The attitude itself is integrated as a quaternion; the dual quaternion is
the pose manifold used for composition and error metrics.

### 6.6 Public contracts

```ts
export interface Descent6DofConfig {
  initialState: Descent6DofState;      // r, v, q, omega, mass, slosh, slosh rate
  inertia: RigidBodyInertia;           // dry mass, inertia, gimbal lever, Isp
  limits: ActuatorLimits;              // thrust box, gimbal, tilt, rate, torque
  slosh: SloshModel;                  // frequency, damping, mass fraction, lever
  hazards: TerrainHazard[];
  landingPadM?: Vec3;
  nodes?: number;                     // default 10
  horizonS?: number;                  // default 240
  scpIterations?: number;             // default 6
  admmIterations?: number;            // inner penalty iterations
  trustRegionInitialM?: number;
  hazardMarginM?: number;
}

export interface Descent6DofSolution {
  nodes: Descent6DofNode[];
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
```

### 6.7 Parity rules and verification

`shared/descent6dof-vectors.json` is generated from the TypeScript kernels and
verified by Python (`tests/python/test_descent_6dof.py`), Rust
(`rust-orbital/src/lib.rs`) and Go (`internal/descent6dof`). The fixture covers
the deterministic kernels only, never a chaotic outer iteration:

| Fixture section | Contents |
| --- | --- |
| `dualQuaternion` | pose round trip, composition, point transform, pose error |
| `hazardProjection` | cylinder/cone clearance and half-space projection |
| `slosh` | exact ZOH oscillator step |
| `rigidBodyDerivative` | all 18 derivatives for a tilted, sloshing, gimbaled state |
| `rk4Step` | one RK4 step including the exact slosh update |

The SCvx outer loop is intentionally not a parity target: accept/reject
decisions amplify last-bit floating-point differences, so its invariants are
physical (hazard clearance, limit envelope, terminal gate), not bit-exact.

```powershell
cargo test -q
go vet ./...; go test ./...
python -m pytest tests/python -q
npx vitest run
npm run check:graph
npm run build
```
