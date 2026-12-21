# 01 · CR3BP STM & NRHO Manifold Design

> **Status: shipped.** TypeScript: `src/sim/dop853.ts`, `src/sim/linalg.ts`,
> `src/sim/cr3bp.ts`, `src/sim/cislunar.ts`. Rust: `rust-orbital/src/lib.rs`.
> Tests: `src/sim/__tests__/cr3bp.test.ts`, `src/sim/__tests__/cislunar.test.ts`.

## 1. Purpose & Aerospace Problem Solved

Cislunar mission design lives on the Circular Restricted Three-Body Problem
(CR3BP): a spacecraft moves under the gravity of Earth and Moon while the frame
rotates with the Moon. Near the collinear libration points the dynamics are
strongly hyperbolic, so a reference halo/NRHO orbit needs three things at
production quality:

1. **A high-order, adaptive propagator.** NRHO arcs are integrated over many
   revolutions; a low-order scheme accumulates phase and energy error. AetherLab
   uses the Dormand-Prince 8(5,3) tableau (DOP853) with an embedded 5th-order
   error estimate.
2. **A variational State Transition Matrix (STM).** The 6×6 sensitivity
   `Phi(t, t0) = ∂x(t)/∂x0` is propagated alongside the state (42 elements in
   total). It drives monodromy eigen-analysis, differential correction and
   station-keeping.
3. **Manifold geometry and a shooting correction.** Stable/unstable eigenvectors
   of the monodromy matrix generate transfer tubes; an STM-based corrector
   closes the half-period symmetry conditions.

The payoff is a periodic orbit whose Jacobi constant is conserved to
`< 1e-11`, whose monodromy matrix is symplectic to `< 1e-6`, and whose manifold
tubes are generated from the true STM rather than finite differences.

## 2. Architecture & Data Flow Diagram

```
                       ┌──────────────────────────┐
                       │ dop853.ts                │
                       │ DOP853 tableau + step   │  leaf: no dynamics
                       └────────────┬─────────────┘
                                    │ integrateDop853(rhs, y0, t0, t1)
┌───────────────┐    ┌──────────────▼─────────────┐
│ linalg.ts     │───▶│ cr3bp.ts                   │
│ solve / inv / │    │  cr3bpRhs(mu)              │
│ matMul/matVec │    │  cr3bpJacobian(state, mu)  │
└───────────────┘    │  cr3bpVariationalRhs(mu)   │ 42-state RHS
                     │  jacobiConstant            │
                     │  propagateCr3bpStm         │
                     │  manifoldAnalysis          │
                     │  correctHaloStm            │
                     │  manifoldTubesStm          │
                     │  multipleShooting...       │
                     └──────┬─────────────┬───────┘
                            │             │
             ┌──────────────▼──┐   ┌──────▼────────────────┐
             │ cislunarTransfer│   │ primerVector.ts       │
             │ (transfer corr.)│   │ (impulse design)      │
             └─────────────────┘   └───────────────────────┘

 UI path (CislunarPanel):
   cislunar.ts ──▶ halfPeriod (RK45) ──▶ correctHalo (LM, FD Jacobian)
               ──▶ monodromy (FD columns) ──▶ computeManifolds / planStationKeeping
```

Two tiers coexist deliberately: `cislunar.ts` is the fast, robust UI shooter
(RK45 + finite-difference monodromy); `cr3bp.ts` is the research-grade STM path
used where sensitivity accuracy matters. Consolidating them is tracked work, not
a hidden fact.

## 3. Public Contracts, Governing Equations & `1e-9` Parity Rules

### 3.1 Contracts

| Symbol | Signature | Guarantee |
| --- | --- | --- |
| `dop853Step` | `(rhs, t, y, h, tol) => { y, error, hNext }` | One adaptive step; `error` is the RMS scaled embedded estimate. |
| `integrateDop853` | `(rhs, y0, t0, t1, opts?) => { samples, steps, rejected }` | Integrates in either time direction; deterministic step sequence. |
| `cr3bpRhs` | `(mu) => Rhs` | Non-dimensional CR3BP vector field. |
| `cr3bpJacobian` | `(state, mu) => number[6][6]` | Analytic `∂f/∂x`, no finite differences. |
| `cr3bpVariationalRhs` | `(mu) => Rhs` | 42 elements `[state(6); Phi(36) row-major]`. |
| `jacobiConstant` | `(state, mu) => number` | `C = 2Ω - v²`. |
| `propagateCr3bpStm` | `(state0, mu, t0, t1, opts?) => Cr3bpPropagation` | Final state, STM, max Jacobi drift, step counts. |
| `manifoldAnalysis` | `(M) => ManifoldAnalysis` | Eigenvalues, stability indices `nu1/nu2`, stable/unstable vectors. |
| `correctHaloStm` | `(mu, z0, seed, opts?) => HaloStmSolution \| null` | Event-aware Newton correction with step damping. |
| `multipleShootingStationKeeping` | `(state0, mu, period, opts) => MultipleShootPlan` | Per-node impulsive corrections from segment STMs. |

### 3.2 Governing equations

Rotating-frame CR3BP with mass ratio \(\mu = m_2/(m_1+m_2)\):

\[
\ddot{\mathbf r} + 2\,\boldsymbol\omega\times\dot{\mathbf r}
= \nabla\Omega(\mathbf r), \qquad
\Omega = \frac{x^2+y^2}{2} + \frac{1-\mu}{r_1} + \frac{\mu}{r_2}
\]

with \(r_1=\lVert \mathbf r+\mu\hat{\mathbf x}\rVert\),
\(r_2=\lVert \mathbf r-(1-\mu)\hat{\mathbf x}\rVert\). The Jacobi integral is

\[
C = 2\Omega - \lVert \dot{\mathbf r}\rVert^2, \qquad \frac{dC}{dt}=0.
\]

Variational equations:

\[
\dot\Phi = A(t)\Phi,\qquad A=\frac{\partial f}{\partial x},\qquad \Phi(0)=I_6.
\]

Monodromy matrix and stability index:

\[
M=\Phi(T),\qquad \nu=\tfrac12\left(\lambda+\lambda^{-1}\right).
\]

For a periodic orbit of a Hamiltonian system the eigenvalues pair reciprocally;
\(|\nu|>1\) indicates hyperbolic (unstable) behaviour and \(|\nu|<1\) elliptic.
The event-aware correction Jacobian accounts for the crossing-time shift
`dt/dx0 = -Phi[1,:] / vy(tc)`:

\[
\frac{dF_i}{dx_0} = \Phi_{i,:} - \frac{a_i}{v_y}\,\Phi_{1,:},
\qquad F=[v_x,\,v_z]^T .
\]

Multiple-shooting correction solves, per segment,

\[
\Phi\,\delta r + A\,\delta v = -\Phi\,\delta r, \qquad
A=\Phi_{:,3:6}, \qquad
\delta v = -(A^TA)^{-1}A^T\Phi\,\delta r .
\]

### 3.3 Parity rules

- **P2 (STM entries):** TypeScript and Rust must agree within
  `1e-9 * max(1, |Phi_ij|)` for the same `(state, mu, t_end, tolerance, max_step)`.
- **P2 (Jacobi drift):** compare the drift metric, not the absolute constant:
  `|drift_ts - drift_rs| <= 1e-9 * max(1, drift_ts)`.
- **P1 (tableau):** DOP coefficients are byte-identical constants across
  languages; `c_i = Σ_j a_ij` is checked at `1e-12`.
- **P4 (eigenvalues):** Durand-Kerner roots are unordered. Sort by
  `(round(re, 9), round(im, 9))` before any cross-language comparison.
- **Never** compare raw manifold polylines across languages: chaos amplifies
  initial differences. Compare the seed eigenvector (normalised, sign-canonical)
  and the invariant metrics instead.

## 4. Core Reference Implementation Code

### 4.1 DOP853 tableau step and adaptive driver (TypeScript)

```ts
// src/sim/dop853.ts
export type Rhs = (t: number, y: number[]) => number[];

export function dop853Step(rhs: Rhs, t: number, y: number[], h: number, tolerance = 1e-11): Dop853Attempt {
  const n = y.length;
  const k: number[][] = [];
  for (let stage = 0; stage < 12; stage++) {
    const yi = new Array<number>(n);
    const row = DOP_A[stage];
    for (let j = 0; j < n; j++) {
      let sum = 0;
      for (let s = 0; s < stage; s++) {
        const a = row[s];
        if (a !== 0) sum += a * k[s][j];
      }
      yi[j] = y[j] + h * sum;
    }
    k.push(rhs(t + DOP_C[stage] * h, yi));
  }
  const yNext = new Array<number>(n);
  let errorSq = 0;
  for (let j = 0; j < n; j++) {
    let sum = 0;
    let err = 0;
    for (let s = 0; s < 12; s++) {
      sum += DOP_B[s] * k[s][j];
      err += DOP_E5[s] * k[s][j];
    }
    yNext[j] = y[j] + h * sum;
    const scale = tolerance * (1 + Math.abs(y[j]));
    errorSq += ((h * err) / scale) ** 2;
  }
  const error = Math.sqrt(errorSq / n);
  const factor = error === 0 ? 10 : Math.min(10, Math.max(0.2, 0.9 * error ** -0.125));
  return { y: yNext, error, hNext: h * factor };
}
```

The driver rejects a step when `error > 1`, shrinks via `hNext`, and clamps the
last step to hit `t1` exactly. `steps` is capped at 500 000 to make a bad RHS a
bounded failure instead of a hang.

### 4.2 Variational RHS and Jacobi constant (TypeScript)

```ts
// src/sim/cr3bp.ts
export function cr3bpVariationalRhs(mu: number): Rhs {
  const flow = cr3bpRhs(mu);
  return (t, y) => {
    const state = y.slice(0, 6);
    const out = flow(t, state);
    const A = cr3bpJacobian(state, mu);
    for (let i = 0; i < 6; i++) {
      for (let j = 0; j < 6; j++) {
        let sum = 0;
        for (let k = 0; k < 6; k++) sum += A[i][k] * y[6 + k * 6 + j];
        out.push(sum);
      }
    }
    return out;
  };
}

export function jacobiConstant(state: number[], mu: number): number {
  const [x, y, z, vx, vy, vz] = state;
  const r1 = Math.max(Math.hypot(x + mu, y, z), 1e-12);
  const r2 = Math.max(Math.hypot(x - 1 + mu, y, z), 1e-12);
  const omega = (x * x + y * y) / 2 + (1 - mu) / r1 + mu / r2;
  return 2 * omega - (vx * vx + vy * vy + vz * vz);
}
```

### 4.3 Monodromy eigen-analysis (TypeScript)

Characteristic polynomial by Faddeev-LeVerrier, roots by Durand-Kerner,
reciprocal pairing by a globally optimal assignment, eigenvectors by power
iteration (forward for unstable, inverse for stable):

```ts
// src/sim/cr3bp.ts (condensed)
export function manifoldAnalysis(M: number[][]): ManifoldAnalysis {
  const coeffs = characteristicPolynomial(M);
  const roots = polynomialRoots(coeffs);
  const pairs = pairReciprocal(roots);
  const scored = pairs.map((pair) => ({
    nu: 0.5 * (pair.a.re + pair.b.re),
    hyperbolicity: Math.abs(Math.log(Math.max(cabs(pair.a) * cabs(pair.b), 1e-15))),
  }));
  const sorted = [...scored].sort((a, b) => b.hyperbolicity - a.hyperbolicity);
  const hyperbolic = sorted.find((entry) => Math.abs(entry.nu) > 1 + 1e-9);
  const elliptic = sorted.find((entry) => Math.abs(entry.nu) < 1 - 1e-9);
  // ... nu1/nu2 selection, power iteration for stable/unstable vectors
}
```

### 4.4 Event-aware STM differential correction (TypeScript)

```ts
// src/sim/cr3bp.ts, inside correctHaloStm
const accel = cr3bpRhs(mu)(0, half.state);
const vyCross = half.state[4];
const rowVx = half.stm[3].map((value, j) => value - (accel[3] / vyCross) * half.stm[1][j]);
const rowVz = half.stm[5].map((value, j) => value - (accel[5] / vyCross) * half.stm[1][j]);
const J = [
  [rowVx[0], rowVx[4]],
  [rowVz[0], rowVz[4]],
];
const delta = solveLinearSystem(J, F);
if (!delta) return null;
let step = 1;
let accepted = false;
while (step > 1e-4) {
  const trialX = x - step * delta[0];
  const trialV = vy - step * delta[1];
  if (trialX > -mu && trialX < 2 && Math.abs(trialV) < 3) {
    const trial = halfPeriodStm([trialX, 0, z0, 0, trialV, 0], mu, { maxT: options.maxT ?? 4 });
    if (trial) {
      const trialResidual = Math.hypot(trial.state[3], trial.state[5]);
      if (trialResidual < residual) {
        x = trialX;
        vy = trialV;
        accepted = true;
        break;
      }
    }
  }
  step *= 0.5;
}
```

### 4.5 Rust parity: variational derivative and STM

```rust
// rust-orbital/src/lib.rs
pub fn cr3bp_variational_derivative(y: &[f64], mu: f64) -> Vec<f64> {
    let state = &y[0..6];
    let mut out = cr3bp_derivative(state, mu);
    let a = cr3bp_jacobian(state, mu);
    for i in 0..6 {
        for j in 0..6 {
            let mut sum = 0.0;
            for k in 0..6 {
                sum += a[i][k] * y[6 + k * 6 + j];
            }
            out.push(sum);
        }
    }
    out
}

pub fn cr3bp_stm(state0: &[f64], mu: f64, t_end: f64, tolerance: f64, max_step: f64) -> ([f64; 6], [[f64; 6]; 6]) {
    let mut y0 = state0.to_vec();
    for i in 0..6 {
        for j in 0..6 {
            y0.push(if i == j { 1.0 } else { 0.0 });
        }
    }
    let final_y = integrate_dop853(|_t, y| cr3bp_variational_derivative(y, mu), &y0, 0.0, t_end, tolerance, max_step);
    // ... unpack state and 6x6 STM
}
```

### 4.6 NRHO/manifold orchestration (UI path)

`src/sim/cislunar.ts` is the console-facing layer: `computeHaloOrbit` seeds a
symmetric halo, `correctHalo` runs a Levenberg-Marquardt correction on
`F=[vx, vz]`, `monodromy` builds the 6×6 matrix by finite-differencing six
perturbed trajectories, and `computeManifolds` integrates stable/unstable
branches from the dominant eigenvector. Its public shapes are
`HaloOrbit`, `ManifoldTube`, `StationKeepingPlan` and `CislunarPreset`.

## 5. Failure Modes, Numerical Bounds & Test Invariants

| Failure mode | Mechanism | Guard / bound | Test invariant |
| --- | --- | --- | --- |
| Step-size collapse | Singular RHS, stiff event, bad tolerance | `minStep` floor, 500 000-step cap, `rejected` counter | Step count ratio for `y'=y` stays in `(300, 700)` for the reference case |
| Energy drift | Low-order integration over long arcs | DOP853 8th order + Jacobi monitor | Halo `jacobiDrift < 1e-11` |
| STM inconsistency | Wrong Jacobian or state ordering | Analytic Jacobian unit test; symplectic defect | FD Jacobian `< 1e-6` relative; STM vs FD `< 1e-5` relative; canonical symplectic defect `< 1e-6` |
| Eigenvalue mispairing | Unordered complex roots | Reciprocal-optimal assignment | `abs(prod - 1) < 1e-6`; `|nu1| > 1`; `|nu2| < 1` |
| Polynomial coefficient error | Faddeev-LeVerrier indexing | Leading 1, trace, determinant checks | leading `1` within `1e-15`; constant term vs `det` within `1e-8`; trace within `1e-7` |
| Shooter divergence | Event Jacobian ignores crossing-time shift | Event-aware row correction + step damping | Halo residual `< 1e-9`; `periodTU > 1`; iterations `< 40` |
| Half-period event missed | Sign change between samples | Chunked propagation + Hermite interpolation | `|vx| < 0.05`; `tHalf ∈ (0.3, 2)` |
| Manifold tube empty | Degenerate eigenvector | Magnitude guard `1e-12`; seed stride | Every tube has ≥ 1 polyline with ≥ 4 points |
| Station-keeping blow-up | Ill-conditioned `A^T A` | Tikhonov `1e-14`, per-rev Δv clamp | `totalDvMs > 0`; `maxErrorKm > 0.5`; `finalErrorKm < maxErrorKm` |
| Seed inconsistency | `z0` fixed but `jacobi` recomputed elsewhere | Store and compare | `|jacobi(initialState) - solution.jacobi| < 1e-12` |
| Tableau typo | Manual coefficient transcription | Row-sum consistency check | `|c_i - Σ a_ij| < 1e-12` |

**Determinism:** all functions are pure given inputs; no `Math.random` is used on
this path. Power iteration starts from a fixed vector, so runs are reproducible.
