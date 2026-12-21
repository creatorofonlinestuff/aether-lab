# 03 · Formation GNC, Multi-Rev Lambert & SEP

> **Status: shipped.** TypeScript: `src/sim/formationGnc.ts`,
> `src/sim/multiRevLambert.ts`, `src/sim/lowThrustSep.ts`.
> Rust: `rust-orbital/src/lib.rs` (TH propagation, DARE/LQR).
> Python: `api/py/formation_gnc.py` (independent TH/DARE/LQR check).
> Tests: `formationGnc.test.ts`, `multiRevLambert.test.ts`, `lowThrustSep.test.ts`,
> `tests/python/test_formation_gnc.py`.

## 1. Purpose & Aerospace Problem Solved

Three coupled guidance problems around eccentric cislunar references:

1. **Formation keeping.** Several spacecraft fly in a bounded relative
   configuration around an NRHO or eccentric orbit. The Tschauner-Hempel (TH)
   equations linearise relative motion in the LVLH frame using true anomaly as
   the independent variable, which stays accurate at high eccentricity where
   Clohessy-Wiltshire (CW) breaks down. A DARE-fed LQR keeps the formation while
   a quadratic keep-out ellipsoid prevents collisions.
2. **Transfer targeting.** A multi-revolution Lambert solver supplies the
   departure/arrival velocity pair for a given time of flight. The universal
   variable formulation handles elliptic, parabolic and hyperbolic arcs with one
   equation; left/right branches cover the multi-rev family near the time-of-
   flight minimum.
3. **Low-thrust orbit raising.** A solar-electric propulsion (SEP) spiral is
   optimised over throttle/steering arcs. The Pontryagin primer vector is
   integrated backwards from the terminal costate to score how closely the
   optimised steering satisfies the indirect necessary condition.

## 2. Architecture & Data Flow Diagram

```
                 ┌────────────────────────────────────────────┐
 e, theta ──────▶│ thRhs / thJacobian                         │
 mu, a          │ thVariationalRhs: state(6)+STM(36)+G(18)   │
                 │           │                                │
                 │           ▼                                │
                 │      propagateTh (DOP853)                  │
                 │           │                                │
                 │           ▼                                │
                 │      thDiscrete {A, B} ──▶ solveDare ──▶ lqrGain K
                 │                                │           │
                 │                                ▼           │
                 │                     simulateFormationLqr   │
                 │                     + keep-out ellipsoid   │
                 └────────────────────────────────────────────┘

 r1, r2, tof, mu ──▶ multiRevLambert
                      geometryOf ──▶ tofFunction(z) ──▶ scan 96 samples
                      ──▶ bracket root ──▶ safeguarded Newton ──▶ {v1, v2, z}

 SEP config ──▶ planSepSpiral
                  Nelder-Mead over 2*arcs controls
                  └─ propagateSep (RK4 + mass flow)
                  └─ primerAlignment (backward adjoint)
```

## 3. Public Contracts, Governing Equations & `1e-9` Parity Rules

### 3.1 Contracts

| Symbol | Signature | Guarantee |
| --- | --- | --- |
| `thRhs` | `(e) => (theta, y) => number[]` | TH vector field in true anomaly. |
| `thJacobian` | `(e, theta) => number[6][6]` | Analytic linearisation. |
| `propagateTh` | `(reference, state0, theta0, theta1, opts?) => ThPropagation` | State, STM, control influence `G`. |
| `thDiscrete` | `(reference, theta, dTheta) => { A, B }` | Exact ZOH-equivalent over the arc. |
| `solveDare` | `(A, B, Q, R, opts?) => DareSolution` | Riccati value iteration with residual. |
| `lqrGain` | `(A, B, Q, R, initialP?) => LqrGain` | `K=(R+B^T P B)^{-1}B^T P A`; throws on singular control matrix. |
| `simulateFormationLqr` | `(options) => FormationResult` | Closed-loop samples, effort, keep-out margin. |
| `solveLambertMultiRev` | `(r1, r2, tof, mu, opts?) => MultiRevSolution \| null` | One revolution/branch solution. |
| `solveLambertAll` | `(r1, r2, tof, mu, opts?) => MultiRevSolution[]` | All supported branches sorted by `z`. |
| `planSepSpiral` | `(config: SepConfig) => SepResult` | Optimised SEP spiral with primer alignment. |

### 3.2 Governing equations

**Tschauner-Hempel** (primes are `d/dtheta`, `r = 1 + e cos theta`):

\[
k=\frac{(1-e^2)^3}{r^4},\qquad l=-\frac{2e\sin\theta}{r},
\]

\[
x'' = 2y' + (1+2k)x - l(x'-y),\quad
y'' = -2x' + (1-k)y - l(y'+x),\quad
z'' = -l z' - k z .
\]

Variational system with control influence `G` (6×3):

\[
\Phi' = A\Phi,\qquad G' = AG + B(\theta),\qquad
B=\begin{bmatrix}0\\ I_3\end{bmatrix}\frac{1}{\dot\theta^2},\qquad
\dot\theta^2=\frac{\mu p}{r^4}.
\]

**DARE / LQR:**

\[
P_{k+1}=A^TP_k\left(A-BK_k\right)+Q,\qquad
K_k=\left(R+B^TP_kB\right)^{-1}B^TP_kA .
\]

Note the update uses `A^T P (A - B K) + Q`, not `A_cl^T P A_cl + Q`; they are
equal at convergence but differ during iteration.

**Universal-variable Lambert:**

\[
y=r_1+r_2+A\,\frac{zS-1}{\sqrt C},\qquad
A=\sin\Delta\theta\sqrt{\frac{r_1r_2}{1-\cos\Delta\theta}},
\]

\[
T(z)=\sqrt\mu\,\Delta t = \left(\frac{y}{C}\right)^{3/2}S + A\sqrt y .
\]

The analytic derivative `dT/dz` is used for the safeguarded Newton step inside a
bracketed root.

**SEP planar dynamics** with thrust acceleration `a_T = T/m` and mass flow
`mdot = -T/(Isp g0)`:

\[
\dot r=v_r,\quad
\dot v_r=\frac{v_t^2}{r}-\frac{\mu}{r^2}+a_T\sin\alpha,\quad
\dot v_t=-\frac{v_rv_t}{r}+a_T\cos\alpha,\quad
\dot m=-\frac{T}{Isp\,g_0}.
\]

Primer alignment compares `-lambda_v / |lambda_v|` with the commanded
direction; the adjoint is integrated backwards and renormalised because it is
unstable in reverse time.

### 3.3 Parity rules

- **P2 (TH STM):** TS/Rust/Python agree within
  `1e-9 * max(1, |Phi_ij|)` for identical `(mu, a, e, theta, dTheta)`.
- **P2 (DARE):** gain entries within `1e-9` relative; residual is compared as a
  scalar.
- **P3 (Lambert angles):** wrap transfer angle to `[-pi, pi)` before comparison.
- **Lambert near a turning point:** `dT/dz -> 0`, so the root is ill-conditioned.
  The module returns `null` when the residual exceeds `1e-6 * max(1, target)`;
  cross-language parity is asserted on `v1/v2` at `1e-6` there, with the reason
  recorded, not silently widened.
- **SEP optimiser:** Nelder-Mead is a discrete decision process; cross-language
  roundoff can change the simplex order. Compare `finalRadiusKm`,
  `finalEccentricity`, `deltaVKmS`, `propellantKg` at `1e-3` relative and the
  throttle/steering arcs at `1e-2`. The `1e-9` rule applies to the RK4
  propagation of a *fixed* arc set, not to the optimiser path.

## 4. Core Reference Implementation Code

### 4.1 TH dynamics and Jacobian (TypeScript)

```ts
// src/sim/formationGnc.ts
export function thRhs(eccentricity: number): (theta: number, y: number[]) => number[] {
  const e = clampEccentricity(eccentricity);
  return (theta, y) => {
    const r = 1 + e * Math.cos(theta);
    const k = (1 - e * e) ** 3 / r ** 4;
    const l = (-2 * e * Math.sin(theta)) / r;
    const [x, yy, z, xp, yp, zp] = y;
    return [
      xp,
      yp,
      zp,
      2 * yp + (1 + 2 * k) * x - l * (xp - yy),
      -2 * xp + (1 - k) * yy - l * (yp + x),
      -l * zp - k * z,
    ];
  };
}

export function thJacobian(eccentricity: number, theta: number): number[][] {
  const e = clampEccentricity(eccentricity);
  const r = 1 + e * Math.cos(theta);
  const k = (1 - e * e) ** 3 / r ** 4;
  const l = (-2 * e * Math.sin(theta)) / r;
  return [
    [0, 0, 0, 1, 0, 0],
    [0, 0, 0, 0, 1, 0],
    [0, 0, 0, 0, 0, 1],
    [1 + 2 * k, l, 0, -l, 2, 0],
    [-l, 1 - k, 0, -2, -l, 0],
    [0, 0, -k, 0, 0, -l],
  ];
}
```

### 4.2 DARE value iteration (TypeScript)

```ts
// src/sim/formationGnc.ts, inside solveDare
const BtP = matMul(transposeOf(B), P);
const S = addMatrices(R, matMul(BtP, B));
const Sinv = invertSmall(S);
if (!Sinv) break;
const K = matMul(Sinv, matMul(BtP, A));
const Acl = A.map((row, i) =>
  row.map((value, j) => value - B[i].reduce((sum, b, k) => sum + b * K[k][j], 0)));
// P_next = A^T P (A - B K) + Q, not Acl^T P Acl.
const next = addMatrices(matMul(transposeOf(A), matMul(P, Acl)), Q);
residual = 0;
for (let i = 0; i < n; i++)
  for (let j = 0; j < n; j++)
    residual = Math.max(residual, Math.abs(next[i][j] - P[i][j]));
P = next;
if (residual < tolerance) break;
```

### 4.3 Universal time-of-flight function (TypeScript)

```ts
// src/sim/multiRevLambert.ts
export function tofFunction(z: number, geometry: Geometry): { y: number; value: number; derivative: number } | null {
  const { C, S, dC, dS } = stumpffWithDerivative(z);
  if (!(C > 1e-14)) return null;
  const sqrtC = Math.sqrt(C);
  const Q = (z * S - 1) / sqrtC;
  const y = geometry.r1 + geometry.r2 + geometry.A * Q;
  if (!(y > 0)) return null;
  const Y = y / C;
  const value = Math.pow(Y, 1.5) * S + geometry.A * Math.sqrt(y);
  const dQ = (S + z * dS - ((z * S - 1) * dC) / (2 * C)) / sqrtC;
  const yPrime = geometry.A * dQ;
  const YPrime = yPrime / C - (y * dC) / (C * C);
  const derivative =
    1.5 * Math.sqrt(Y) * YPrime * S + Math.pow(Y, 1.5) * dS + (geometry.A * yPrime) / (2 * Math.sqrt(y));
  return { y, value, derivative };
}
```

Bracketing scans 96 samples across
`[(2πM)^2, (2π(M+1))^2]`, locates the TOF minimum `z*`, and restricts left/right
branches to `z <= z*` / `z >= z*`. Newton is safeguarded: any step outside the
bracket falls back to bisection.

### 4.4 SEP propagation and primer alignment (TypeScript)

```ts
// src/sim/lowThrustSep.ts (condensed)
const derivatives = (s: SepState, throttle: number, angle: number): SepState => {
  const thrust = acceleration * throttle * (config.massKg / Math.max(s.mass, 1));
  return {
    r: s.vr,
    vr: (s.vt * s.vt) / s.r - config.mu / (s.r * s.r) + thrust * Math.sin(angle),
    vt: -(s.vr * s.vt) / s.r + thrust * Math.cos(angle),
    mass: -massFlow * throttle,
  };
};
// Exact rocket increment over the step telescopes to Tsiolkovsky Δv.
deltaV += config.ispS * G0 * Math.log(previousMass / Math.max(state.mass, 1e-9));
```

### 4.5 Rust formation LQR parity

```rust
// rust-orbital/src/lib.rs
pub fn formation_lqr_gain(
    mu: f64, a: f64, e: f64, theta: f64, dtheta: f64,
    q_pos: f64, q_vel: f64, r_ctrl: f64,
) -> ([[f64; 6]; 3], f64) {
    // th_propagate -> solve_dare -> K = (R + B^T P B)^-1 B^T P A
    // returns (gain, dare residual)
}
```

### 4.6 Python DARE parity

```python
# api/py/formation_gnc.py
def solve_dare(A, B, Q, R, iterations=4000, tolerance=1e-12):
    P = [row[:] for row in Q]
    residual = math.inf
    used = 0
    for iteration in range(iterations):
        used = iteration + 1
        BtP = mat_mul(transpose(B), P)
        S = mat_add(R, mat_mul(BtP, B))
        Sinv = _invert(S)
        if Sinv is None:
            break
        K = mat_mul(Sinv, mat_mul(BtP, A))
        BK = mat_mul(B, K)
        Acl = [[A[i][j] - BK[i][j] for j in range(6)] for i in range(6)]
        nxt = mat_add(mat_mul(transpose(A), mat_mul(P, Acl)), Q)
        residual = max(abs(nxt[i][j] - P[i][j]) for i in range(6) for j in range(6))
        P = nxt
        if residual < tolerance:
            break
    return P, used, residual
```

## 5. Failure Modes, Numerical Bounds & Test Invariants

| Failure mode | Mechanism | Guard / bound | Test invariant |
| --- | --- | --- | --- |
| TH wrong at low eccentricity | Sign error in `l` terms | CW limit comparison | TH propagation matches CW within `1e-8` at `e -> 0` |
| STM integration error | Too-coarse DOP853 steps | Tolerance `1e-11`, max step `dTheta/12` | STM vs numerical `1e-5` relative |
| DARE non-convergence | Uncontrollable pair, singular `S` | Residual report, iteration cap 2000 | Residual `< 1e-6` |
| LQR gain singular | `R + B^T P B` not invertible | Explicit `throw` | Documented failure, no silent NaN |
| Keep-out violated | Weak avoidance term | Quadratic margin + urgency ramp | `minKeepOutMargin > -0.35` |
| Formation not closing | Wrong target/B matrix | Closed-loop check | `finalRangeKm < 0.35 * initialRangeKm`; `controlEffortMs > 0` |
| Lambert no bracket | TOF below multi-rev minimum | Sample scan + branch filter | Returns `null`, never a NaN velocity |
| Lambert derivative error | Wrong Stumpff derivative | FD derivative test | `abs(fd - analytic) < 1e-6 * (1 + abs(analytic))` |
| Left/right branches swapped | Branch filter off the minimum | `z*` split | `left.z < right.z`, `left.dT < 0 < right.dT` |
| Multi-rev velocity error | Residual not checked | Final residual gate `1e-6` | TS/Lambert cross-check `v1` at `1e-6` |
| SEP mass non-monotone | Throttle applied past dry mass | `mass > dryMass` throttle cut | Every sample mass non-increasing (`+1e-12`) |
| SEP misses target | Optimiser local minimum | 220 iterations, restart-free deterministic simplex | Radius error `< 5%`; eccentricity `< 0.25`; propellant in `(0, 50% m0)` |
| SEP Δv inconsistent | Integrating thrust instead of rocket equation | Per-step Tsiolkovsky increment | `deltaVKmS` matches `Isp g0 ln(m0/mf)` at `1e-6` |
| Primer alignment fake | Steering not near indirect optimum | Backward adjoint with normalisation | `primerAlignment ∈ (0.35, 1.0001]` |
