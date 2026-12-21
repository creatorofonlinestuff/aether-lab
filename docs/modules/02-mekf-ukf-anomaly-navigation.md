# 02 · MEKF/UKF Anomaly Navigation

> **Status: shipped.** TypeScript: `src/sim/navigationFilter.ts`. Python:
> `api/py/nav_filters.py`. Tests: `src/sim/__tests__/navigationFilter.test.ts`,
> `tests/python/test_nav_filters.py`.

## 1. Purpose & Aerospace Problem Solved

A spacecraft in translunar flight must keep attitude and orbit estimates alive
while sensors and actuators fail: a blinded star tracker, a saturated reaction
wheel, a stuck-open thruster, a solar-storm drag/SRP spike, or a comms blackout
that drops DSN range updates. A naive filter trusts a corrupted measurement and
diverges. AetherLab models both behaviours and scores the recovery:

- **Attitude:** a quaternion Multiplicative EKF (MEKF) with a 3-vector error
  state and a 3-vector gyro-bias state. The quaternion stays on the unit
  manifold by construction; only the 6×6 error covariance is linear.
- **Translation:** a Sigma-Point UKF fed by DSN range and range-rate, with
  Cholesky-generated sigma points. No analytic Jacobian of the two-body flow is
  needed.
- **Fault tolerance:** chi-square innovation gating (3 DOF, 99.9% threshold
  `16.27`), covariance inflation during known-bad geometry, and NEES monitoring
  to prove the covariance is neither over- nor under-confident.

The Python function is an *independent* pure-standard-library implementation
used to validate covariance consistency; it shares no code with TypeScript.

## 2. Architecture & Data Flow Diagram

```
  star tracker ──┐                 ┌─────────────────────────────┐
  gyro ──────────┼──▶ Mekf.predict ──▶ Mekf.updateStarTracker ──┼──▶ q, bias, P
  sun sensor ────┘        │                 │  gate: d² < 16.27  │
                          │                 └─ reject ──▶ inflate P (tolerant)
                          ▼
                    attitude NEES ──────────────┐
                                                 ▼
  DSN range/range-rate ──▶ UKF.predict(rk4) ──▶ UKF.update ──▶ x, P ──▶ orbit NEES
                                                 │
  fault injector ──▶ blinding / wheel / stuck / storm / blackout
                                                 │
                                            NavigationSample[] ──▶ drill score

  Python parity: api/py/nav_filters.py
    Mekf / Ukf (independent) ──▶ Monte Carlo runs ──▶ mean NEES ──▶ mekfConsistent
```

## 3. Public Contracts, Governing Equations & `1e-9` Parity Rules

### 3.1 Contracts

| Symbol | Signature | Guarantee |
| --- | --- | --- |
| `Mekf` | `new Mekf(q0, bias0, P0, options?)` | Unit quaternion, 6×6 error covariance (3 attitude + 3 bias). |
| `Mekf.predict` | `(gyro: Vec3, dt: number) => void` | Propagates attitude and covariance with gyro noise / bias random walk. |
| `Mekf.updateStarTracker` | `(measured: Quat, force?) => FilterUpdate` | Gated quaternion update. |
| `Mekf.updateVector` | `(referenceInertial, measuredBody) => FilterUpdate` | Sun-sensor vector update. |
| `UnscentedKalmanFilter` | `new UnscentedKalmanFilter(x0, P0, options?)` | `n`-dimensional sigma-point filter. |
| `runNavigationDrill` | `(config: NavigationDrillConfig) => NavigationDrillResult` | Deterministic fault-injection run with NEES and RMS scores. |
| `SeededRandom` | `new SeededRandom(seed: bigint)` | SplitMix64 stream, identical across runs. |

`FilterUpdate` is `{ innovation, sigma3, accepted, mahalanobis }`.

### 3.2 Governing equations

Quaternion kinematics and multiplicative error:

\[
\dot q = \tfrac12 q \otimes \omega, \qquad
q = \delta q(\theta)\otimes \hat q, \qquad
\theta \in \mathbb R^3 .
\]

Error-state transition with gyro bias `b` and angular rate `omega = gyro - b`:

\[
\Phi_k =
\begin{bmatrix}
R(\omega,\Delta t) & -\Delta t\,I + \frac{\Delta t^2}{2}[\omega]_\times - \frac{\Delta t^3}{6}[\omega]_\times^2\\
0 & I_3
\end{bmatrix},
\qquad
P_{k+1}=\Phi P_k\Phi^T+Q_k .
\]

Measurement update:

\[
S=HPH^T+R,\quad K=PH^TS^{-1},\quad
d^2=\nu^T S^{-1}\nu,\quad
\nu = \log\!\left(q_{\text{meas}}\otimes q^{-1}\right).
\]

UKF sigma points and weights:

\[
\mathcal X_0=\hat x,\quad
\mathcal X_{i}=\hat x\pm\sqrt{n+\lambda}\,\mathrm{col}_i(L),\quad P=LL^T,
\]

\[
W_0^{m}=\frac{\lambda}{n+\lambda},\quad
W_0^{c}=W_0^{m}+1-\alpha^2+\beta,\quad
W_i^{m}=W_i^{c}=\frac{1}{2(n+\lambda)} .
\]

NEES for an `n`-dimensional error `e` and covariance `P`:

\[
\epsilon = \frac{1}{n}\,e^T P^{-1} e,\qquad \mathbb E[\epsilon]=1 .
\]

### 3.3 Parity rules

- **Quaternion sign:** `q` and `-q` represent the same attitude. Canonicalise
  with `w >= 0` (flip all four components if `w < 0`) before any comparison.
- **Angles:** wrap to `[-pi, pi)`; attitude errors are compared in degrees after
  wrapping (P3).
- **P2:** covariance entries and bias estimates must agree within
  `1e-9 * max(1, |value|)` between TS and Python for identical inputs.
- **P1:** `SeededRandom` / the Python LCG are *different* generators by design;
  cross-language runs are compared statistically (mean NEES), never
  sample-by-sample.
- **NEES is statistical:** the acceptance interval is `[0.2, 5.0]` in Python and
  `(0.05, 8)` in the TS drill. These are chi-square confidence bounds, not
  numerical tolerances, and are exempt from P2 by construction.

## 4. Core Reference Implementation Code

### 4.1 MEKF predict (TypeScript)

```ts
// src/sim/navigationFilter.ts
predict(gyro: Vec3, dt: number): void {
  const omega: Vec3 = [gyro[0] - this.bias[0], gyro[1] - this.bias[1], gyro[2] - this.bias[2]];
  this.q = quatNormalize(quatMultiply(this.q, quatFromRotationVector(omega.map((value) => value * dt) as Vec3)));
  const W = skew(omega);
  const theta = Math.hypot(...omega) * dt;
  const R = theta < 1e-9
    ? matSub(identity(3), W.map((row) => row.map((v) => v * dt)))
    : quatToMatrix(quatFromRotationVector(omega.map((value) => -value * dt) as Vec3));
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
```

### 4.2 Gated MEKF update (TypeScript)

```ts
// src/sim/navigationFilter.ts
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
```

The Joseph form `P = (I-KH)P(I-KH)^T + KRK^T` keeps `P` symmetric and positive
semi-definite even when `K` is not exactly optimal.

### 4.3 UKF sigma points and update (TypeScript)

```ts
// src/sim/navigationFilter.ts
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

update(h: (x: number[]) => number[], measurement: number[], R: Mat): FilterUpdate {
  const points = this.sigmaPoints();
  const transformed = points.map(h);
  const m = measurement.length;
  const mean = new Array<number>(m).fill(0);
  for (let k = 0; k < transformed.length; k++)
    for (let i = 0; i < m; i++) mean[i] += this.weightsMean[k] * transformed[k][i];
  const S = zeros(m, m);
  const cross = zeros(this.n, m);
  for (let k = 0; k < transformed.length; k++) {
    const dz = transformed[k].map((value, i) => value - mean[i]);
    const dx = points[k].map((value, i) => value - this.x[i]);
    for (let i = 0; i < m; i++)
      for (let j = 0; j < m; j++) S[i][j] += this.weightsCov[k] * dz[i] * dz[j];
    for (let i = 0; i < this.n; i++)
      for (let j = 0; j < m; j++) cross[i][j] += this.weightsCov[k] * dx[i] * dz[j];
  }
  for (let i = 0; i < m; i++) S[i][i] += R[i][i];
  const innovation = measurement.map((value, i) => value - mean[i]);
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
```

### 4.4 Python NEES consistency check

```python
# api/py/nav_filters.py (condensed)
error = quat_error(mekf.q, truth_q)
P = [row[:3] for row in mekf.P[:3]]
Pinv = invert(P)
if Pinv is not None:
    mekf_nees += sum(error[i] * mat_vec(Pinv, error)[i] for i in range(3)) / 3
    mekf_count += 1

mean_mekf = mekf_nees / max(mekf_count, 1)
return {
    "mekfNees": mean_mekf,
    "mekfConsistent": 0.2 <= mean_mekf <= 5.0,
    "note": "NEES averages near one indicate a consistent covariance",
}
```

### 4.5 Fault-tolerant gating policy

During star-tracker blinding the filter has two defences: the innovation gate
rejects the corrupted quaternion, and the covariance is inflated (bounded at
`3°`) so re-acquisition is not over-confident. The naive mode forces the update
with `force = true`, which is exactly the failure the drill is meant to expose.

## 5. Failure Modes, Numerical Bounds & Test Invariants

| Failure mode | Mechanism | Guard / bound | Test invariant |
| --- | --- | --- | --- |
| Quaternion drift | Repeated multiplication without normalisation | `quatNormalize` after every composition | Rotation-vector round trip `1e-10` |
| Error-state sign error | Wrong conjugation order | Body-frame error `log(q_a ⊗ q_b⁻¹)` | Composed error matches injected `delta` at `1e-9` |
| Covariance loses PD | Non-Joseph update, asymmetric roundoff | Joseph form, diagonal floor `1e-15` | UKF remains finite, `x[0] ∈ (0.9, 1.1)` on a linear model |
| Blinded star tracker poisons attitude | Naive filter trusts the measurement | Chi-square gate `16.27` (3 DOF) | Tolerant RMS `<` naive RMS; both reject `> 0` |
| Over-confident covariance | Process noise too small | NEES upper bound | Mean attitude and orbit NEES `∈ (0.05, 8)` |
| Under-confident covariance | Process noise too large | NEES lower bound | Mean NEES `> 0.05` |
| Filter diverges after fault | No re-acquisition logic | Bounded covariance inflation, sun-sensor update | Peak attitude error `< 20°` on a clean run |
| Non-deterministic drill | Hidden `Math.random` | SplitMix64 `SeededRandom` | Two runs agree at `1e-12` |
| Bias unobservable | Attitude-only measurements | Gyro coupling block in `Phi` | Bias error `< 0.05 deg/s` after 400 star updates |
| Python/TS covariance mismatch | Different linear algebra pivoting | P2 parity with identical inputs | `abs(a-b) <= 1e-9 * max(1, abs(a), abs(b))` |
