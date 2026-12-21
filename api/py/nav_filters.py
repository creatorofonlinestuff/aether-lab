"""AetherLab MEKF/UKF covariance-consistency validation.

Vercel Python serverless function: POST /api/py/nav_filters
Independent pure-standard-library implementations of a multiplicative
quaternion EKF and a sigma-point UKF, plus a Monte Carlo NEES consistency
check used to validate the TypeScript filters in src/sim/navigationFilter.ts.
"""

from __future__ import annotations

import json
import math
from http.server import BaseHTTPRequestHandler


# ------------------------------- linear algebra -------------------------------


def identity(n):
    return [[1.0 if i == j else 0.0 for j in range(n)] for i in range(n)]


def diag(values):
    n = len(values)
    return [[values[i] if i == j else 0.0 for j in range(n)] for i in range(n)]


def mat_mul(A, B):
    n, m, p = len(A), len(B[0]), len(B)
    return [[sum(A[i][k] * B[k][j] for k in range(p)) for j in range(m)] for i in range(n)]


def transpose(A):
    return [list(row) for row in zip(*A)]


def mat_add(A, B):
    return [[A[i][j] + B[i][j] for j in range(len(A[0]))] for i in range(len(A))]


def mat_sub(A, B):
    return [[A[i][j] - B[i][j] for j in range(len(A[0]))] for i in range(len(A))]


def mat_vec(A, v):
    return [sum(row[j] * v[j] for j in range(len(v))) for row in A]


def invert(A):
    n = len(A)
    M = [row[:] + identity(n)[i] for i, row in enumerate(A)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(M[r][col]))
        if abs(M[pivot][col]) < 1e-14:
            return None
        M[col], M[pivot] = M[pivot], M[col]
        p = M[col][col]
        M[col] = [value / p for value in M[col]]
        for row in range(n):
            if row == col:
                continue
            factor = M[row][col]
            if factor:
                M[row] = [a - factor * b for a, b in zip(M[row], M[col])]
    return [row[n:] for row in M]


def cholesky(P):
    n = len(P)
    L = [[0.0] * n for _ in range(n)]
    for i in range(n):
        for j in range(i + 1):
            total = P[i][j] - sum(L[i][k] * L[j][k] for k in range(j))
            if i == j:
                if total <= 1e-18:
                    return None
                L[i][i] = math.sqrt(total)
            else:
                L[i][j] = total / L[j][j]
    return L


# -------------------------------- quaternions --------------------------------


def quat_normalize(q):
    n = math.sqrt(sum(c * c for c in q)) or 1.0
    return [c / n for c in q]


def quat_mul(a, b):
    return quat_normalize(
        [
            a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
            a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
            a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
        ]
    )


def quat_conj(q):
    return [q[0], -q[1], -q[2], -q[3]]


def quat_exp(v):
    angle = math.sqrt(sum(c * c for c in v))
    if angle < 1e-12:
        return quat_normalize([1.0, v[0] / 2, v[1] / 2, v[2] / 2])
    s = math.sin(angle / 2) / angle
    return [math.cos(angle / 2), v[0] * s, v[1] * s, v[2] * s]


def quat_log(q):
    q = quat_normalize(q)
    if q[0] < 0:
        q = [-c for c in q]
    v = q[1:4]
    n = math.sqrt(sum(c * c for c in v))
    if n < 1e-12:
        return [2 * v[0], 2 * v[1], 2 * v[2]]
    angle = 2 * math.atan2(n, q[0])
    return [c / n * angle for c in v]


def quat_error(a, b):
    return quat_log(quat_mul(a, quat_conj(b)))


# ---------------------------------- MEKF ------------------------------------


class Mekf:
    def __init__(self, q, bias, P, star_sigma=3e-5, gyro_noise=5e-5, bias_rw=1e-10):
        self.q = quat_normalize(q)
        self.bias = list(bias)
        self.P = [row[:] for row in P]
        self.star_sigma = star_sigma
        self.gyro_noise = gyro_noise
        self.bias_rw = bias_rw

    def predict(self, gyro, dt):
        omega = [gyro[i] - self.bias[i] for i in range(3)]
        self.q = quat_normalize(quat_mul(self.q, quat_exp([c * dt for c in omega])))
        W = [[0, -omega[2], omega[1]], [omega[2], 0, -omega[0]], [-omega[1], omega[0], 0]]
        R = mat_sub(identity(3), [[W[i][j] * dt for j in range(3)] for i in range(3)])
        coupling = [[(-dt if i == j else 0.0) for j in range(3)] for i in range(3)]
        Phi = [
            [R[0][0], R[0][1], R[0][2], coupling[0][0], coupling[0][1], coupling[0][2]],
            [R[1][0], R[1][1], R[1][2], coupling[1][0], coupling[1][1], coupling[1][2]],
            [R[2][0], R[2][1], R[2][2], coupling[2][0], coupling[2][1], coupling[2][2]],
            [0, 0, 0, 1, 0, 0],
            [0, 0, 0, 0, 1, 0],
            [0, 0, 0, 0, 0, 1],
        ]
        Q = diag([self.gyro_noise**2 * dt] * 3 + [self.bias_rw**2 * dt] * 3)
        self.P = mat_add(mat_mul(mat_mul(Phi, self.P), transpose(Phi)), Q)

    def update_star(self, measured):
        innovation = quat_error(measured, self.q)
        H = [row + [0, 0, 0] for row in identity(3)]
        R = diag([self.star_sigma**2] * 3)
        PHt = mat_mul(self.P, transpose(H))
        S = mat_add(mat_mul(H, PHt), R)
        Sinv = invert(S)
        if Sinv is None:
            return None
        K = mat_mul(PHt, Sinv)
        dx = mat_vec(K, innovation)
        self.q = quat_normalize(quat_mul(quat_exp(dx[0:3]), self.q))
        self.bias = [self.bias[i] + dx[3 + i] for i in range(3)]
        IKH = mat_sub(identity(6), mat_mul(K, H))
        self.P = mat_add(mat_mul(mat_mul(IKH, self.P), transpose(IKH)), mat_mul(mat_mul(K, R), transpose(K)))
        return {"innovation": innovation, "mahalanobis": sum(innovation[i] * mat_vec(Sinv, innovation)[i] for i in range(3))}

    def attitude_sigma(self):
        return [math.sqrt(max(self.P[i][i], 0.0)) for i in range(3)]


# ----------------------------------- UKF ------------------------------------


class Ukf:
    def __init__(self, x, P, alpha=1e-3, beta=2.0, kappa=0.0):
        self.x = list(x)
        self.P = [row[:] for row in P]
        self.n = len(x)
        self.alpha, self.beta, self.kappa = alpha, beta, kappa
        self.lam = alpha * alpha * (self.n + kappa) - self.n
        self.wm = [self.lam / (self.n + self.lam)]
        self.wc = [self.lam / (self.n + self.lam) + (1 - alpha * alpha + beta)]
        for _ in range(2 * self.n):
            self.wm.append(1 / (2 * (self.n + self.lam)))
            self.wc.append(1 / (2 * (self.n + self.lam)))

    def sigma_points(self):
        L = cholesky(self.P)
        if L is None:
            return [self.x[:]]
        scale = math.sqrt(self.n + self.lam)
        points = [self.x[:]]
        for j in range(self.n):
            offset = [L[i][j] * scale for i in range(self.n)]
            points.append([self.x[i] + offset[i] for i in range(self.n)])
            points.append([self.x[i] - offset[i] for i in range(self.n)])
        return points

    def predict(self, f, Q):
        points = [f(p) for p in self.sigma_points()]
        self.x = [sum(self.wm[k] * points[k][i] for k in range(len(points))) for i in range(self.n)]
        self.P = [[0.0] * self.n for _ in range(self.n)]
        for k, point in enumerate(points):
            diff = [point[i] - self.x[i] for i in range(self.n)]
            for i in range(self.n):
                for j in range(self.n):
                    self.P[i][j] += self.wc[k] * diff[i] * diff[j]
        self.P = mat_add(self.P, Q)

    def update(self, h, z, R):
        points = self.sigma_points()
        transformed = [h(p) for p in points]
        m = len(z)
        mean = [sum(self.wm[k] * transformed[k][i] for k in range(len(transformed))) for i in range(m)]
        S = [[0.0] * m for _ in range(m)]
        cross = [[0.0] * m for _ in range(self.n)]
        for k, point in enumerate(transformed):
            dz = [point[i] - mean[i] for i in range(m)]
            dx = [points[k][i] - self.x[i] for i in range(self.n)]
            for i in range(m):
                for j in range(m):
                    S[i][j] += self.wc[k] * dz[i] * dz[j]
            for i in range(self.n):
                for j in range(m):
                    cross[i][j] += self.wc[k] * dx[i] * dz[j]
        for i in range(m):
            S[i][i] += R[i][i]
        innovation = [z[i] - mean[i] for i in range(m)]
        Sinv = invert(S)
        if Sinv is None:
            return None
        K = mat_mul(cross, Sinv)
        dx = mat_vec(K, innovation)
        self.x = [self.x[i] + dx[i] for i in range(self.n)]
        self.P = mat_sub(self.P, mat_mul(mat_mul(K, S), transpose(K)))
        mahalanobis = sum(innovation[i] * mat_vec(Sinv, innovation)[i] for i in range(m))
        return {"innovation": innovation, "mahalanobis": mahalanobis}


# ------------------------------- consistency --------------------------------


def lcg(seed):
    state = seed

    def nxt():
        nonlocal state
        state = (state * 6364136223846793005 + 1442695040888963407) % (2**64)
        return (state >> 11) / float(1 << 53)

    return nxt


def gaussian(rand):
    u = max(rand(), 1e-12)
    v = rand()
    return math.sqrt(-2 * math.log(u)) * math.cos(2 * math.pi * v)


def _sample(rand, sigma):
    return [sigma * gaussian(rand) for _ in range(3)]


def run_validation(payload):
    runs = int(payload.get("runs", 24))
    if runs < 1 or runs > 200:
        raise ValueError("runs must be in [1, 200]")
    seed = int(payload.get("seed", 2026))
    star_sigma = float(payload.get("starSigma", 3e-5))
    gyro_noise = float(payload.get("gyroNoise", 5e-5))
    bias_rw = float(payload.get("biasRandomWalk", 1e-10))
    dt = float(payload.get("dt", 0.05))
    steps = int(payload.get("steps", 300))
    if steps < 10 or steps > 5000:
        raise ValueError("steps must be in [10, 5000]")
    p0_att = 0.5
    p0_bias = 0.02
    mekf_nees = 0.0
    mekf_count = 0
    ukf_nees = 0.0
    ukf_count = 0
    for run in range(runs):
        rand = lcg(seed + run * 7919)
        # Truth starts from the same prior the filter assumes, so NEES is
        # calibrated from the first sample.
        truth_q = quat_normalize(quat_exp(_sample(rand, p0_att)))
        truth_bias = _sample(rand, p0_bias)
        mekf = Mekf(
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            diag([p0_att**2] * 3 + [p0_bias**2] * 3),
            star_sigma=star_sigma,
            gyro_noise=gyro_noise,
            bias_rw=bias_rw,
        )
        F = [[1.0, dt], [0.0, 1.0]]
        Q = diag([1e-6 * dt, 1e-4 * dt])
        truth = [0.05 * gaussian(rand), 0.5 * gaussian(rand)]
        ukf = Ukf([0.0, 1.0], identity(2))
        for step in range(steps):
            # Attitude truth follows the same model the filter assumes.
            process = [math.sqrt(gyro_noise**2 / dt) * gaussian(rand) for _ in range(3)]
            truth_q = quat_mul(
                truth_q,
                quat_exp([(truth_bias[i] + process[i]) * dt for i in range(3)]),
            )
            truth_bias = [truth_bias[i] + math.sqrt(bias_rw**2 * dt) * gaussian(rand) for i in range(3)]
            gyro = [truth_bias[i] + process[i] + math.sqrt(gyro_noise**2 / dt) * gaussian(rand) for i in range(3)]
            mekf.predict(gyro, dt)
            measured = quat_mul(quat_exp(_sample(rand, star_sigma)), truth_q)
            mekf.update_star(measured)
            if step % 10 == 0 and step > 0:
                error = quat_error(mekf.q, truth_q)
                P = [row[:3] for row in mekf.P[:3]]
                Pinv = invert(P)
                if Pinv is not None:
                    mekf_nees += sum(error[i] * mat_vec(Pinv, error)[i] for i in range(3)) / 3
                    mekf_count += 1
            # Linear UKF check: x' = F x + w, z = H x + v, truth driven by w.
            process_noise = [
                math.sqrt(Q[0][0]) * gaussian(rand),
                math.sqrt(Q[1][1]) * gaussian(rand),
            ]
            truth = [F[0][0] * truth[0] + F[0][1] * truth[1] + process_noise[0], truth[1] + process_noise[1]]
            ukf.predict(lambda x: mat_vec(F, x), Q)
            z = [truth[0] + 0.01 * gaussian(rand)]
            ukf.update(lambda x: [x[0]], z, [[0.01**2]])
            if step % 10 == 0 and step > 0:
                error = [ukf.x[i] - truth[i] for i in range(2)]
                Pinv = invert(ukf.P)
                if Pinv is not None:
                    ukf_nees += sum(error[i] * mat_vec(Pinv, error)[i] for i in range(2)) / 2
                    ukf_count += 1
    mean_mekf = mekf_nees / max(mekf_count, 1)
    mean_ukf = ukf_nees / max(ukf_count, 1)
    return {
        "mekfNees": mean_mekf,
        "ukfNees": mean_ukf,
        "runs": runs,
        "samples": mekf_count,
        "mekfConsistent": 0.2 <= mean_mekf <= 5.0,
        "ukfConsistent": 0.2 <= mean_ukf <= 5.0,
        "note": "NEES averages near one indicate a consistent covariance",
    }


class handler(BaseHTTPRequestHandler):
    """Vercel Python entrypoint."""

    def _send(self, status, body):
        raw = json.dumps(body).encode("utf-8")
        self.send_response(status)
        self.send_header("content-type", "application/json")
        self.send_header("cache-control", "no-store")
        self.send_header("content-length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self):  # noqa: N802
        self._send(200, {"service": "aether-lab-nav-filters", "method": "POST"})

    def do_POST(self):  # noqa: N802
        try:
            length = int(self.headers.get("content-length") or 0)
            if length <= 0 or length > 200_000:
                self._send(422, {"error": "invalid content length"})
                return
            payload = json.loads(self.rfile.read(length).decode("utf-8"))
            if not isinstance(payload, dict):
                self._send(422, {"error": "JSON object required"})
                return
            self._send(200, run_validation(payload))
        except (ValueError, TypeError, KeyError, json.JSONDecodeError) as exc:
            self._send(400, {"error": f"bad request: {exc}"})
        except Exception as exc:  # pragma: no cover - defensive
            self._send(500, {"error": f"filter failure: {exc}"})
