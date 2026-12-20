"""AetherLab 6-state Extended Kalman Filter for orbit determination.

Vercel Python serverless function: POST /api/py/kalman_orbit
Estimates position/velocity from noisy ground-station range and Doppler
range-rate measurements. Pure standard library, deterministic.
"""

from __future__ import annotations

import json
import math
from http.server import BaseHTTPRequestHandler

MU_EARTH = 398600.4418
R_EARTH = 6378.137


def norm3(v):
    return math.sqrt(sum(c * c for c in v))


def mat_mul(A, B):
    n, m, p = len(A), len(B[0]), len(B)
    return [[sum(A[i][k] * B[k][j] for k in range(p)) for j in range(m)] for i in range(n)]


def mat_add(A, B):
    return [[A[i][j] + B[i][j] for j in range(len(A[0]))] for i in range(len(A))]


def transpose(A):
    return [list(row) for row in zip(*A)]


def identity(n):
    return [[1.0 if i == j else 0.0 for j in range(n)] for i in range(n)]


def diag(values):
    n = len(values)
    return [[values[i] if i == j else 0.0 for j in range(n)] for i in range(n)]


def invert(A):
    """Gauss-Jordan inverse with partial pivoting; returns None if singular."""
    n = len(A)
    M = [row[:] + identity(n)[i] for i, row in enumerate(A)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(M[r][col]))
        if abs(M[pivot][col]) < 1e-12:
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


def derivative(state):
    r = state[0:3]
    rr = max(norm3(r), 1e-9)
    k = -MU_EARTH / (rr * rr * rr)
    return [state[3], state[4], state[5], k * r[0], k * r[1], k * r[2]]


def rk4(f, state, dt, steps=4):
    h = dt / steps
    s = list(state)
    for _ in range(steps):
        k1 = f(s)
        k2 = f([v + h / 2 * k for v, k in zip(s, k1)])
        k3 = f([v + h / 2 * k for v, k in zip(s, k2)])
        k4 = f([v + h * k for v, k in zip(s, k3)])
        s = [v + h / 6 * (a + 2 * b + 2 * c + d) for v, a, b, c, d in zip(s, k1, k2, k3, k4)]
    return s


def propagate(state, dt):
    return rk4(derivative, state, dt)


def jacobian(f, x, eps=1e-3):
    base = f(x)
    J = [[0.0] * len(x) for _ in range(len(base))]
    for j in range(len(x)):
        xp = x[:]
        xp[j] += eps
        fp = f(xp)
        for i in range(len(base)):
            J[i][j] = (fp[i] - base[i]) / eps
    return J


def predict(state, P, dt, q_pos, q_vel):
    F = jacobian(lambda x: propagate(x, dt), state, 1e-3)
    Q = diag([q_pos] * 3 + [q_vel] * 3)
    P = mat_add(mat_mul(mat_mul(F, P), transpose(F)), Q)
    return propagate(state, dt), P


def update(state, P, ground, meas_range, meas_rate, sigma_range, sigma_rate):
    r = state[0:3]
    v = state[3:6]
    rel = [r[i] - ground[i] for i in range(3)]
    rho = max(norm3(rel), 1e-9)
    rho_dot = sum(rel[i] * v[i] for i in range(3)) / rho
    h = [rho, rho_dot]
    H = [[0.0] * 6 for _ in range(2)]
    for i in range(3):
        H[0][i] = rel[i] / rho
        H[1][i] = v[i] / rho - sum(rel[j] * v[j] for j in range(3)) * rel[i] / rho**3
        H[1][i + 3] = rel[i] / rho
    R = diag([sigma_range**2, sigma_rate**2])
    y = [meas_range - h[0], meas_rate - h[1]]
    PHt = mat_mul(P, transpose(H))
    S = mat_add(mat_mul(H, PHt), R)
    Sinv = invert(S)
    if Sinv is None:
        return state, P, y, position_sigma(P)
    K = mat_mul(PHt, Sinv)
    state = [state[i] + K[i][0] * y[0] + K[i][1] * y[1] for i in range(6)]
    IKH = [[(1.0 if i == j else 0.0) - (K[i][0] * H[0][j] + K[i][1] * H[1][j]) for j in range(6)] for i in range(6)]
    P = mat_add(mat_mul(mat_mul(IKH, P), transpose(IKH)), mat_mul(mat_mul(K, R), transpose(K)))
    return state, P, y, position_sigma(P)


def position_sigma(P):
    return math.sqrt(max(0.0, P[0][0] + P[1][1] + P[2][2]))


def run_ekf(payload):
    state = [float(x) for x in payload.get("state", [R_EARTH + 400, 0, 0, 0, 7.67, 0.5])]
    if len(state) != 6 or not all(math.isfinite(x) for x in state):
        raise ValueError("state must be 6 finite numbers")
    p0 = [float(x) for x in payload.get("p0Diag", [25, 25, 25, 1e-2, 1e-2, 1e-2])]
    P = diag(p0)
    q_pos = float(payload.get("processPosKm", 0.2))
    q_vel = float(payload.get("processVelKmS", 1e-4))
    sigma_range = float(payload.get("sigmaRangeKm", 0.8))
    sigma_range_rate = float(payload.get("sigmaRangeRateKmS", 0.001))
    measurements = payload.get("measurements", [])
    if not isinstance(measurements, list) or len(measurements) > 500:
        raise ValueError("measurements must be a list of at most 500 items")
    trace_history = [sum(P[i][i] for i in range(6))]
    innovations = []
    for m in measurements:
        ground = [float(x) for x in m.get("ground", [R_EARTH, 0, 0])]
        if len(ground) != 3:
            raise ValueError("ground must be [x, y, z]")
        dt = float(m.get("dt", 60))
        state, P = predict(state, P, dt, q_pos, q_vel)
        state, P, y, sigma = update(
            state,
            P,
            ground,
            float(m["rangeKm"]),
            float(m["rangeRateKmS"]),
            sigma_range,
            sigma_range_rate,
        )
        trace_history.append(sum(P[i][i] for i in range(6)))
        innovations.append({"range": y[0], "rangeRate": y[1], "positionSigmaKm": sigma})
    return {
        "estimate": state,
        "covarianceTrace": sum(P[i][i] for i in range(6)),
        "positionSigmaKm": position_sigma(P),
        "traceHistory": trace_history,
        "innovations": innovations,
        "updates": len(measurements),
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
        self._send(200, {"service": "aether-lab-kalman-orbit", "method": "POST"})

    def do_POST(self):  # noqa: N802
        try:
            length = int(self.headers.get("content-length") or 0)
            if length <= 0 or length > 400_000:
                self._send(422, {"error": "invalid content length"})
                return
            payload = json.loads(self.rfile.read(length).decode("utf-8"))
            if not isinstance(payload, dict):
                self._send(422, {"error": "JSON object required"})
                return
            self._send(200, run_ekf(payload))
        except (ValueError, TypeError, KeyError, json.JSONDecodeError) as exc:
            self._send(400, {"error": f"bad request: {exc}"})
        except Exception as exc:  # pragma: no cover - defensive
            self._send(500, {"error": f"filter failure: {exc}"})
