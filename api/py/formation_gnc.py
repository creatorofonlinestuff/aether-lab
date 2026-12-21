"""AetherLab Tschauner-Hempel formation GNC validation.

Vercel Python serverless function: POST /api/py/formation_gnc
Independent pure-standard-library TH STM, DARE solver and LQR gain used to
cross-check src/sim/formationGnc.ts.
"""

from __future__ import annotations

import json
import math
from http.server import BaseHTTPRequestHandler


def identity(n):
    return [[1.0 if i == j else 0.0 for j in range(n)] for i in range(n)]


def mat_mul(A, B):
    n, p, m = len(A), len(B), len(B[0])
    return [[sum(A[i][k] * B[k][j] for k in range(p)) for j in range(m)] for i in range(n)]


def transpose(A):
    return [list(row) for row in zip(*A)]


def mat_add(A, B):
    return [[A[i][j] + B[i][j] for j in range(len(A[0]))] for i in range(len(A))]


def mat_vec(A, v):
    return [sum(row[j] * v[j] for j in range(len(v))) for row in A]


def solve(A, b):
    n = len(b)
    M = [row[:] + [b[i]] for i, row in enumerate(A)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(M[r][col]))
        if abs(M[pivot][col]) < 1e-18:
            return None
        M[col], M[pivot] = M[pivot], M[col]
        p = M[col][col]
        M[col] = [value / p for value in M[col]]
        for row in range(n):
            if row == col:
                continue
            factor = M[row][col]
            if factor:
                M[row] = [a - factor * bb for a, bb in zip(M[row], M[col])]
    return [row[n] for row in M]


def th_jacobian(e, theta):
    r = 1 + e * math.cos(theta)
    k = (1 - e * e) ** 3 / r**4
    l = -2 * e * math.sin(theta) / r
    return [
        [0, 0, 0, 1, 0, 0],
        [0, 0, 0, 0, 1, 0],
        [0, 0, 0, 0, 0, 1],
        [1 + 2 * k, l, 0, -l, 2, 0],
        [-l, 1 - k, 0, -2, -l, 0],
        [0, 0, -k, 0, 0, -l],
    ]


def th_variational(theta, y, e, mu, a):
    r = a * (1 + e * math.cos(theta))
    p = a * (1 - e * e)
    theta_dot_sq = mu * p / r**4
    jac = th_jacobian(e, theta)
    x = y[0:6]
    jx = mat_vec(jac, x)
    out = [x[3], x[4], x[5], jx[3], jx[4], jx[5]]
    for i in range(6):
        for j in range(6):
            out.append(sum(jac[i][k] * y[6 + k * 6 + j] for k in range(6)))
    for i in range(6):
        for j in range(3):
            seed = 1.0 / theta_dot_sq if i >= 3 and i - 3 == j else 0.0
            out.append(seed + sum(jac[i][k] * y[42 + k * 3 + j] for k in range(6)))
    return out


def rk4_step(f, t, y, h):
    k1 = f(t, y)
    k2 = f(t + h / 2, [v + h / 2 * k for v, k in zip(y, k1)])
    k3 = f(t + h / 2, [v + h / 2 * k for v, k in zip(y, k2)])
    k4 = f(t + h, [v + h * k for v, k in zip(y, k3)])
    return [v + h / 6 * (a + 2 * b + 2 * c + d) for v, a, b, c, d in zip(y, k1, k2, k3, k4)]


def th_propagate(mu, a, e, state0, theta0, theta1, steps=8):
    y = [0.0] * 60
    for i in range(6):
        y[i] = state0[i]
        y[6 + i * 6 + i] = 1.0
    h = (theta1 - theta0) / steps
    t = theta0
    f = lambda theta, state: th_variational(theta, state, e, mu, a)
    for _ in range(steps):
        y = rk4_step(f, t, y, h)
        t += h
    stm = [[y[6 + i * 6 + j] for j in range(6)] for i in range(6)]
    control = [[y[42 + i * 3 + j] for j in range(3)] for i in range(6)]
    return y[0:6], stm, control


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


def _invert(A):
    n = len(A)
    columns = []
    for col in range(n):
        solution = solve(A, [1.0 if row == col else 0.0 for row in range(n)])
        if solution is None:
            return None
        columns.append(solution)
    return [[columns[j][i] for j in range(n)] for i in range(n)]


def lqr_gain(A, B, Q, R):
    P, iterations, residual = solve_dare(A, B, Q, R)
    BtP = mat_mul(transpose(B), P)
    S = mat_add(R, mat_mul(BtP, B))
    Sinv = _invert(S)
    if Sinv is None:
        raise ValueError("singular control matrix")
    K = mat_mul(Sinv, mat_mul(BtP, A))
    return K, P, iterations, residual


def run_formation(payload):
    mu = float(payload.get("mu", 398600.4418))
    a = float(payload.get("a", 10000.0))
    e = float(payload.get("e", 0.3))
    theta = float(payload.get("theta", 0.0))
    dtheta = float(payload.get("dTheta", 0.1))
    q_pos = float(payload.get("qPosition", 1.0))
    q_vel = float(payload.get("qVelocity", 10.0))
    r_ctrl = float(payload.get("rControl", 1e-4))
    if not (0 <= e < 0.95) or a <= 0 or mu <= 0 or dtheta <= 0 or dtheta > 1.0:
        raise ValueError("invalid formation parameters")
    state, stm, control = th_propagate(mu, a, e, [0.0] * 6, theta, theta + dtheta)
    Q = [[q_pos if i == j and i < 3 else q_vel if i == j else 0.0 for j in range(6)] for i in range(6)]
    R = [[r_ctrl if i == j else 0.0 for j in range(3)] for i in range(3)]
    K, P, iterations, residual = lqr_gain(stm, control, Q, R)
    # One-step Lyapunov check of the closed loop.
    Acl = [[stm[i][j] - sum(control[i][l] * K[l][j] for l in range(3)) for j in range(6)] for i in range(6)]
    x = [-40.0, 25.0, -12.0, 0.001, 0.0, 0.0]
    before = sum(x[i] * mat_vec(P, x)[i] for i in range(6))
    next = mat_vec(Acl, x)
    after = sum(next[i] * mat_vec(P, next)[i] for i in range(6))
    return {
        "state": state,
        "stm": stm,
        "controlInfluence": control,
        "gain": K,
        "dareIterations": iterations,
        "dareResidual": residual,
        "lyapunovBefore": before,
        "lyapunovAfter": after,
        "stabilizing": after < before,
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
        self._send(200, {"service": "aether-lab-formation-gnc", "method": "POST"})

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
            self._send(200, run_formation(payload))
        except (ValueError, TypeError, KeyError, json.JSONDecodeError) as exc:
            self._send(400, {"error": f"bad request: {exc}"})
        except Exception as exc:  # pragma: no cover - defensive
            self._send(500, {"error": f"formation failure: {exc}"})
