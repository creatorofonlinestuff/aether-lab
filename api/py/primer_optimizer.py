"""AetherLab exact L1 impulsive Δv optimizer.

Vercel Python serverless function: POST /api/py/primer_optimizer
Solves min ||u||_1 subject to A u = b by complete basic-solution
enumeration with a dual certificate, mirroring src/sim/primerVector.ts.
"""

from __future__ import annotations

import itertools
import json
import math
from http.server import BaseHTTPRequestHandler


def _solve(M, b):
    n = len(b)
    m = [row[:] + [b[i]] for i, row in enumerate(M)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(m[r][col]))
        if abs(m[pivot][col]) < 1e-18:
            return None
        m[col], m[pivot] = m[pivot], m[col]
        p = m[col][col]
        m[col] = [value / p for value in m[col]]
        for row in range(n):
            if row == col:
                continue
            factor = m[row][col]
            if factor:
                m[row] = [a - factor * b for a, b in zip(m[row], m[col])]
    return [row[n] for row in m]


def _least_squares(A, b):
    cols = len(A[0])
    G = [[0.0] * cols for _ in range(cols)]
    rhs = [0.0] * cols
    for i, row in enumerate(A):
        for a in range(cols):
            rhs[a] += row[a] * b[i]
            for c in range(cols):
                G[a][c] += row[a] * row[c]
    for a in range(cols):
        G[a][a] += 1e-14
    return _solve(G, rhs)


def solve_l1(A, b):
    """Exact min-L1 solution with a verified dual certificate, or None."""
    rows = len(A)
    cols = len(A[0])
    best = None
    for size in range(1, min(rows, cols) + 1):
        for support in itertools.combinations(range(cols), size):
            As = [[row[index] for index in support] for row in A]
            u = _least_squares(As, b)
            if u is None or any(abs(value) < 1e-10 for value in u):
                continue
            mapped = [sum(As[i][k] * u[k] for k in range(size)) for i in range(rows)]
            if math.hypot(*[mapped[i] - b[i] for i in range(rows)]) > 1e-8 * (1 + math.hypot(*b)):
                continue
            cost = sum(abs(value) for value in u)
            if best is not None and cost >= best["cost"]:
                continue
            signs = [math.copysign(1.0, value) for value in u]
            G = [[sum(As[r][a] * As[r][c] for r in range(rows)) + (1e-14 if a == c else 0.0) for c in range(size)] for a in range(size)]
            w = _solve(G, signs)
            if w is None:
                continue
            y = [sum(As[r][k] * w[k] for k in range(size)) for r in range(rows)]
            max_dual = max(abs(sum(A[i][c] * y[i] for i in range(rows))) for c in range(cols))
            if max_dual > 1 + 1e-7:
                continue
            if abs(sum(b[i] * y[i] for i in range(rows)) - cost) > 1e-7 * (1 + cost):
                continue
            full = [0.0] * cols
            for k, index in enumerate(support):
                full[index] = u[k]
            best = {"u": full, "cost": cost, "dual": y, "support": list(support)}
    return best


def run_optimizer(payload):
    A = payload.get("A")
    b = payload.get("b")
    if not isinstance(A, list) or not A or not all(isinstance(row, list) for row in A):
        raise ValueError("A must be a non-empty matrix")
    rows = len(A)
    if any(len(row) != len(A[0]) for row in A):
        raise ValueError("A rows must have equal length")
    if len(A) > 12 or len(A[0]) > 24:
        raise ValueError("A is limited to 12x24")
    if not isinstance(b, list) or len(b) != rows:
        raise ValueError("b must have one entry per row of A")
    A = [[float(value) for value in row] for row in A]
    b = [float(value) for value in b]
    if not all(math.isfinite(value) for row in A for value in row) or not all(math.isfinite(value) for value in b):
        raise ValueError("A and b must be finite")
    solution = solve_l1(A, b)
    if solution is None:
        return {"feasible": False, "u": None, "cost": None, "dual": None}
    residual = [sum(A[i][j] * solution["u"][j] for j in range(len(A[0]))) - b[i] for i in range(rows)]
    return {
        "feasible": True,
        "u": solution["u"],
        "cost": solution["cost"],
        "dual": solution["dual"],
        "support": solution["support"],
        "residualNorm": math.hypot(*residual),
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
        self._send(200, {"service": "aether-lab-primer-optimizer", "method": "POST"})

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
            self._send(200, run_optimizer(payload))
        except (ValueError, TypeError, KeyError, json.JSONDecodeError) as exc:
            self._send(400, {"error": f"bad request: {exc}"})
        except Exception as exc:  # pragma: no cover - defensive
            self._send(500, {"error": f"optimizer failure: {exc}"})
