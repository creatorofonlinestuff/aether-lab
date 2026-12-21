"""Multi-revolution Lambert solver (Python parity surface).

Mirrors src/sim/multiRevLambert.ts: branch-aware universal time-of-flight
equation with an analytic derivative and a safeguarded Newton corrector.
"""

from __future__ import annotations

import math


def stumpff_with_derivative(z):
    if z > 1e-8:
        s = math.sqrt(z)
        C = (1 - math.cos(s)) / (s * s)
        S = (s - math.sin(s)) / (s * s * s)
        dCds = (s * math.sin(s) - 2 * (1 - math.cos(s))) / (s * s * s)
        dSds = (s * (1 - math.cos(s)) - 3 * (s - math.sin(s))) / (s * s * s * s)
        return C, S, dCds / (2 * s), dSds / (2 * s)
    if z < -1e-8:
        s = math.sqrt(-z)
        C = (math.cosh(s) - 1) / (s * s)
        S = (math.sinh(s) - s) / (s * s * s)
        dCds = (s * math.sinh(s) - 2 * (math.cosh(s) - 1)) / (s * s * s)
        dSds = (s * (math.cosh(s) - 1) - 3 * (math.sinh(s) - s)) / (s * s * s * s)
        return C, S, -dCds / (2 * s), -dSds / (2 * s)
    C = 0.5 - z / 24 + (z * z) / 720 - (z * z * z) / 40320
    S = 1 / 6 - z / 120 + (z * z) / 5040 - (z * z * z) / 362880
    return C, S, -1 / 24 + z / 360 - (z * z) / 13440, -1 / 120 + z / 2520 - (z * z) / 120960


def _norm(v):
    return math.sqrt(sum(c * c for c in v))


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def _geometry(r1_vec, r2_vec, mu, prograde):
    r1 = _norm(r1_vec)
    r2 = _norm(r2_vec)
    if r1 < 1e-9 or r2 < 1e-9 or mu <= 0:
        return None
    cos_theta = min(1.0, max(-1.0, _dot(r1_vec, r2_vec) / (r1 * r2)))
    transfer_angle = math.acos(cos_theta)
    cross_z = r1_vec[0] * r2_vec[1] - r1_vec[1] * r2_vec[0]
    short_way = cross_z >= 0 if prograde else cross_z < 0
    if not short_way:
        transfer_angle = 2 * math.pi - transfer_angle
    if abs(transfer_angle - math.pi) < 1e-8:
        return None
    A = math.sin(transfer_angle) * math.sqrt((r1 * r2) / (1 - cos_theta))
    return {"r1": r1, "r2": r2, "A": A, "sqrtMu": math.sqrt(mu), "transferAngle": transfer_angle}


def tof_function(z, geometry):
    C, S, dC, dS = stumpff_with_derivative(z)
    if not (C > 1e-14):
        return None
    sqrtC = math.sqrt(C)
    Q = (z * S - 1) / sqrtC
    y = geometry["r1"] + geometry["r2"] + geometry["A"] * Q
    if not (y > 0):
        return None
    Y = y / C
    value = Y ** 1.5 * S + geometry["A"] * math.sqrt(y)
    dQ = (S + z * dS - ((z * S - 1) * dC) / (2 * C)) / sqrtC
    y_prime = geometry["A"] * dQ
    Y_prime = y_prime / C - (y * dC) / (C * C)
    derivative = 1.5 * math.sqrt(Y) * Y_prime * S + Y ** 1.5 * dS + (geometry["A"] * y_prime) / (2 * math.sqrt(y))
    return {"y": y, "value": value, "derivative": derivative}


def solve_lambert_multi_rev(r1_vec, r2_vec, tof, mu, revolutions=0, branch="right", prograde=True,
                            max_iterations=80, tolerance=1e-11):
    geometry = _geometry(r1_vec, r2_vec, mu, prograde)
    if geometry is None or tof <= 0:
        return None
    revolutions = max(0, int(math.floor(revolutions)))
    target = geometry["sqrtMu"] * tof
    lower = -4 * math.pi * math.pi if revolutions == 0 else (2 * math.pi * revolutions) ** 2
    upper = (2 * math.pi * (revolutions + 1)) ** 2
    epsilon = 1e-9 * max(1.0, upper - lower)

    samples = 96
    z_star = lower + epsilon
    min_value = math.inf
    grid = []
    for k in range(samples + 1):
        z = lower + epsilon + ((upper - lower - 2 * epsilon) * k) / samples
        evaluation = tof_function(z, geometry)
        if evaluation is None:
            continue
        grid.append({"z": z, "value": evaluation["value"]})
        if evaluation["value"] < min_value:
            min_value = evaluation["value"]
            z_star = z
    if revolutions > 0 and target < min_value:
        return None

    candidates = [entry for entry in grid if revolutions == 0 or (entry["z"] <= z_star if branch == "left" else entry["z"] >= z_star)]
    bracket = None
    if revolutions == 0:
        last = grid[-1] if grid else None
        if last is not None and last["value"] > target:
            bracket = (lower + epsilon, upper - epsilon)
    else:
        for k in range(1, len(candidates)):
            a = candidates[k - 1]
            b = candidates[k]
            if (a["value"] - target) * (b["value"] - target) <= 0:
                bracket = (a["z"], b["z"])
                break
    if bracket is None:
        return None

    lo, hi = bracket
    flo = (tof_function(lo, geometry) or {"value": math.nan})["value"] - target
    z = 0.5 * (lo + hi)
    iterations = 0
    derivative = 0.0
    for iterations in range(max_iterations):
        evaluation = tof_function(z, geometry)
        if evaluation is None:
            z = 0.5 * (lo + hi)
            continue
        residual = evaluation["value"] - target
        derivative = evaluation["derivative"]
        if abs(residual) < tolerance * max(1.0, target):
            break
        nxt = z - residual / (abs(derivative) if abs(derivative) > 1e-14 else 1e-14)
        if not math.isfinite(nxt) or nxt <= lo or nxt >= hi:
            nxt = 0.5 * (lo + hi)
        if (residual > 0) == (flo > 0):
            lo = z
            flo = residual
        else:
            hi = z
        z = nxt

    final = tof_function(z, geometry)
    if final is None or abs(final["value"] - target) > 1e-6 * max(1.0, target):
        return None
    y = final["y"]
    f = 1 - y / geometry["r1"]
    g = geometry["A"] * math.sqrt(y / mu)
    gdot = 1 - y / geometry["r2"]
    if abs(g) < 1e-14:
        return None
    v1 = [(r2_vec[i] - f * r1_vec[i]) / g for i in range(3)]
    v2 = [(gdot * r2_vec[i] - r1_vec[i]) / g for i in range(3)]
    return {
        "v1": v1,
        "v2": v2,
        "revolutions": revolutions,
        "branch": branch,
        "z": z,
        "iterations": iterations,
        "transferAngleRad": geometry["transferAngle"],
        "tofDerivative": final["derivative"],
    }
