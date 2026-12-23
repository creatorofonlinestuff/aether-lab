"""RTN conjunction screening and avoidance kernels (Python parity surface).

Mirrors src/sim/rtnConjunction.ts against shared/rtn-conjunction-vectors.json:
instantaneous RTN frame with transport-theorem relative velocity, Brent TCA on
SGP4/SDP4 arcs, 3D B-plane covariance projection with Gauss-Legendre collision
probability, and a minimum-delta-v Clohessy-Wiltshire avoidance burn.

Units: km, km/s, s, rad.
"""

from __future__ import annotations

import math

from sgp4_kernel import sgp4, twoline2satrec

EARTH_ROTATION_RAD_S = 7.292115e-5

_TWO_PI = 2.0 * math.pi
_QUADRATURE_ORDER = 32
_quadrature_cache = None


def rtn_basis(r, v):
    radial = _unit(r)
    normal = _unit(_cross(r, v))
    transverse = _cross(normal, radial)
    return radial, transverse, normal


def eci_to_rtn(basis, vector):
    return [_dot(axis, vector) for axis in basis]


def relative_rtn_state(r, v, delta_r, delta_v, omega=EARTH_ROTATION_RAD_S):
    basis = rtn_basis(r, v)
    transported = [
        delta_v[0] + omega * delta_r[1],
        delta_v[1] - omega * delta_r[0],
        delta_v[2],
    ]
    return {"deltaR": eci_to_rtn(basis, delta_r), "deltaV": eci_to_rtn(basis, transported)}


def make_sgp4_propagator(line1, line2):
    record = twoline2satrec(line1, line2)

    def propagate(time_s):
        return sgp4(record, time_s / 60.0)

    return propagate


def brent_root(f, lo, hi, tolerance=1e-6, max_iterations=80):
    a, b = lo, hi
    fa, fb = f(a), f(b)
    if fa * fb > 0:
        return {"root": float("nan"), "fRoot": fa if fa == 0 else fb, "iterations": 0}
    if abs(fa) < abs(fb):
        a, b = b, a
        fa, fb = fb, fa
    c, fc = a, fa
    d = e = b - a
    for iteration in range(1, max_iterations + 1):
        if abs(fb) < tolerance or abs(b - a) < tolerance:
            return {"root": b, "fRoot": fb, "iterations": iteration}
        if fb * fc > 0:
            c, fc = a, fa
            d = e = b - a
        if abs(fc) < abs(fb):
            a, b, c = b, c, b
            fa, fb, fc = fb, fc, fb
        tol = 1e-12 * abs(b) + tolerance
        m = 0.5 * (c - b)
        if abs(m) <= tol:
            return {"root": b, "fRoot": fb, "iterations": iteration}
        if abs(e) >= tol and abs(fa) > abs(fb):
            s = fb / fa
            if a == c:
                p = 2 * m * s
                q = 1 - s
            else:
                qa = fa / fc
                r = fb / fc
                p = s * (2 * m * qa * (qa - r) - (b - a) * (r - 1))
                q = (qa - 1) * (r - 1) * (s - 1)
            if p > 0:
                q = -q
            p = abs(p)
            if 2 * p < min(3 * m * q - abs(tol * q), abs(e * q)):
                e = d
                d = p / q
            else:
                d = m
                e = m
        else:
            d = m
            e = m
        a, fa = b, fb
        b = b + d if abs(d) > tol else b + (tol if m > 0 else -tol)
        fb = f(b)
    return {"root": b, "fRoot": fb, "iterations": max_iterations}


def refine_tca(primary, secondary, lo, hi, samples=64):
    def range_rate(time_s):
        sa = primary(time_s)
        sb = secondary(time_s)
        if sa is None or sb is None:
            return float("nan")
        dr = _sub(sa[0], sb[0])
        dv = _sub(sa[1], sb[1])
        rng = _norm(dr)
        return _dot(dr, dv) / rng if rng > 1e-12 else 0.0

    step = (hi - lo) / samples
    bracket_lo = bracket_hi = float("nan")
    previous = range_rate(lo)
    for index in range(1, samples + 1):
        time_s = lo + index * step
        value = range_rate(time_s)
        if math.isfinite(previous) and math.isfinite(value) and previous < 0 and value >= 0:
            bracket_lo, bracket_hi = time_s - step, time_s
            break
        previous = value
    if not math.isfinite(bracket_lo):
        return None
    found = brent_root(range_rate, bracket_lo, bracket_hi, 1e-9)
    if not math.isfinite(found["root"]):
        return None
    sa = primary(found["root"])
    sb = secondary(found["root"])
    dr = _sub(sb[0], sa[0])
    return {
        "tcaS": found["root"],
        "missKm": _norm(dr),
        "relativeVelocityKmS": _sub(sb[1], sa[1]),
        "iterations": found["iterations"],
    }


def gauss_legendre(n):
    nodes = [0.0] * n
    weights = [0.0] * n
    for i in range(n):
        x = math.cos(math.pi * (i + 0.75) / (n + 0.5))
        for _ in range(20):
            p0, p1 = 1.0, x
            for k in range(2, n + 1):
                p0, p1 = p1, ((2 * k - 1) * x * p1 - (k - 1) * p0) / k
            derivative = n * (x * p1 - p0) / (x * x - 1)
            nxt = x - p1 / derivative
            if abs(nxt - x) < 1e-15:
                x = nxt
                break
            x = nxt
        p0, p1 = 1.0, x
        for k in range(2, n + 1):
            p0, p1 = p1, ((2 * k - 1) * x * p1 - (k - 1) * p0) / k
        derivative = n * (x * p1 - p0) / (x * x - 1)
        nodes[i] = x
        weights[i] = 2.0 / ((1 - x * x) * derivative * derivative)
    return nodes, weights


def _quadrature():
    global _quadrature_cache
    if _quadrature_cache is None:
        _quadrature_cache = gauss_legendre(_QUADRATURE_ORDER)
    return _quadrature_cache


def collision_probability(xi_km, zeta_km, covariance, hard_body_km):
    cxx, cxz, czz = covariance
    determinant = cxx * czz - cxz * cxz
    if not determinant > 0 or hard_body_km <= 0:
        return 0.0
    inv = (czz / determinant, -cxz / determinant, cxx / determinant)

    def density(x, z):
        dx, dz = x - xi_km, z - zeta_km
        quadratic = inv[0] * dx * dx + 2 * inv[1] * dx * dz + inv[2] * dz * dz
        return math.exp(-0.5 * quadratic) / (2 * math.pi * math.sqrt(determinant))

    nodes, weights = _quadrature()
    total = 0.0
    for i, node_r in enumerate(nodes):
        rho = 0.5 * hard_body_km * (node_r + 1)
        wr = 0.5 * hard_body_km * weights[i]
        for j, node_phi in enumerate(nodes):
            phi = math.pi * (node_phi + 1)
            total += wr * math.pi * weights[j] * rho * density(rho * math.cos(phi), rho * math.sin(phi))
    return total


def project_b_plane(relative_position_km, relative_velocity_km_s, covariance_a_km2, covariance_b_km2):
    speed = _norm(relative_velocity_km_s)
    velocity_hat = _scale(relative_velocity_km_s, 1 / speed) if speed > 1e-9 else _unit(relative_position_km)
    xi_axis = _unit(_cross(relative_position_km, relative_velocity_km_s))
    if _norm(xi_axis) < 1e-9:
        fallback = (0.0, 0.0, 1.0) if abs(velocity_hat[2]) < 0.9 else (1.0, 0.0, 0.0)
        xi_axis = _unit(_cross(velocity_hat, fallback))
    zeta_axis = _unit(_cross(velocity_hat, xi_axis))
    miss_perp = _sub(relative_position_km, _scale(velocity_hat, _dot(relative_position_km, velocity_hat)))
    combined = [[covariance_a_km2[i][j] + covariance_b_km2[i][j] for j in range(3)] for i in range(3)]

    def project(axis):
        return [sum(axis[i] * combined[i][j] for i in range(3)) for j in range(3)]

    row_xi, row_zeta = project(xi_axis), project(zeta_axis)
    cxx = _dot(row_xi, xi_axis)
    cxz = _dot(row_xi, zeta_axis)
    czz = _dot(row_zeta, zeta_axis)
    trace = cxx + czz
    discriminant = math.sqrt(max(0.0, ((cxx - czz) / 2) ** 2 + cxz ** 2))
    return {
        "xiKm": _dot(miss_perp, xi_axis),
        "zetaKm": _dot(miss_perp, zeta_axis),
        "missKm": _norm(miss_perp),
        "covariance": [cxx, cxz, czz],
        "majorSigmaKm": math.sqrt(max(trace / 2 + discriminant, 0.0)),
        "minorSigmaKm": math.sqrt(max(trace / 2 - discriminant, 0.0)),
        "angleRad": 0.5 * math.atan2(2 * cxz, cxx - czz),
    }


def covariance_eci_km2(sigma_rtn_km, r, v):
    axes = rtn_basis(r, v)
    return [
        [sum(axes[k][i] * sigma_rtn_km[k] ** 2 * axes[k][j] for k in range(3)) for j in range(3)]
        for i in range(3)
    ]


def cw_state_transition(dt_s, mean_motion_rad_s):
    n = mean_motion_rad_s
    nt = n * dt_s
    c, s = math.cos(nt), math.sin(nt)
    return [
        [4 - 3 * c, 0, 0, s / n, 2 * (1 - c) / n, 0],
        [6 * (s - nt), 1, 0, -2 * (1 - c) / n, (4 * s - 3 * nt) / n, 0],
        [0, 0, c, 0, 0, s / n],
        [3 * n * s, 0, 0, c, 2 * s, 0],
        [6 * n * (c - 1), 0, 0, -2 * s, 4 * c - 3, 0],
        [0, 0, -n * s, 0, 0, c],
    ]


def plan_cw_avoidance(relative_position_km, relative_velocity_km_s, mean_motion_rad_s, lead_s, target_miss_km,
                      covariance=(1.0, 0.0, 1.0), hard_body_km=0.01):
    stm = cw_state_transition(lead_s, mean_motion_rad_s)
    phi_rr = [row[:3] for row in stm[:3]]
    phi_rv = [row[3:] for row in stm[:3]]
    state = list(relative_position_km) + list(relative_velocity_km_s)
    miss0 = [sum(phi_rr[i][j] * state[j] for j in range(3)) + sum(phi_rv[i][j] * state[3 + j] for j in range(3)) for i in range(3)]
    miss0_norm = _norm(miss0)
    gram = [[sum(phi_rv[i][k] * phi_rv[j][k] for k in range(3)) for j in range(3)] for i in range(3)]
    gram_inverse = _inverse3(gram)
    if miss0_norm >= target_miss_km:
        shift = (0.0, 0.0, 0.0)
    else:
        shift = _scale(miss0, (target_miss_km - miss0_norm) / max(miss0_norm, 1e-9))
    lam = [sum(gram_inverse[i][j] * shift[j] for j in range(3)) for i in range(3)]
    delta_v = [sum(phi_rv[k][i] * lam[k] for k in range(3)) for i in range(3)]
    miss1 = [miss0[i] + sum(phi_rv[i][k] * delta_v[k] for k in range(3)) for i in range(3)]
    return {
        "leadS": lead_s,
        "deltaVKms": delta_v,
        "deltaVMagnitudeKms": _norm(delta_v),
        "missBeforeKm": miss0_norm,
        "missAfterKm": _norm(miss1),
        "probabilityBefore": collision_probability(miss0[2], miss0[0], covariance, hard_body_km),
        "probabilityAfter": collision_probability(miss1[2], miss1[0], covariance, hard_body_km),
    }


def _sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _dot(a, b):
    return sum(a[i] * b[i] for i in range(3))


def _norm(a):
    return math.sqrt(_dot(a, a))


def _scale(a, factor):
    return [value * factor for value in a]


def _unit(a):
    n = _norm(a)
    return _scale(a, 1.0 / n) if n > 1e-12 else [0.0, 0.0, 0.0]


def _inverse3(matrix):
    a, b, c = matrix[0]
    d, e, f = matrix[1]
    g, h, i = matrix[2]
    det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    if abs(det) < 1e-18:
        return [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]
    return [
        [(e * i - f * h) / det, (c * h - b * i) / det, (b * f - c * e) / det],
        [(f * g - d * i) / det, (a * i - c * g) / det, (c * d - a * f) / det],
        [(d * h - e * g) / det, (b * g - a * h) / det, (a * e - b * d) / det],
    ]
