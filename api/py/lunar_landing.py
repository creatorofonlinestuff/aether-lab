"""Lunar powered-descent ADMM core (Python parity surface).

Mirrors solveLunarLandingFixedTime in src/sim/lunarLandingGnc.ts on the shared
N=8 fixture: LCvx slack variable, exact KKT linear solve and per-node SOC
projections. The production TypeScript solver adds the feasibility polish and
time-of-flight bisection; this module is the deterministic ADMM core used for
cross-language parity.
"""

from __future__ import annotations

import math

G0 = 9.80665
POSITION_SCALE = 1000.0
VELOCITY_SCALE = 100.0


def clamp(value, lo, hi):
    return min(hi, max(lo, value))


def norm3(v):
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def cholesky(A):
    n = len(A)
    L = [[0.0] * n for _ in range(n)]
    for i in range(n):
        for j in range(i + 1):
            total = A[i][j]
            for k in range(j):
                total -= L[i][k] * L[j][k]
            if i == j:
                if total <= 1e-14:
                    return None
                L[i][i] = math.sqrt(total)
            else:
                L[i][j] = total / L[j][j]
    return L


def cholesky_solve(L, b):
    n = len(b)
    y = [0.0] * n
    for i in range(n):
        total = b[i]
        for k in range(i):
            total -= L[i][k] * y[k]
        y[i] = total / L[i][i]
    x = [0.0] * n
    for i in range(n - 1, -1, -1):
        total = y[i]
        for k in range(i + 1, n):
            total -= L[k][i] * x[k]
        x[i] = total / L[i][i]
    return x


def solve_small(A, b):
    n = len(b)
    M = [list(A[i]) + [b[i]] for i in range(n)]
    for col in range(n):
        pivot = col
        for row in range(col + 1, n):
            if abs(M[row][col]) > abs(M[pivot][col]):
                pivot = row
        if abs(M[pivot][col]) < 1e-18:
            return None
        M[col], M[pivot] = M[pivot], M[col]
        p = M[col][col]
        for j in range(col, n + 1):
            M[col][j] /= p
        for row in range(n):
            if row == col:
                continue
            factor = M[row][col]
            if factor == 0:
                continue
            for j in range(col, n + 1):
                M[row][j] -= factor * M[col][j]
    return [M[i][n] for i in range(n)]


def layout_of(config, time_of_flight):
    nodes = config.get("nodes", 40)
    return {
        "nodes": nodes,
        "dt": time_of_flight / nodes,
        "alpha": 1 / (config["ispS"] * G0),
        "columns": 4 * nodes,
        "rows": 7 * (nodes + 1),
    }


def rollout(U, config, layout):
    nodes = layout["nodes"]
    dt = layout["dt"]
    alpha = layout["alpha"]
    gravity = -config.get("gravityMS2", 1.625)
    X = [0.0] * layout["rows"]
    rx, ry, rz = config["initialState"]["positionM"]
    vx, vy, vz = config["initialState"]["velocityMS"]
    z = math.log(config["initialState"]["massKg"])
    X[0], X[1], X[2], X[3], X[4], X[5], X[6] = rx, ry, rz, vx, vy, vz, z
    for k in range(nodes):
        ux, uy, uz = U[3 * k], U[3 * k + 1], U[3 * k + 2]
        gamma = U[3 * nodes + k]
        ax, ay, az = ux, uy, uz + gravity
        rx += vx * dt + 0.5 * ax * dt * dt
        ry += vy * dt + 0.5 * ay * dt * dt
        rz += vz * dt + 0.5 * az * dt * dt
        vx += ax * dt
        vy += ay * dt
        vz += az * dt
        z -= alpha * gamma * dt
        o = 7 * (k + 1)
        X[o], X[o + 1], X[o + 2] = rx, ry, rz
        X[o + 3], X[o + 4], X[o + 5] = vx, vy, vz
        X[o + 6] = z
    return X


def build_affine(config, layout):
    nodes = layout["nodes"]
    columns = layout["columns"]
    rows = layout["rows"]
    d = rollout([0.0] * columns, config, layout)
    Phi = [[0.0] * columns for _ in range(rows)]
    for j in range(columns):
        basis = [0.0] * columns
        basis[j] = 1.0
        X = rollout(basis, config, layout)
        for i in range(rows):
            Phi[i][j] = X[i] - d[i]
    R = [[0.0] * columns for _ in range(3 * nodes)]
    dR = [0.0] * (3 * nodes)
    for k in range(nodes):
        for a in range(3):
            dR[3 * k + a] = d[7 * k + a] / POSITION_SCALE
            for j in range(columns):
                R[3 * k + a][j] = Phi[7 * k + a][j] / POSITION_SCALE
    E = [[0.0] * columns for _ in range(6)]
    for i in range(6):
        scale = POSITION_SCALE if i < 3 else VELOCITY_SCALE
        for j in range(columns):
            E[i][j] = Phi[7 * nodes + i][j] / scale
    b_terminal = [-d[7 * nodes + i] / (POSITION_SCALE if i < 3 else VELOCITY_SCALE) for i in range(6)]
    c = [0.0] * columns
    for k in range(nodes):
        c[3 * nodes + k] = layout["dt"]
    return {"layout": layout, "Phi": Phi, "d": d, "R": R, "dR": dR, "E": E, "bTerminal": b_terminal, "c": c}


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


def project_thrust_cap(u, gamma, cos_tilt):
    g = max(gamma, 0.0)
    c = clamp(cos_tilt, -1.0, 1.0)
    n = norm3(u)
    if n <= g and u[2] >= c * g:
        return list(u)
    xy = math.hypot(u[0], u[1])
    radius = g * math.sqrt(max(0.0, 1 - c * c))

    def on_circle():
        scale = radius / max(xy, 1e-12)
        return [u[0] * scale, u[1] * scale, c * g]

    if u[2] < c * g:
        if xy <= radius:
            return [u[0], u[1], c * g]
        return on_circle()
    scale = g / max(n, 1e-12)
    scaled = [u[0] * scale, u[1] * scale, u[2] * scale]
    return scaled if scaled[2] >= c * g else on_circle()


def project_thrust_set(u, gamma, z, config):
    mass = math.exp(max(z, math.log(max(config["dryMassKg"], 1e-6))))
    g_min = config["thrustMinN"] / mass
    g_max = config["thrustMaxN"] / mass
    g = clamp(gamma, g_min, g_max)
    cos_tilt = math.cos(config.get("tiltDeg", 35) * math.pi / 180)
    return {"u": project_thrust_cap(u, g, cos_tilt), "gamma": g}


def solve_fixed_time(config, time_of_flight):
    layout = layout_of(config, time_of_flight)
    affine = build_affine(config, layout)
    nodes = layout["nodes"]
    columns = layout["columns"]
    rho_control = config.get("rhoControl", 1.0)
    rho_position = config.get("rhoPosition", 1.0)

    H = [[rho_control if i == j else 0.0 for j in range(columns)] for i in range(columns)]
    for k in range(nodes):
        for a in range(3):
            offset_row = affine["R"][3 * k + a]
            for i in range(columns):
                value = offset_row[i]
                if value == 0:
                    continue
                for j in range(columns):
                    H[i][j] += rho_position * value * offset_row[j]
    for i in range(columns):
        H[i][i] += 1e-9
    L = cholesky(H)
    if L is None:
        raise ValueError("lunar-landing: KKT matrix is not positive definite")
    HinvEt = [[0.0] * 6 for _ in range(columns)]
    for col in range(6):
        solution = cholesky_solve(L, affine["E"][col])
        for i in range(columns):
            HinvEt[i][col] = solution[i]
    S = [[0.0] * 6 for _ in range(6)]
    for i in range(6):
        for j in range(6):
            total = 0.0
            for k in range(columns):
                total += affine["E"][i][k] * HinvEt[k][j]
            S[i][j] = total

    U = [0.0] * columns
    gravity = -config.get("gravityMS2", 1.625)
    omega = 4 / time_of_flight
    kp = omega * omega
    kd = 2 * omega
    seed_r = list(config["initialState"]["positionM"])
    seed_v = list(config["initialState"]["velocityMS"])
    for k in range(nodes):
        u = [
            -kp * seed_r[axis] - kd * seed_v[axis] - (gravity if axis == 2 else 0.0)
            for axis in range(3)
        ]
        U[3 * k], U[3 * k + 1], U[3 * k + 2] = u
        U[3 * nodes + k] = norm3(u)
        dt = layout["dt"]
        seed_r = [
            seed_r[0] + seed_v[0] * dt + 0.5 * u[0] * dt * dt,
            seed_r[1] + seed_v[1] * dt + 0.5 * u[1] * dt * dt,
            seed_r[2] + seed_v[2] * dt + 0.5 * (u[2] + gravity) * dt * dt,
        ]
        seed_v = [seed_v[0] + u[0] * dt, seed_v[1] + u[1] * dt, seed_v[2] + (u[2] + gravity) * dt]

    W = list(U)
    X = rollout(U, config, layout)
    Rcopy = [0.0] * (3 * nodes)
    for k in range(nodes):
        for a in range(3):
            total = affine["dR"][3 * k + a]
            for j in range(columns):
                total += affine["R"][3 * k + a][j] * U[j]
            Rcopy[3 * k + a] = total
    lambda_c = [0.0] * columns
    for k in range(nodes):
        lambda_c[3 * nodes + k] = -layout["dt"] / rho_control
    lambda_r = [0.0] * (3 * nodes)
    tan_theta = math.tan(config.get("glideslopeFromVerticalDeg", 75) * math.pi / 180)
    max_iterations = config.get("admmIterations", 400)

    for _iteration in range(max_iterations):
        rhs = [0.0] * columns
        for j in range(columns):
            rhs[j] = -affine["c"][j] + rho_control * (W[j] - lambda_c[j])
        target = [Rcopy[i] - affine["dR"][i] - lambda_r[i] for i in range(3 * nodes)]
        Rt = [0.0] * columns
        for k in range(nodes):
            for a in range(3):
                value = target[3 * k + a]
                if value == 0:
                    continue
                row = affine["R"][3 * k + a]
                for j in range(columns):
                    Rt[j] += row[j] * value
        for j in range(columns):
            rhs[j] += rho_position * Rt[j]

        U0 = cholesky_solve(L, rhs)
        eta = [sum(affine["E"][i][j] * U0[j] for j in range(columns)) for i in range(6)]
        nu = solve_small(S, [eta[i] - affine["bTerminal"][i] for i in range(6)])
        if nu is None:
            break
        next_u = [U0[j] - sum(HinvEt[j][i] * nu[i] for i in range(6)) for j in range(columns)]

        Wprev = list(W)
        Rprev = list(Rcopy)
        next_x = rollout(next_u, config, layout)
        W = [0.0] * columns
        for k in range(nodes):
            projected = project_thrust_set(
                [next_u[3 * k], next_u[3 * k + 1], next_u[3 * k + 2]],
                next_u[3 * nodes + k],
                next_x[7 * k + 6],
                config,
            )
            W[3 * k], W[3 * k + 1], W[3 * k + 2] = projected["u"]
            W[3 * nodes + k] = projected["gamma"]
        RU = [0.0] * (3 * nodes)
        for k in range(nodes):
            for a in range(3):
                total = affine["dR"][3 * k + a]
                row = affine["R"][3 * k + a]
                for j in range(columns):
                    total += row[j] * next_u[j]
                RU[3 * k + a] = total
        for k in range(nodes):
            projected = project_glideslope(
                [RU[3 * k] + lambda_r[3 * k], RU[3 * k + 1] + lambda_r[3 * k + 1], RU[3 * k + 2] + lambda_r[3 * k + 2]],
                tan_theta,
            )
            Rcopy[3 * k], Rcopy[3 * k + 1], Rcopy[3 * k + 2] = projected
        for j in range(columns):
            lambda_c[j] += next_u[j] - W[j]
        for i in range(3 * nodes):
            lambda_r[i] += RU[i] - Rcopy[i]

        U = next_u
        X = next_x

    max_cone = 0.0
    max_gs = 0.0
    cos_tilt = math.cos(config.get("tiltDeg", 35) * math.pi / 180)
    for k in range(nodes):
        mass = math.exp(X[7 * k + 6])
        u = [U[3 * k], U[3 * k + 1], U[3 * k + 2]]
        gamma = U[3 * nodes + k]
        magnitude = norm3(u)
        max_cone = max(
            max_cone,
            magnitude - gamma,
            config["thrustMinN"] / mass - gamma,
            gamma - config["thrustMaxN"] / mass,
            gamma * cos_tilt - u[2],
        )
        max_gs = max(max_gs, math.hypot(X[7 * k], X[7 * k + 1]) - X[7 * k + 2] * tan_theta)
    return {
        "U": U,
        "X": X,
        "propellantKg": config["initialState"]["massKg"] - math.exp(X[7 * nodes + 6]),
        "terminalPositionErrorM": math.hypot(X[7 * nodes], X[7 * nodes + 1], X[7 * nodes + 2]),
        "terminalVelocityMS": math.hypot(X[7 * nodes + 3], X[7 * nodes + 4], X[7 * nodes + 5]),
        "maxConeViolation": max_cone,
        "maxGlideslopeViolationM": max_gs,
    }
