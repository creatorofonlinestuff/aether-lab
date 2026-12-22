"""Coupled 6-DOF powered-descent kernels (Python parity surface).

Mirrors the deterministic kernels of src/sim/poweredDescent6dof.ts against the
shared fixture shared/descent6dof-vectors.json: quaternion and dual-quaternion
pose algebra, terrain-hazard clearance/projection, the damped slosh oscillator,
the Euler rigid-body derivative and one RK4 step.

Units: metres, seconds, kilograms, newtons, newton-metres, radians.
"""

from __future__ import annotations

import math

G0 = 9.80665


def clamp(value, lo, hi):
    return min(hi, max(lo, value))


def norm3(v):
    return math.hypot(v[0], v[1], v[2])


# --------------------------- quaternions -----------------------------------


def quat_multiply(a, b):
    return [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]


def quat_conjugate(q):
    return [q[0], -q[1], -q[2], -q[3]]


def quat_norm(q):
    return math.hypot(q[0], q[1], q[2], q[3])


def quat_normalize(q):
    n = quat_norm(q)
    if n < 1e-15:
        return [1.0, 0.0, 0.0, 0.0]
    return [q[0] / n, q[1] / n, q[2] / n, q[3] / n]


def quat_rotate(q, v):
    n = quat_norm(q) or 1.0
    w, x, y, z = q[0] / n, q[1] / n, q[2] / n, q[3] / n
    tx = 2 * (y * v[2] - z * v[1])
    ty = 2 * (z * v[0] - x * v[2])
    tz = 2 * (x * v[1] - y * v[0])
    return [
        v[0] + w * tx + (y * tz - z * ty),
        v[1] + w * ty + (z * tx - x * tz),
        v[2] + w * tz + (x * ty - y * tx),
    ]


def quat_from_rotation_vector(rv):
    angle = math.hypot(rv[0], rv[1], rv[2])
    if angle < 1e-12:
        return quat_normalize([1.0, 0.5 * rv[0], 0.5 * rv[1], 0.5 * rv[2]])
    half = 0.5 * angle
    s = math.sin(half) / angle
    return [math.cos(half), rv[0] * s, rv[1] * s, rv[2] * s]


def quat_from_vertical(direction):
    n = math.hypot(direction[0], direction[1], direction[2])
    if n < 1e-12:
        return [1.0, 0.0, 0.0, 0.0]
    d = [direction[0] / n, direction[1] / n, direction[2] / n]
    dot = max(-1.0, min(1.0, d[2]))
    if dot > 1 - 1e-12:
        return [1.0, 0.0, 0.0, 0.0]
    if dot < -1 + 1e-12:
        return [0.0, 1.0, 0.0, 0.0]
    axis = [-d[1], d[0], 0.0]
    axis_norm = math.hypot(axis[0], axis[1], axis[2])
    angle = math.acos(dot)
    s = math.sin(0.5 * angle) / axis_norm
    return quat_normalize([math.cos(0.5 * angle), axis[0] * s, axis[1] * s, axis[2] * s])


def quat_tilt_cos(q):
    n = quat_norm(q) or 1.0
    x, y = q[1] / n, q[2] / n
    return 1 - 2 * (x * x + y * y)


# ------------------------- dual quaternions --------------------------------


def dual_quat_from_pose(q, translation):
    real = quat_normalize(q)
    half_t = [0.0, 0.5 * translation[0], 0.5 * translation[1], 0.5 * translation[2]]
    return {"real": real, "dual": quat_multiply(half_t, real)}


def dual_quat_multiply(a, b):
    ar, ad = a["real"], a["dual"]
    br, bd = b["real"], b["dual"]
    real = quat_multiply(ar, br)
    # dual = ar * bd + ad * br
    first = quat_multiply(ar, bd)
    second = quat_multiply(ad, br)
    return {"real": real, "dual": [first[i] + second[i] for i in range(4)]}


def dual_quat_normalize(dq):
    n = quat_norm(dq["real"]) or 1.0
    real = [dq["real"][i] / n for i in range(4)]
    dot = sum(real[i] * dq["dual"][i] for i in range(4))
    dual = [(dq["dual"][i] - dot * real[i]) / n for i in range(4)]
    return {"real": real, "dual": dual}


def dual_quat_to_pose(dq):
    unit = dual_quat_normalize(dq)
    translation = quat_multiply(unit["dual"], quat_conjugate(unit["real"]))
    return {"attitude": unit["real"], "positionM": [2 * translation[1], 2 * translation[2], 2 * translation[3]]}


def dual_quat_transform_point(dq, point):
    pose = dual_quat_to_pose(dq)
    rotated = quat_rotate(pose["attitude"], point)
    return [rotated[i] + pose["positionM"][i] for i in range(3)]


def dual_quat_pose_error(a, b):
    inverse_a = {"real": quat_conjugate(a["real"]), "dual": quat_conjugate(a["dual"])}
    relative = dual_quat_normalize(dual_quat_multiply(inverse_a, b))
    translation = quat_multiply(relative["dual"], quat_conjugate(relative["real"]))
    w = min(1.0, abs(relative["real"][0]))
    return {"positionM": [2 * translation[1], 2 * translation[2], 2 * translation[3]], "angleRad": 2 * math.acos(w)}


# ------------------------------ hazards ------------------------------------


def hazard_clearance(position, hazard):
    dx = position[0] - hazard["centerXy"][0]
    dy = position[1] - hazard["centerXy"][1]
    lateral = math.hypot(dx, dy)
    if hazard["kind"] == "cylinder":
        if position[2] > hazard["topM"]:
            return math.inf
        return lateral - hazard["radiusM"]
    if position[2] > hazard["heightM"]:
        return math.inf
    local_radius = hazard["baseRadiusM"] + (hazard["heightM"] - position[2]) * hazard["slope"]
    return lateral - local_radius


def min_hazard_clearance(position, hazards):
    best = math.inf
    for hazard in hazards:
        best = min(best, hazard_clearance(position, hazard))
    return best


def hazard_gradient(position, hazard):
    dx = position[0] - hazard["centerXy"][0]
    dy = position[1] - hazard["centerXy"][1]
    lateral = math.hypot(dx, dy)
    nx = dx / lateral if lateral > 1e-9 else 1.0
    ny = dy / lateral if lateral > 1e-9 else 0.0
    return [nx, ny, 0.0] if hazard["kind"] == "cylinder" else [nx, ny, hazard["slope"]]


def project_hazard(position, hazard, margin):
    clearance = hazard_clearance(position, hazard) - margin
    if not clearance < 0 or not math.isfinite(clearance):
        return list(position)
    gradient = hazard_gradient(position, hazard)
    norm_sq = sum(value * value for value in gradient)
    if norm_sq < 1e-18:
        return list(position)
    step = -clearance / norm_sq
    return [position[i] + step * gradient[i] for i in range(3)]


def project_hazards(position, hazards, margin):
    projected = list(position)
    for _sweep in range(2):
        for hazard in hazards:
            projected = project_hazard(projected, hazard, margin)
    return projected


# ------------------------------- slosh -------------------------------------


def slosh_step(state, lateral_accel, h, model):
    w = model["frequencyRadS"]
    zeta = model["dampingRatio"]
    wd = w * math.sqrt(max(1 - zeta * zeta, 1e-12))
    decay = math.exp(-zeta * w * h)
    cos = math.cos(wd * h)
    sin = math.sin(wd * h)
    a00 = decay * (cos + (zeta * w * sin) / wd)
    a01 = decay * (sin / wd)
    a10 = -decay * ((w * w * sin) / wd)
    a11 = decay * (cos - (zeta * w * sin) / wd)
    out = [0.0, 0.0, 0.0, 0.0]
    for axis in range(2):
        steady = -lateral_accel[axis] / (w * w)
        d0 = state[axis] - steady
        d1 = state[2 + axis]
        out[axis] = steady + a00 * d0 + a01 * d1
        out[2 + axis] = a10 * d0 + a11 * d1
    return out


# --------------------------- rigid body ------------------------------------


def rigid_body_derivative(x, c, plant):
    q = quat_normalize([x[6], x[7], x[8], x[9]])
    w = [x[10], x[11], x[12]]
    mass = x[13]
    u = [c[0], c[1], c[2]]
    gamma = c[3]
    tau_rcs = [c[4], c[5], c[6]]
    inertia = plant["inertia"]
    slosh = plant["slosh"]

    thrust_body = [mass * u[0], mass * u[1], mass * u[2]]
    tau_gimbal = [plant["gimbalLeverM"] * thrust_body[1], -plant["gimbalLeverM"] * thrust_body[0], 0.0]
    slosh_mass = slosh["massFraction"] * max(mass - plant["dryMassKg"], 0.0)
    ks = slosh_mass * slosh["frequencyRadS"] * slosh["frequencyRadS"]
    force_slosh = [ks * x[14], ks * x[15], 0.0]
    tau_slosh = [
        -slosh["leverM"] * force_slosh[1] - slosh["activeDampingGain"] * x[17],
        slosh["leverM"] * force_slosh[0] - slosh["activeDampingGain"] * x[16],
        0.0,
    ]

    jw = [inertia[0] * w[0], inertia[1] * w[1], inertia[2] * w[2]]
    gyro = [
        w[1] * jw[2] - w[2] * jw[1],
        w[2] * jw[0] - w[0] * jw[2],
        w[0] * jw[1] - w[1] * jw[0],
    ]
    tau_total = [tau_gimbal[i] + tau_rcs[i] + tau_slosh[i] for i in range(3)]
    w_dot = [(tau_total[i] - gyro[i]) / inertia[i] for i in range(3)]

    thrust_inertial = quat_rotate(q, u)
    a_inertial = [thrust_inertial[0], thrust_inertial[1], thrust_inertial[2] - plant["gravity"]]
    q_omega = quat_multiply(q, [0.0, w[0], w[1], w[2]])
    q_dot = [0.5 * value for value in q_omega]
    a_body = quat_rotate(quat_conjugate(q), a_inertial)
    mass_dot = (-mass * gamma) / (plant["ispS"] * G0)
    ws = slosh["frequencyRadS"]
    zeta = slosh["dampingRatio"]
    slosh_accel = [
        -ws * ws * x[14] - 2 * zeta * ws * x[16] - a_body[0],
        -ws * ws * x[15] - 2 * zeta * ws * x[17] - a_body[1],
    ]
    return [
        x[3], x[4], x[5],
        a_inertial[0], a_inertial[1], a_inertial[2],
        q_dot[0], q_dot[1], q_dot[2], q_dot[3],
        w_dot[0], w_dot[1], w_dot[2],
        mass_dot,
        x[16], x[17],
        slosh_accel[0], slosh_accel[1],
    ]


def _integration_derivative(x, c, plant):
    derivative = rigid_body_derivative(x, c, plant)
    for index in (14, 15, 16, 17):
        derivative[index] = 0.0
    return derivative


def rk4_step(x, c, dt, plant, substeps):
    steps = max(1, int(round(substeps)))
    h = dt / steps
    state = list(x)
    for _s in range(steps):
        k1 = _integration_derivative(state, c, plant)
        k2 = _integration_derivative([state[i] + 0.5 * h * k1[i] for i in range(18)], c, plant)
        k3 = _integration_derivative([state[i] + 0.5 * h * k2[i] for i in range(18)], c, plant)
        k4 = _integration_derivative([state[i] + h * k3[i] for i in range(18)], c, plant)
        state = [state[i] + (h / 6) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]) for i in range(18)]
        q = quat_normalize([state[6], state[7], state[8], state[9]])
        state[6], state[7], state[8], state[9] = q
        if not state[13] > plant["dryMassKg"]:
            state[13] = plant["dryMassKg"]
        for a in range(3):
            rate = state[10 + a]
            if not math.isfinite(rate):
                state[10 + a] = 0.0
            else:
                state[10 + a] = max(-10.0, min(10.0, rate))
        u = [c[0], c[1], c[2]]
        thrust_inertial = quat_rotate(q, u)
        a_body = quat_rotate(quat_conjugate(q), [thrust_inertial[0], thrust_inertial[1], thrust_inertial[2] - plant["gravity"]])
        slosh = slosh_step([state[14], state[15], state[16], state[17]], [a_body[0], a_body[1]], h, plant["slosh"])
        state[14], state[15], state[16], state[17] = slosh
    return state
