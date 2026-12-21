"""Solar-electric low-thrust propagation (Python parity surface).

Mirrors the deterministic fixed-arc RK4 in src/sim/lowThrustSep.ts. The
Nelder-Mead optimiser is intentionally not part of the parity contract.
"""

from __future__ import annotations

import math

G0 = 9.80665e-3  # km/s^2


def propagate_sep(config, arcs, duration_s, dt):
    acceleration = config["thrustN"] / 1000 / config["massKg"]  # km/s^2 at full thrust
    mass_flow = (config["thrustN"] / 1000) / (config["ispS"] * G0)  # kg/s
    dry_mass = config["massKg"] * 0.5
    r = config["r0Km"]
    vr = 0.0
    vt = (config["mu"] / config["r0Km"]) ** 0.5
    mass = config["massKg"]
    steps = max(1, round(duration_s / dt))
    arc_length = steps / len(arcs)
    delta_v = 0.0

    def derivatives(r, vr, vt, mass, throttle, angle):
        thrust = acceleration * throttle * (config["massKg"] / max(mass, 1.0))
        return (
            vr,
            (vt * vt) / r - config["mu"] / (r * r) + thrust * math.sin(angle),
            -(vr * vt) / r + thrust * math.cos(angle),
            -mass_flow * throttle,
        )

    for step in range(steps):
        arc = arcs[min(len(arcs) - 1, int(step // arc_length))]
        throttle = max(0.0, min(1.0, arc["throttle"])) if mass > dry_mass else 0.0
        angle = arc["angleRad"]
        k1 = derivatives(r, vr, vt, mass, throttle, angle)
        s2 = (r + dt / 2 * k1[0], vr + dt / 2 * k1[1], vt + dt / 2 * k1[2], mass + dt / 2 * k1[3])
        k2 = derivatives(*s2, throttle, angle)
        s3 = (r + dt / 2 * k2[0], vr + dt / 2 * k2[1], vt + dt / 2 * k2[2], mass + dt / 2 * k2[3])
        k3 = derivatives(*s3, throttle, angle)
        s4 = (r + dt * k3[0], vr + dt * k3[1], vt + dt * k3[2], mass + dt * k3[3])
        k4 = derivatives(*s4, throttle, angle)
        previous_mass = mass
        r = r + dt / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
        vr = vr + dt / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
        vt = vt + dt / 6 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2])
        mass = max(dry_mass, mass + dt / 6 * (k1[3] + 2 * k2[3] + 2 * k3[3] + k4[3]))
        delta_v += config["ispS"] * G0 * math.log(previous_mass / max(mass, 1e-9))
    return {"final": {"r": r, "vr": vr, "vt": vt, "mass": mass}, "deltaV": delta_v}
