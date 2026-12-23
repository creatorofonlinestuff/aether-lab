"""Generate shared/rtn-conjunction-vectors.json.

Independent reference for the four RTN conjunction kernels: python-sgp4
propagation (Vallado lineage), golden-section TCA (instead of the kernels'
Brent), midpoint polar collision probability (instead of Gauss-Legendre) and
the closed-form Clohessy-Wiltshire STM for the avoidance burn.
"""
import json
import math
import pathlib

from sgp4.api import Satrec

MU = 398600.4418
EARTH_ROTATION = 7.292115e-5

PRIMARY = (
    "1 25544U 98067A   26356.41438001  .00006286  00000+0  11819-3 0  9997",
    "2 25544  51.6325  88.4731 0006733 155.1090 205.0224 15.49955939600937",
)


def fix(line):
    total = sum(int(c) for c in line[:68] if c.isdigit()) + line[:68].count("-")
    return line[:68] + str(total % 10)


def sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def norm(a):
    return math.sqrt(sum(x * x for x in a))


def unit(a):
    n = norm(a)
    return [x / n for x in a] if n > 1e-12 else [0.0, 0.0, 0.0]


def dot(a, b):
    return sum(a[i] * b[i] for i in range(3))


def rtn_basis(r, v):
    radial = unit(r)
    normal = unit(cross(r, v))
    transverse = cross(normal, radial)
    return radial, transverse, normal


def propagate(sat, time_s):
    error, r, v = sat.sgp4_tsince(time_s / 60.0)
    if error != 0:
        raise RuntimeError(f"sgp4 error {error} at {time_s}s")
    return list(r), list(v)


def relative_rtn(state, other, time_s, omega=EARTH_ROTATION):
    r, v = state
    r2, v2 = other
    dr = sub(r2, r)
    dv = sub(v2, v)
    radial, transverse, normal = rtn_basis(r, v)
    transported = [dv[0] + omega * dr[1], dv[1] - omega * dr[0], dv[2]]
    basis = (radial, transverse, normal)
    return {
        "deltaR": [dot(transported_axis, dr) for transported_axis in basis],
        "deltaV": [dot(axis, transported) for axis in basis],
    }


def range_at(primary, secondary, t):
    r1, _ = propagate(primary, t)
    r2, _ = propagate(secondary, t)
    return norm(sub(r2, r1))


def golden_tca(primary, secondary, lo, hi, iterations=120):
    phi = (math.sqrt(5) - 1) / 2
    a, b = lo, hi
    c = b - phi * (b - a)
    d = a + phi * (b - a)
    fc, fd = range_at(primary, secondary, c), range_at(primary, secondary, d)
    for _ in range(iterations):
        if fc < fd:
            b, d, fd = d, c, fc
            c = b - phi * (b - a)
            fc = range_at(primary, secondary, c)
        else:
            a, c, fc = c, d, fd
            d = a + phi * (b - a)
            fd = range_at(primary, secondary, d)
    t = c if fc < fd else d
    return t, range_at(primary, secondary, t)


def covariance_eci(sigmas, r, v):
    axes = rtn_basis(r, v)
    return [[sum(axes[k][i] * sigmas[k] ** 2 * axes[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def b_plane(rel_r, rel_v, cov_a, cov_b):
    speed = norm(rel_v)
    v_hat = [x / speed for x in rel_v]
    xi = unit(cross(rel_r, rel_v))
    zeta = unit(cross(v_hat, xi))
    miss = [rel_r[i] - v_hat[i] * dot(rel_r, v_hat) for i in range(3)]
    combined = [[cov_a[i][j] + cov_b[i][j] for j in range(3)] for i in range(3)]

    def project(axis):
        return [sum(axis[i] * combined[i][j] for i in range(3)) for j in range(3)]

    row_xi, row_zeta = project(xi), project(zeta)
    cxx = dot(row_xi, xi)
    cxz = dot(row_xi, zeta)
    czz = dot(row_zeta, zeta)
    return dot(miss, xi), dot(miss, zeta), norm(miss), [cxx, cxz, czz]


def probability(xi, zeta, cov, hbr, cells=480):
    cxx, cxz, czz = cov
    det = cxx * czz - cxz * cxz
    if det <= 0 or hbr <= 0:
        return 0.0
    inv = [czz / det, -cxz / det, cxx / det]

    def density(x, z):
        dx, dz = x - xi, z - zeta
        q = inv[0] * dx * dx + 2 * inv[1] * dx * dz + inv[2] * dz * dz
        return math.exp(-0.5 * q) / (2 * math.pi * math.sqrt(det))

    step_r = hbr / cells
    total = 0.0
    for i in range(cells):
        rho = (i + 0.5) * step_r
        step_phi = 2 * math.pi / cells
        for j in range(cells):
            phi = (j + 0.5) * step_phi
            total += density(rho * math.cos(phi), rho * math.sin(phi)) * rho * step_r * step_phi
    return total


def cw_stm(dt, n):
    nt = n * dt
    c, s = math.cos(nt), math.sin(nt)
    return [
        [4 - 3 * c, 0, 0, s / n, 2 * (1 - c) / n, 0],
        [6 * (s - nt), 1, 0, -2 * (1 - c) / n, (4 * s - 3 * nt) / n, 0],
        [0, 0, c, 0, 0, s / n],
        [3 * n * s, 0, 0, c, 2 * s, 0],
        [6 * n * (c - 1), 0, 0, -2 * s, 4 * c - 3, 0],
        [0, 0, -n * s, 0, 0, c],
    ]


def mat_vec(m, v):
    return [sum(m[i][j] * v[j] for j in range(len(v))) for i in range(len(m))]


def inverse3(m):
    a, b, c = m[0]
    d, e, f = m[1]
    g, h, i = m[2]
    det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    return [
        [(e * i - f * h) / det, (c * h - b * i) / det, (b * f - c * e) / det],
        [(f * g - d * i) / det, (a * i - c * g) / det, (c * d - a * f) / det],
        [(d * h - e * g) / det, (b * g - a * h) / det, (a * e - b * d) / det],
    ]


def cam(rel_r, rel_v, n, lead, target_miss, cov, hbr):
    stm = cw_stm(lead, n)
    phi_rr = [row[:3] for row in stm[:3]]
    phi_rv = [row[3:] for row in stm[:3]]
    state = list(rel_r) + list(rel_v)
    miss0 = [mat_vec(phi_rr, state[:3])[i] + mat_vec(phi_rv, state[3:])[i] for i in range(3)]
    miss0_norm = norm(miss0)
    gram = [[sum(phi_rv[i][k] * phi_rv[j][k] for k in range(3)) for j in range(3)] for i in range(3)]
    gram_inv = inverse3(gram)
    if miss0_norm >= target_miss:
        shift = [0.0, 0.0, 0.0]
    else:
        shift = [x * (target_miss - miss0_norm) / max(miss0_norm, 1e-9) for x in miss0]
    lam = mat_vec(gram_inv, shift)
    dv = [sum(phi_rv[k][i] * lam[k] for k in range(3)) for i in range(3)]
    miss1 = [miss0[i] + sum(phi_rv[i][k] * dv[k] for k in range(3)) for i in range(3)]
    return {
        "deltaVKms": dv,
        "deltaVMagnitudeKms": norm(dv),
        "missBeforeKm": miss0_norm,
        "missAfterKm": norm(miss1),
        "probabilityBefore": probability(miss0[2], miss0[0], cov, hbr),
        "probabilityAfter": probability(miss1[2], miss1[0], cov, hbr),
    }


def scenario(identifier, line2_primary, line2_secondary, sample_time, lead_s, target_miss,
             sigma_a=(2.0, 3.0, 1.5), sigma_b=(2.5, 3.5, 2.0), hbr=0.05):
    p1 = Satrec.twoline2rv(fix(PRIMARY[0]), fix(line2_primary))
    p2 = Satrec.twoline2rv(fix(PRIMARY[0]), fix(line2_secondary))
    tca, miss = golden_tca(p1, p2, 0.0, 10800.0)
    window = [max(0.0, tca - 1200.0), tca + 1200.0]
    tca, miss = golden_tca(p1, p2, window[0], window[1])
    r1, v1 = propagate(p1, tca)
    r2, v2 = propagate(p2, tca)
    rel_r = sub(r2, r1)
    rel_v = sub(v2, v1)
    cov_a = covariance_eci(sigma_a, r1, v1)
    cov_b = covariance_eci(sigma_b, r2, v2)
    xi, zeta, miss_b, cov2 = b_plane(rel_r, rel_v, cov_a, cov_b)
    pc = probability(xi, zeta, cov2, hbr)
    r_s, v_s = propagate(p1, sample_time)
    r2_s, v2_s = propagate(p2, sample_time)
    rtn = relative_rtn((r_s, v_s), (r2_s, v2_s), sample_time)
    n = math.sqrt(MU / (norm(r1) ** 3))
    rel_rtn_tca = relative_rtn((r1, v1), (r2, v2), tca)
    state_tca = list(rel_rtn_tca["deltaR"]) + list(rel_rtn_tca["deltaV"])
    state_burn = mat_vec(cw_stm(-lead_s, n), state_tca)
    cam_result = cam(state_burn[:3], state_burn[3:], n, lead_s, target_miss, cov2, hbr)
    return {
        "id": identifier,
        "line1": fix(PRIMARY[0]),
        "line2Primary": fix(line2_primary),
        "line2Secondary": fix(line2_secondary),
        "sampleTimeS": sample_time,
        "tcaWindowS": window,
        "primarySigmaRtnKm": sigma_a,
        "secondarySigmaRtnKm": sigma_b,
        "hardBodyKm": hbr,
        "camLeadS": lead_s,
        "camTargetMissKm": target_miss,
        "camMeanMotionRadS": n,
        "camStateRtn": {"deltaR": state_burn[:3], "deltaV": state_burn[3:]},
        "expected": {
            "rtnAtSample": rtn,
            "tcaS": tca,
            "missKm": miss,
            "relativeVelocityKms": rel_v,
            "bPlane": {"xiKm": xi, "zetaKm": zeta, "missKm": miss_b, "covariance": cov2, "probability": pc},
            "cam": cam_result,
        },
    }


def tweak(line2, mean_anomaly_delta_deg, mean_motion_delta, raan_delta_deg=0.0, incl_delta_deg=0.0):
    """Shift the inclination, RAAN, mean anomaly and mean motion of a TLE line 2."""
    incl = float(line2[8:16]) + incl_delta_deg
    raan = float(line2[17:25]) + raan_delta_deg
    m = float(line2[43:51]) + mean_anomaly_delta_deg
    n = float(line2[52:63]) + mean_motion_delta
    line = line2[:8] + f"{incl:8.4f}" + line2[16:17] + f"{raan % 360:8.4f}" + line2[25:43] + f"{m % 360:8.4f}" + line2[51:52] + f"{n:11.8f}" + line2[63:]
    return fix(line)


if __name__ == "__main__":
    primary = PRIMARY[1]
    scenarios = [
        scenario("LEO_INCL_CROSSING", primary, tweak(primary, 0.0040, 0.0, 0.2, 5.0), 600.0, 1800.0, 2.0,
                 sigma_a=(1.5, 2.0, 1.0), sigma_b=(1.8, 2.4, 1.2), hbr=0.05),
        scenario("LEO_STEEP_CROSSING", primary, tweak(primary, 0.0040, 0.0, 0.6, 30.0), 900.0, 1800.0, 50.0,
                 sigma_a=(10.0, 15.0, 8.0), sigma_b=(12.0, 18.0, 9.0), hbr=0.1),
    ]
    out = {
        "reference": "python-sgp4 2.27 + golden-section TCA + midpoint Pc + closed-form CW",
        "tolerances": {"rtnKm": 1e-7, "tcaS": 1e-4, "probabilityRelative": 1e-6, "cwDeltaVKms": 1e-7, "relativeVelocityKms": 1e-8},
        "scenarios": scenarios,
    }
    path = pathlib.Path(__file__).resolve().parents[1] / "shared" / "rtn-conjunction-vectors.json"
    path.write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8")
    for entry in scenarios:
        expected = entry["expected"]
        print(f"{entry['id']}: tca={expected['tcaS']:.3f}s miss={expected['missKm']:.4f}km Pc={expected['bPlane']['probability']:.3e} "
              f"camDV={expected['cam']['deltaVMagnitudeKms']:.6f}km/s missAfter={expected['cam']['missAfterKm']:.4f}km")
