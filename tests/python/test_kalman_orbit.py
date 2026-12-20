from __future__ import annotations

import importlib.util
import math
from pathlib import Path

MODULE_PATH = Path(__file__).resolve().parents[2] / "api" / "py" / "kalman_orbit.py"
spec = importlib.util.spec_from_file_location("kalman_orbit", MODULE_PATH)
assert spec and spec.loader
kalman = importlib.util.module_from_spec(spec)
spec.loader.exec_module(kalman)


def lcg(seed):
    state = seed

    def nxt():
        nonlocal state
        state = (state * 1664525 + 1013904223) % (2**32)
        return state / 2**32

    return nxt


def gaussian(rand):
    u = max(rand(), 1e-12)
    v = rand()
    return math.sqrt(-2 * math.log(u)) * math.cos(2 * math.pi * v)


def test_invert_round_trip():
    A = [[4, 1, 0, 0, 0, 0], [1, 3, 0, 0, 0, 0], [0, 0, 2, 0, 0, 0], [0, 0, 0, 5, 0, 0], [0, 0, 0, 0, 6, 1], [0, 0, 0, 0, 1, 4]]
    inv = kalman.invert(A)
    assert inv is not None
    product = kalman.mat_mul(A, inv)
    for i in range(6):
        for j in range(6):
            assert abs(product[i][j] - (1 if i == j else 0)) < 1e-9


def test_invert_singular_returns_none():
    assert kalman.invert([[1, 2], [2, 4]]) is None


def test_ekf_reduces_covariance_and_error():
    stations = [[kalman.R_EARTH, 0, 0], [0, kalman.R_EARTH, 0], [-kalman.R_EARTH, 0, 0]]
    truth = [kalman.R_EARTH + 400, 0, 0, 0, 7.668, 0.5]
    rand = lcg(2026)
    measurements = []
    propagated = truth
    for index in range(60):
        station = stations[index % 3]
        propagated = kalman.propagate(propagated, 60)
        r = propagated[0:3]
        v = propagated[3:6]
        rel = [r[i] - station[i] for i in range(3)]
        rho = kalman.norm3(rel)
        rho_dot = sum(rel[i] * v[i] for i in range(3)) / rho
        measurements.append(
            {
                "ground": station,
                "rangeKm": rho + gaussian(rand) * 0.8,
                "rangeRateKmS": rho_dot + gaussian(rand) * 0.001,
                "dt": 60,
            }
        )

    guess = [truth[0] + 25, truth[1] - 18, truth[2] + 12, truth[3] + 0.01, truth[4] - 0.008, truth[5] + 0.006]
    result = kalman.run_ekf(
        {
            "state": guess,
            "p0Diag": [25, 25, 25, 1e-2, 1e-2, 1e-2],
            "measurements": measurements,
            "processPosKm": 0.2,
            "processVelKmS": 1e-4,
        }
    )
    assert result["updates"] == 60
    assert min(result["traceHistory"]) < result["traceHistory"][0] * 0.2
    truth_final = propagated[0:3]
    initial_error = math.dist(guess[0:3], truth[0:3])
    final_error = math.dist(result["estimate"][0:3], truth_final)
    assert final_error < initial_error


def test_ekf_rejects_bad_state():
    try:
        kalman.run_ekf({"state": [1, 2, 3]})
    except ValueError:
        return
    raise AssertionError("expected ValueError for malformed state")
