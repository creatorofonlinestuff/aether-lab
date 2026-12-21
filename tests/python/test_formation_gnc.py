from __future__ import annotations

import importlib.util
import math
from pathlib import Path

MODULE_PATH = Path(__file__).resolve().parents[2] / "api" / "py" / "formation_gnc.py"
spec = importlib.util.spec_from_file_location("formation_gnc", MODULE_PATH)
assert spec and spec.loader
formation = importlib.util.module_from_spec(spec)
spec.loader.exec_module(formation)


def cw(state, t):
    x0, y0, z0, vx0, vy0, vz0 = state
    c, s = math.cos(t), math.sin(t)
    return [
        (4 - 3 * c) * x0 + s * vx0 + 2 * (1 - c) * vy0,
        6 * (s - t) * x0 + y0 + 2 * (c - 1) * vx0 + (4 * s - 3 * t) * vy0,
        z0 * c + vz0 * s,
        3 * s * x0 + c * vx0 + 2 * s * vy0,
        -6 * (1 - c) * x0 - 2 * s * vx0 + (4 * c - 3) * vy0,
        -z0 * s + vz0 * c,
    ]


def test_th_stm_reduces_to_cw():
    _, stm, _ = formation.th_propagate(398600.4418, 10000.0, 0.0, [0.0] * 6, 0.0, 1.1, steps=64)
    initial = [12.0, -7.0, 4.0, 0.03, -0.02, 0.01]
    predicted = formation.mat_vec(stm, initial)
    expected = cw(initial, 1.1)
    for got, want in zip(predicted, expected):
        assert abs(got - want) < 1e-7


def test_dare_solution_is_stabilizing():
    result = formation.run_formation({"e": 0.3, "dTheta": 0.1})
    assert result["dareResidual"] < 1e-8
    assert result["dareIterations"] > 1
    assert result["stabilizing"]
    assert result["lyapunovAfter"] < result["lyapunovBefore"]
    assert len(result["gain"]) == 3
    assert all(len(row) == 6 for row in result["gain"])


def test_control_influence_is_finite_and_velocity_dominated():
    _, _, control = formation.th_propagate(398600.4418, 10000.0, 0.2, [0.0] * 6, 0.3, 0.5, steps=8)
    assert all(math.isfinite(value) for row in control for value in row)
    assert abs(control[3][0]) > abs(control[0][0])


def test_run_formation_is_deterministic():
    first = formation.run_formation({"e": 0.25, "theta": 0.4})
    second = formation.run_formation({"e": 0.25, "theta": 0.4})
    assert first["stm"] == second["stm"]
    assert first["gain"] == second["gain"]


def test_run_formation_validates_payload():
    for payload in ({"e": 1.2}, {"a": -5}, {"dTheta": 0}, {"dTheta": 2}):
        try:
            formation.run_formation(payload)
        except ValueError:
            continue
        raise AssertionError(f"expected ValueError for {payload}")
