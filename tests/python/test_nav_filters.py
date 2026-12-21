from __future__ import annotations

import importlib.util
import math
from pathlib import Path

MODULE_PATH = Path(__file__).resolve().parents[2] / "api" / "py" / "nav_filters.py"
spec = importlib.util.spec_from_file_location("nav_filters", MODULE_PATH)
assert spec and spec.loader
nav = importlib.util.module_from_spec(spec)
spec.loader.exec_module(nav)


def test_quaternion_log_exp_round_trip():
    for vector in ([0.0, 0.0, 0.0], [0.2, -0.4, 0.1], [1.1, 0.3, -2.0]):
        assert max(abs(a - b) for a, b in zip(nav.quat_log(nav.quat_exp(vector)), vector)) < 1e-12


def test_mekf_covariance_is_consistent():
    result = nav.run_validation({"runs": 16, "seed": 2026, "steps": 240})
    assert result["mekfConsistent"], result
    assert 0.2 <= result["mekfNees"] <= 5.0


def test_ukf_covariance_is_consistent():
    result = nav.run_validation({"runs": 16, "seed": 2026, "steps": 240})
    assert result["ukfConsistent"], result
    assert 0.2 <= result["ukfNees"] <= 5.0


def test_validation_rejects_bad_runs():
    for payload in ({"runs": 0}, {"runs": 500}, {"steps": 5}):
        try:
            nav.run_validation(payload)
        except ValueError:
            continue
        raise AssertionError(f"expected ValueError for {payload}")


def test_mekf_reduces_attitude_sigma():
    mekf = nav.Mekf([1, 0, 0, 0], [0, 0, 0], nav.diag([1.0] * 3 + [0.01] * 3))
    initial = sum(mekf.attitude_sigma())
    truth = nav.quat_normalize(nav.quat_exp([0.02, -0.01, 0.015]))
    for _ in range(12):
        mekf.predict([0.001, -0.0005, 0.0008], 0.05)
        mekf.update_star(truth)
    assert sum(mekf.attitude_sigma()) < initial


def test_cholesky_rejects_non_positive_definite():
    assert nav.cholesky([[1.0, 0.0], [0.0, -1.0]]) is None
    L = nav.cholesky([[4.0, 2.0], [2.0, 3.0]])
    assert L is not None
    product = nav.mat_mul(L, nav.transpose(L))
    assert abs(product[0][0] - 4.0) < 1e-12 and abs(product[1][1] - 3.0) < 1e-12
