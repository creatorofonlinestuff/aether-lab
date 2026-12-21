"""Cross-language parity against shared/astro-vectors.json."""

from __future__ import annotations

import importlib.util
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
FIXTURE = json.loads((ROOT / "shared" / "astro-vectors.json").read_text(encoding="utf-8"))


def load(name, relative):
    path = ROOT / relative
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec and spec.loader
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


lambert = load("multi_rev_lambert", "api/py/multi_rev_lambert.py")
sep = load("low_thrust_sep", "api/py/low_thrust_sep.py")
landing = load("lunar_landing", "api/py/lunar_landing.py")

TOL = FIXTURE["tolerance"]


def close(got, want, tol=TOL):
    return abs(got - want) <= tol * max(1.0, abs(got), abs(want))


def close_vector(got, want, tol=TOL, label=""):
    assert len(got) == len(want), f"{label}: length {len(got)} != {len(want)}"
    for index, (a, b) in enumerate(zip(got, want)):
        assert close(a, b, tol), f"{label}[{index}]: {a!r} != {b!r}"


def test_multi_rev_lambert_parity():
    for case in FIXTURE["multiRevLambert"]:
        got = lambert.solve_lambert_multi_rev(
            case["r1"],
            case["r2"],
            case["tof"],
            case["mu"],
            revolutions=case["revolutions"],
            branch=case["branch"],
        )
        assert got is not None, case
        expected = case["expected"]
        close_vector(got["v1"], expected["v1"], label="v1")
        close_vector(got["v2"], expected["v2"], label="v2")
        assert close(got["z"], expected["z"]), (got["z"], expected["z"])
        assert close(got["tofDerivative"], expected["tofDerivative"]), (
            got["tofDerivative"],
            expected["tofDerivative"],
        )


def test_sep_propagation_parity():
    for case in FIXTURE["sep"]:
        got = sep.propagate_sep(case["config"], case["arcs"], case["durationS"], case["dtS"])
        expected = case["expected"]
        for key in ("r", "vr", "vt", "mass"):
            assert close(got["final"][key], expected["final"][key]), (key, got["final"][key], expected["final"][key])
        assert close(got["deltaV"], expected["deltaVKmS"]), (got["deltaV"], expected["deltaVKmS"])


def test_lunar_landing_admm_parity():
    for case in FIXTURE["lunarLanding"]:
        got = landing.solve_fixed_time(case["config"], case["timeOfFlightS"])
        expected = case["expected"]
        close_vector(got["U"], expected["U"], label="U")
        close_vector(got["X"], expected["X"], label="X")
        for key in (
            "propellantKg",
            "terminalPositionErrorM",
            "terminalVelocityMS",
            "maxConeViolation",
            "maxGlideslopeViolationM",
        ):
            assert close(got[key], expected[key]), (key, got[key], expected[key])
