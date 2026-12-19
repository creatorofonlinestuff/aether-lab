from __future__ import annotations

import importlib.util
import math
from pathlib import Path

import pytest

MODULE_PATH = Path(__file__).resolve().parents[2] / "api" / "py" / "launch_optimizer.py"
spec = importlib.util.spec_from_file_location("launch_optimizer", MODULE_PATH)
assert spec and spec.loader
optimizer = importlib.util.module_from_spec(spec)
spec.loader.exec_module(optimizer)


def test_tsiolkovsky_matches_closed_form():
    dv = optimizer.tsiolkovsky_delta_v(300, 100, 10)
    assert dv == pytest.approx(300 * optimizer.G0 * math.log(10), rel=1e-12)


def test_tsiolkovsky_rejects_invalid_mass_ratio():
    assert optimizer.tsiolkovsky_delta_v(300, 10, 10) == 0
    assert optimizer.tsiolkovsky_delta_v(300, 5, 10) == 0


def test_azimuth_equatorial_from_equator_is_east():
    assert optimizer.launch_azimuth(0, 0) == pytest.approx(90, abs=1e-12)


def test_azimuth_matches_site_latitude():
    assert optimizer.launch_azimuth(28.5, 28.5) == pytest.approx(90, abs=1e-12)


def test_azimuth_polar_is_north():
    assert optimizer.launch_azimuth(90, 51.6) == pytest.approx(0, abs=1e-9)


def test_azimuth_none_when_plane_unreachable():
    assert optimizer.launch_azimuth(10, 28.5) is None


def test_hohmann_leo_to_geo():
    result = optimizer.hohmann_transfer(optimizer.R_EARTH + 200, 42164)
    assert result["dv1KmS"] == pytest.approx(2.45, abs=0.03)
    assert result["dv2KmS"] == pytest.approx(1.47, abs=0.03)
    assert result["totalKmS"] == pytest.approx(3.92, abs=0.05)
    assert result["transferTimeS"] > 18000


def test_bi_elliptic_beats_hohmann_for_extreme_ratio():
    hohmann = optimizer.hohmann_transfer(7000, 400000)
    bi = optimizer.bi_elliptic_transfer(7000, 400000, 1200000)
    assert bi["totalKmS"] < hohmann["totalKmS"]


def test_optimize_launch_contract():
    result = optimizer.optimize_launch(
        {
            "inclinationDeg": 51.6,
            "latitudeDeg": 28.5,
            "targetAltitudeKm": 35786,
            "stages": [
                {"ispSeconds": 280, "wetMassKg": 500000, "dryMassKg": 60000},
                {"ispSeconds": 340, "wetMassKg": 120000, "dryMassKg": 10000},
            ],
        }
    )
    assert result["azimuthDeg"] is not None
    assert len(result["stageDeltaVKmS"]) == 2
    assert result["totalDeltaVKmS"] > result["hohmann"]["totalKmS"]
    assert result["feasible"] is True
    assert "hohmann" in result and "biElliptic" in result


def test_optimize_launch_flags_infeasible_stack():
    result = optimizer.optimize_launch(
        {
            "inclinationDeg": 5,
            "latitudeDeg": 28.5,
            "targetAltitudeKm": 35786,
            "stages": [{"ispSeconds": 200, "wetMassKg": 20000, "dryMassKg": 19000}],
        }
    )
    assert result["azimuthDeg"] is None
    assert result["feasible"] is False
