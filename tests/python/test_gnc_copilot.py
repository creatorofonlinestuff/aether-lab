from __future__ import annotations

import importlib.util
from pathlib import Path

MODULE_PATH = Path(__file__).resolve().parents[2] / "api" / "py" / "gnc_copilot.py"
spec = importlib.util.spec_from_file_location("gnc_copilot", MODULE_PATH)
assert spec and spec.loader
copilot = importlib.util.module_from_spec(spec)
spec.loader.exec_module(copilot)


def test_delta_v_budget_matches_rocket_equation():
    dv = copilot.delta_v_budget(180, 1200, 310)
    expected = 310 * copilot.G0 * __import__("math").log(1380 / 1200)
    assert abs(dv - expected) < 1e-9
    assert copilot.delta_v_budget(0, 1200, 310) == 0


def test_healthy_stack_is_go_with_no_patches():
    result = copilot.analyze_margins(
        {"propellantKg": 400, "dryMassKg": 1200, "ispSeconds": 310, "requiredDeltaVMs": 200, "thermalMarginC": 60, "linkMarginDb": 12, "batterySoc": 0.9}
    )
    assert result["status"] == "GO"
    assert result["patches"] == []
    assert result["margins"]["propellantStatus"] == "NOMINAL"


def test_low_propellant_generates_trim_burn_patch():
    result = copilot.analyze_margins(
        {"propellantKg": 5, "dryMassKg": 5000, "ispSeconds": 200, "requiredDeltaVMs": 400, "thermalMarginC": 60, "linkMarginDb": 12, "batterySoc": 0.9}
    )
    assert result["status"] in {"NO-GO", "CAUTION"}
    assert result["margins"]["deltaVMarginMs"] < 0
    assert any("BURN PROGRADE" in patch["command"] for patch in result["patches"])
    assert all(patch["command"].startswith("AT T+") for patch in result["patches"])


def test_low_link_margin_suggests_plane_trim():
    result = copilot.analyze_margins({"linkMarginDb": 1.5, "thermalMarginC": 60, "propellantKg": 400})
    assert result["margins"]["linkStatus"] == "CRITICAL"
    assert any("BURN NORMAL" in patch["command"] for patch in result["patches"])


def test_thermal_and_power_warnings():
    hot = copilot.analyze_margins({"thermalMarginC": 4, "propellantKg": 400, "linkMarginDb": 12})
    assert hot["margins"]["thermalStatus"] == "CRITICAL"
    assert any("BURN RETROGRADE" in patch["command"] for patch in hot["patches"])
    drained = copilot.analyze_margins({"batterySoc": 0.12, "propellantKg": 400, "linkMarginDb": 12, "thermalMarginC": 60})
    assert drained["margins"]["powerStatus"] == "CRITICAL"
    assert drained["status"] == "NO-GO"


def test_summary_is_human_readable():
    result = copilot.analyze_margins({})
    assert result["status"] in {"GO", "CAUTION", "NO-GO"}
    assert ":" in result["summary"]
