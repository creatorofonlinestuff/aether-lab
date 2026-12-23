import json
import math
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "api" / "py"))

from rtn_conjunction import (  # noqa: E402
    collision_probability,
    covariance_eci_km2,
    make_sgp4_propagator,
    plan_cw_avoidance,
    project_b_plane,
    refine_tca,
    relative_rtn_state,
)

FIXTURE = json.loads((ROOT / "shared" / "rtn-conjunction-vectors.json").read_text(encoding="utf-8"))
TOL = FIXTURE["tolerances"]


def _sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def test_shared_rtn_vectors():
    for scenario in FIXTURE["scenarios"]:
        expected = scenario["expected"]
        primary = make_sgp4_propagator(scenario["line1"], scenario["line2Primary"])
        secondary = make_sgp4_propagator(scenario["line1"], scenario["line2Secondary"])
        state_a = primary(scenario["sampleTimeS"])
        state_b = secondary(scenario["sampleTimeS"])

        rtn = relative_rtn_state(state_a[0], state_a[1], _sub(state_b[0], state_a[0]), _sub(state_b[1], state_a[1]))
        for axis in range(3):
            assert abs(rtn["deltaR"][axis] - expected["rtnAtSample"]["deltaR"][axis]) <= TOL["rtnKm"], (scenario["id"], "deltaR", axis)
            assert abs(rtn["deltaV"][axis] - expected["rtnAtSample"]["deltaV"][axis]) <= TOL["rtnKm"], (scenario["id"], "deltaV", axis)

        tca = refine_tca(primary, secondary, *scenario["tcaWindowS"])
        assert tca is not None, scenario["id"]
        assert abs(tca["tcaS"] - expected["tcaS"]) <= TOL["tcaS"], (scenario["id"], "tca")
        assert abs(tca["missKm"] - expected["missKm"]) <= 1e-6, (scenario["id"], "miss")
        for axis in range(3):
            assert abs(tca["relativeVelocityKmS"][axis] - expected["relativeVelocityKms"][axis]) <= TOL["relativeVelocityKms"], (scenario["id"], "relV", axis)

        primary_tca = primary(tca["tcaS"])
        secondary_tca = secondary(tca["tcaS"])
        covariance_a = covariance_eci_km2(scenario["primarySigmaRtnKm"], primary_tca[0], primary_tca[1])
        covariance_b = covariance_eci_km2(scenario["secondarySigmaRtnKm"], secondary_tca[0], secondary_tca[1])
        b_plane = project_b_plane(_sub(secondary_tca[0], primary_tca[0]), _sub(secondary_tca[1], primary_tca[1]), covariance_a, covariance_b)
        assert abs(b_plane["xiKm"] - expected["bPlane"]["xiKm"]) <= 1e-6, (scenario["id"], "xi")
        assert abs(b_plane["zetaKm"] - expected["bPlane"]["zetaKm"]) <= 1e-6, (scenario["id"], "zeta")
        for index in range(3):
            value = b_plane["covariance"][index]
            assert abs(value - expected["bPlane"]["covariance"][index]) <= 1e-6 * max(1.0, abs(value)), (scenario["id"], "cov", index)
        probability = collision_probability(b_plane["xiKm"], b_plane["zetaKm"], b_plane["covariance"], scenario["hardBodyKm"])
        assert abs(probability - expected["bPlane"]["probability"]) <= TOL["probabilityRelative"] * expected["bPlane"]["probability"], (scenario["id"], "pc")

        cam = plan_cw_avoidance(
            scenario["camStateRtn"]["deltaR"],
            scenario["camStateRtn"]["deltaV"],
            scenario["camMeanMotionRadS"],
            scenario["camLeadS"],
            scenario["camTargetMissKm"],
            b_plane["covariance"],
            scenario["hardBodyKm"],
        )
        for axis in range(3):
            assert abs(cam["deltaVKms"][axis] - expected["cam"]["deltaVKms"][axis]) <= TOL["cwDeltaVKms"], (scenario["id"], "dv", axis)
        assert abs(cam["missBeforeKm"] - expected["cam"]["missBeforeKm"]) <= 1e-6, (scenario["id"], "missBefore")
        assert abs(cam["missAfterKm"] - expected["cam"]["missAfterKm"]) <= 1e-6, (scenario["id"], "missAfter")
