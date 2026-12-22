"""Cross-language parity for the 6-DOF descent kernels against the shared fixture."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
FIXTURE = json.loads((ROOT / "shared" / "descent6dof-vectors.json").read_text(encoding="utf-8"))
TOL = FIXTURE["tolerance"]

SPEC = importlib.util.spec_from_file_location("descent_6dof", ROOT / "api" / "py" / "descent_6dof.py")
assert SPEC and SPEC.loader
descent = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(descent)


def close(got, want, tol=TOL):
    return abs(got - want) <= tol * max(1.0, abs(got), abs(want))


def close_vector(got, want, label="", tol=TOL):
    assert len(got) == len(want), f"{label}: length {len(got)} != {len(want)}"
    for index, (a, b) in enumerate(zip(got, want)):
        assert close(a, b, tol), f"{label}[{index}]: {a!r} != {b!r}"


def test_dual_quaternion_parity():
    for case in FIXTURE["dualQuaternion"]:
        pose = descent.dual_quat_from_pose(case["attitude"], case["translation"])
        round_trip = descent.dual_quat_to_pose(pose)
        close_vector(round_trip["attitude"], case["expectedPose"]["attitude"], label="attitude")
        close_vector(round_trip["positionM"], case["expectedPose"]["position"], label="position")
        second = descent.dual_quat_from_pose(case["secondAttitude"], case["secondTranslation"])
        composed = descent.dual_quat_multiply(pose, second)
        close_vector(composed["real"], case["expectedComposed"]["real"], label="composed.real")
        close_vector(composed["dual"], case["expectedComposed"]["dual"], label="composed.dual")
        close_vector(descent.dual_quat_transform_point(pose, case["point"]), case["expectedPoint"], label="point")
        error = descent.dual_quat_pose_error(pose, composed)
        close_vector(error["positionM"], case["expectedError"]["position"], label="error.position")
        assert close(error["angleRad"], case["expectedError"]["angleRad"]), error["angleRad"]


def test_hazard_projection_parity():
    for case in FIXTURE["hazardProjection"]:
        projected = descent.project_hazards(case["position"], case["hazards"], case["marginM"])
        close_vector(projected, case["expectedProjected"], label="projected")
        clearance = descent.min_hazard_clearance(projected, case["hazards"])
        if case["expectedClearance"] is None:
            assert clearance == float("inf")
        else:
            assert close(clearance, case["expectedClearance"]), (clearance, case["expectedClearance"])
        cylinder = descent.hazard_clearance(projected, case["hazards"][0])
        if case["expectedCylinderClearance"] is None:
            assert cylinder == float("inf")
        else:
            assert close(cylinder, case["expectedCylinderClearance"]), (cylinder, case["expectedCylinderClearance"])


def test_slosh_parity():
    for case in FIXTURE["slosh"]:
        got = descent.slosh_step(case["state"], case["lateralAccel"], case["h"], case["model"])
        close_vector(got, case["expected"], label="slosh")


def test_rigid_body_derivative_parity():
    for case in FIXTURE["rigidBodyDerivative"]:
        got = descent.rigid_body_derivative(case["state"], case["control"], case["plant"])
        close_vector(got, case["expected"], label="derivative")


def test_rk4_step_parity():
    for case in FIXTURE["rk4Step"]:
        got = descent.rk4_step(case["state"], case["control"], case["dt"], case["plant"], case["substeps"])
        close_vector(got, case["expected"], label="rk4")
