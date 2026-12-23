import json
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "api" / "py"))

from sgp4_kernel import is_deep_space, sgp4, twoline2satrec  # noqa: E402

FIXTURE = json.loads((ROOT / "shared" / "sgp4-vectors.json").read_text(encoding="utf-8"))
TOL_KM = FIXTURE["toleranceKm"]
TOL_KMS = FIXTURE["toleranceKmS"]


def test_shared_vectors():
    for name, case in FIXTURE["cases"].items():
        record = twoline2satrec(case["line1"], case["line2"])
        for row in case["rows"]:
            result = sgp4(record, row["tMin"])
            assert result is not None, (name, row["tMin"], record["error"])
            r, v = result
            for axis in range(3):
                assert abs(r[axis] - row["r"][axis]) <= TOL_KM, (name, row["tMin"], "r", axis)
                assert abs(v[axis] - row["v"][axis]) <= TOL_KMS, (name, row["tMin"], "v", axis)


def test_deep_space_branch():
    for name in ("MOLNIYA", "GEO", "GPS"):
        case = FIXTURE["cases"][name]
        assert is_deep_space(twoline2satrec(case["line1"], case["line2"])), name
    case = FIXTURE["cases"]["LEO_ISS"]
    assert not is_deep_space(twoline2satrec(case["line1"], case["line2"]))
