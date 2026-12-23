"""Generate shared/sgp4-vectors.json from python-sgp4 (Vallado lineage).

The fixture is committed so every runtime test (TypeScript, Rust, Go, Python)
checks its own SGP4/SDP4 kernel against the same independent reference.
"""
import json
import pathlib

from sgp4.api import Satrec

CASES = {
    # Near-earth LEO (period < 225 min).
    "LEO_ISS": (
        "1 25544U 98067A   26356.41438001  .00006286  00000+0  11819-3 0  9997",
        "2 25544  51.6325  88.4731 0006733 155.1090 205.0224 15.49955939600937",
    ),
    # Sun-synchronous LEO (near-earth, high inclination).
    "SSO_SENTINEL": (
        "1 40697U 15028A   26356.50000000  .00000116  00000+0  74334-4 0  9993",
        "2 40697  98.1812  43.2200 0001200  92.0000 268.1300 14.35512000 60000",
    ),
    # Molniya: 12-hour resonance, deep space (period >= 225 min).
    "MOLNIYA": (
        "1 90201U 26001A   26357.00000000  .00000000  00000-0  00000-0 0  9990",
        "2 90201  63.4000 120.0000 7200000 270.0000   0.0000  2.00600000123456",
    ),
    # GEO: 24-hour resonance, deep space.
    "GEO": (
        "1 90301U 26002A   26357.00000000  .00000000  00000-0  00000-0 0  9996",
        "2 90301   0.0500  95.0000 0001000 180.0000 180.0000  1.00270000 12345",
    ),
    # GPS: deep space, non-resonant lunar-solar regime.
    "GPS": (
        "1 26407U 00040A   26356.00177788  .00000112  00000+0  00000+0 0  9995",
        "2 26407  54.8201 207.7089 0112868 305.7724 226.7285  2.00559467193719",
    ),
}

TIMES_MIN = [0.0, 360.0, 1440.0, 4320.0]


def fix(line: str) -> str:
    total = sum(int(c) for c in line[:68] if c.isdigit()) + line[:68].count("-")
    return line[:68] + str(total % 10)


out = {"reference": "python-sgp4 2.27 (Vallado SGP4/SDP4)", "toleranceKm": 1e-6, "toleranceKmS": 1e-9, "cases": {}}
for name, (line1, line2) in CASES.items():
    line1, line2 = fix(line1), fix(line2)
    sat = Satrec.twoline2rv(line1, line2)
    rows = []
    for t in TIMES_MIN:
        error, r, v = sat.sgp4_tsince(t)
        if error != 0:
            raise SystemExit(f"{name} t={t} failed with error {error}")
        rows.append({"tMin": t, "r": list(r), "v": list(v)})
    out["cases"][name] = {"line1": line1, "line2": line2, "rows": rows}

path = pathlib.Path(__file__).resolve().parents[1] / "shared" / "sgp4-vectors.json"
path.write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8")
print(f"wrote {path} with {len(out['cases'])} cases x {len(TIMES_MIN)} epochs")
