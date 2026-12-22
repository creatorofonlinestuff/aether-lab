import json
from sgp4.api import Satrec

CASES = {
    "ISS": (
        "1 25544U 98067A   26356.41438001  .00006286  00000+0  11819-3 0  9997",
        "2 25544  51.6325  88.4731 0006733 155.1090 205.0224 15.49955939600937",
    ),
    "GPS": (
        "1 26407U 00040A   26356.00177788  .00000112  00000+0  00000+0 0  9995",
        "2 26407  54.8201 207.7089 0112868 305.7724 226.7285  2.00559467193719",
    ),
    "MOLNIYA": (
        "1 90201U 26001A   26357.00000000  .00000000  00000-0  00000-0 0  9990",
        "2 90201  63.4000 120.0000 7200000 270.0000   0.0000  2.00600000123456",
    ),
}


def fix(line):
    total = sum(int(c) for c in line[:68] if c.isdigit()) + line[:68].count("-")
    return line[:68] + str(total % 10)


TIMES = [0.0, 30.0, 90.0, 360.0]
out = {}
for name, (l1, l2) in CASES.items():
    l1, l2 = fix(l1), fix(l2)
    sat = Satrec.twoline2rv(l1, l2)
    rows = []
    for t in TIMES:
        e, r, v = sat.sgp4_tsince(t)
        rows.append({"tMin": t, "error": e, "r": list(r), "v": list(v)})
    out[name] = {"line1": l1, "line2": l2, "rows": rows}
print(json.dumps(out, indent=1))
