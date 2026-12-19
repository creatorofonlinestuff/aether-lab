"""AetherLab launch and delta-v optimizer.

Vercel Python serverless function: POST /api/py/launch_optimizer
Computes multi-stage Tsiolkovsky budgets, launch azimuth from site latitude
and Hohmann / bi-elliptic transfer trade-offs.
"""

from __future__ import annotations

import json
import math
from http.server import BaseHTTPRequestHandler

MU_EARTH = 398600.4418
R_EARTH = 6378.137
G0 = 9.80665
LEO_RADIUS = R_EARTH + 200.0


def tsiolkovsky_delta_v(isp_seconds: float, wet_mass_kg: float, dry_mass_kg: float) -> float:
    """Ideal delta-v for one stage (m/s)."""
    if dry_mass_kg <= 0 or wet_mass_kg <= dry_mass_kg:
        return 0.0
    return isp_seconds * G0 * math.log(wet_mass_kg / dry_mass_kg)


def launch_azimuth(inclination_deg: float, latitude_deg: float) -> float | None:
    """Azimuth from north: sin(A) = cos(i) / cos(lat). None when unreachable."""
    ratio = math.cos(math.radians(inclination_deg)) / math.cos(math.radians(latitude_deg))
    if abs(ratio) > 1.0:
        return None
    return math.degrees(math.asin(ratio))


def hohmann_transfer(r1_km: float, r2_km: float) -> dict:
    a_transfer = (r1_km + r2_km) / 2.0
    v1 = math.sqrt(MU_EARTH / r1_km)
    v2 = math.sqrt(MU_EARTH / r2_km)
    v_perigee = math.sqrt(MU_EARTH * (2.0 / r1_km - 1.0 / a_transfer))
    v_apogee = math.sqrt(MU_EARTH * (2.0 / r2_km - 1.0 / a_transfer))
    dv1 = abs(v_perigee - v1)
    dv2 = abs(v2 - v_apogee)
    return {
        "dv1KmS": dv1,
        "dv2KmS": dv2,
        "totalKmS": dv1 + dv2,
        "transferTimeS": math.pi * math.sqrt(a_transfer**3 / MU_EARTH),
    }


def bi_elliptic_transfer(r1_km: float, r2_km: float, apogee_radius_km: float) -> dict:
    rb = max(apogee_radius_km, r1_km, r2_km)
    a1 = (r1_km + rb) / 2.0
    a2 = (r2_km + rb) / 2.0
    v1 = math.sqrt(MU_EARTH / r1_km)
    v2 = math.sqrt(MU_EARTH / r2_km)
    v1p = math.sqrt(MU_EARTH * (2.0 / r1_km - 1.0 / a1))
    vb1 = math.sqrt(MU_EARTH * (2.0 / rb - 1.0 / a1))
    vb2 = math.sqrt(MU_EARTH * (2.0 / rb - 1.0 / a2))
    v2a = math.sqrt(MU_EARTH * (2.0 / r2_km - 1.0 / a2))
    dv1 = abs(v1p - v1)
    dv2 = abs(vb2 - vb1)
    dv3 = abs(v2 - v2a)
    t1 = math.pi * math.sqrt(a1**3 / MU_EARTH)
    t2 = math.pi * math.sqrt(a2**3 / MU_EARTH)
    return {
        "dv1KmS": dv1,
        "dv2KmS": dv2 + dv3,
        "totalKmS": dv1 + dv2 + dv3,
        "transferTimeS": t1 + t2,
        "apogeeRadiusKm": rb,
    }


def optimize_launch(payload: dict) -> dict:
    inclination = float(payload.get("inclinationDeg", 51.6))
    latitude = float(payload.get("latitudeDeg", 13.72))
    target_altitude = float(payload.get("targetAltitudeKm", 35786.0))
    stages = payload.get("stages") or [
        {"ispSeconds": 280.0, "wetMassKg": 500000.0, "dryMassKg": 60000.0},
        {"ispSeconds": 340.0, "wetMassKg": 120000.0, "dryMassKg": 10000.0},
    ]

    azimuth = launch_azimuth(inclination, latitude)
    stage_dv = [
        tsiolkovsky_delta_v(float(s.get("ispSeconds", 300)), float(s.get("wetMassKg", 0)), float(s.get("dryMassKg", 0)))
        for s in stages
    ]
    total = sum(stage_dv)
    target_radius = R_EARTH + target_altitude
    hohmann = hohmann_transfer(LEO_RADIUS, target_radius)
    bi_elliptic = bi_elliptic_transfer(LEO_RADIUS, target_radius, target_radius * 3.0)
    feasible = azimuth is not None and total / 1000.0 >= hohmann["totalKmS"]

    if azimuth is None:
        note = "Inclination below launch-site latitude: plane change during ascent required."
    elif feasible:
        note = "Launch azimuth reachable; stack has sufficient delta-v margin."
    else:
        note = "Stack delta-v below Hohmann requirement: add propellant or stage."

    return {
        "azimuthDeg": azimuth,
        "stageDeltaVKmS": [dv / 1000.0 for dv in stage_dv],
        "totalDeltaVKmS": total / 1000.0,
        "hohmann": hohmann,
        "biElliptic": bi_elliptic,
        "feasible": feasible,
        "note": note,
    }


class handler(BaseHTTPRequestHandler):
    """Vercel Python entrypoint."""

    def _send(self, status: int, body: dict) -> None:
        raw = json.dumps(body).encode("utf-8")
        self.send_response(status)
        self.send_header("content-type", "application/json")
        self.send_header("cache-control", "no-store")
        self.send_header("content-length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self) -> None:  # noqa: N802
        self._send(200, {"service": "aether-lab-launch-optimizer", "method": "POST"})

    def do_POST(self) -> None:  # noqa: N802
        try:
            length = int(self.headers.get("content-length") or 0)
            if length <= 0 or length > 200_000:
                self._send(422, {"error": "invalid content length"})
                return
            payload = json.loads(self.rfile.read(length).decode("utf-8"))
            if not isinstance(payload, dict):
                self._send(422, {"error": "JSON object required"})
                return
            self._send(200, optimize_launch(payload))
        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            self._send(400, {"error": f"bad request: {exc}"})
        except Exception as exc:  # pragma: no cover - defensive edge guard
            self._send(500, {"error": f"optimizer failure: {exc}"})
