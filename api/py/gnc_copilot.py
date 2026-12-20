"""AetherLab GNC co-pilot.

Vercel Python serverless function: POST /api/py/gnc_copilot
Analyzes propellant, thermal and link-budget margins and emits one-click
corrective burn patches for the Flight Computer DSL.
"""

from __future__ import annotations

import json
import math
from http.server import BaseHTTPRequestHandler

G0 = 9.80665


def delta_v_budget(propellant_kg: float, dry_mass_kg: float, isp_seconds: float) -> float:
    """Available delta-v in m/s from the rocket equation."""
    if propellant_kg <= 0 or dry_mass_kg <= 0 or isp_seconds <= 0:
        return 0.0
    return isp_seconds * G0 * math.log((dry_mass_kg + propellant_kg) / dry_mass_kg)


def _status(value: float, watch: float, critical: float) -> str:
    if value < critical:
        return "CRITICAL"
    if value < watch:
        return "WATCH"
    return "NOMINAL"


def analyze_margins(payload: dict) -> dict:
    propellant = float(payload.get("propellantKg", 180))
    dry_mass = float(payload.get("dryMassKg", 1200))
    isp = float(payload.get("ispSeconds", 310))
    required_dv = float(payload.get("requiredDeltaVMs", 250))
    thermal_margin = float(payload.get("thermalMarginC", 42))
    link_margin = float(payload.get("linkMarginDb", 8.5))
    battery_soc = float(payload.get("batterySoc", 0.82))
    clock = max(0.0, float(payload.get("clockSeconds", 120)))

    available_dv = delta_v_budget(propellant, dry_mass, isp)
    dv_margin = available_dv - required_dv

    thermal_status = _status(thermal_margin, 30, 10)
    link_status = _status(link_margin, 6, 3)
    power_status = "CRITICAL" if battery_soc < 0.2 else "WATCH" if battery_soc < 0.35 else "NOMINAL"
    prop_status = "CRITICAL" if dv_margin < 0 else "WATCH" if dv_margin < 25 else "NOMINAL"

    statuses = [prop_status, thermal_status, link_status, power_status]
    if "CRITICAL" in statuses:
        overall = "NO-GO"
    elif "WATCH" in statuses:
        overall = "CAUTION"
    else:
        overall = "GO"

    patches = []
    if dv_margin < 0:
        feasible = max(0.0, required_dv + dv_margin)
        patches.append(
            {
                "command": f"AT T+{int(clock):05d}s BURN PROGRADE {feasible:.1f} m/s;",
                "rationale": f"Trim the planned burn to the {available_dv:.0f} m/s the tank can actually deliver.",
            }
        )
    if link_status != "NOMINAL":
        trim = min(30.0, max(2.0, (6 - link_margin) * 2))
        patches.append(
            {
                "command": f"AT T+{int(clock) + 60:05d}s BURN NORMAL {trim:.1f} m/s;",
                "rationale": "Nudge the orbital plane toward the tracking station to recover link margin.",
            }
        )
    if thermal_status != "NOMINAL":
        trim = min(15.0, max(1.0, (30 - thermal_margin) * 0.8))
        patches.append(
            {
                "command": f"AT T+{int(clock) + 120:05d}s BURN RETROGRADE {trim:.1f} m/s;",
                "rationale": "Lower the orbit slightly to shorten solar exposure and cool the bus.",
            }
        )
    if power_status != "NOMINAL":
        patches.append(
            {
                "command": f"AT T+{int(clock) + 180:05d}s BURN RETROGRADE {min(10.0, (0.35 - battery_soc) * 40):.1f} m/s;",
                "rationale": "Reduce duty cycle demand by lowering the operational orbit.",
            }
        )

    return {
        "status": overall,
        "margins": {
            "deltaVAvailableMs": available_dv,
            "deltaVMarginMs": dv_margin,
            "thermalMarginC": thermal_margin,
            "linkMarginDb": link_margin,
            "batterySoc": battery_soc,
            "propellantStatus": prop_status,
            "thermalStatus": thermal_status,
            "linkStatus": link_status,
            "powerStatus": power_status,
        },
        "patches": patches,
        "summary": (
            f"{overall}: propellant {prop_status.lower()}, thermal {thermal_status.lower()}, "
            f"link {link_status.lower()}, power {power_status.lower()}."
        ),
    }


class handler(BaseHTTPRequestHandler):
    """Vercel Python entrypoint."""

    def _send(self, status, body):
        raw = json.dumps(body).encode("utf-8")
        self.send_response(status)
        self.send_header("content-type", "application/json")
        self.send_header("cache-control", "no-store")
        self.send_header("content-length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self):  # noqa: N802
        self._send(200, {"service": "aether-lab-gnc-copilot", "method": "POST"})

    def do_POST(self):  # noqa: N802
        try:
            length = int(self.headers.get("content-length") or 0)
            if length <= 0 or length > 200_000:
                self._send(422, {"error": "invalid content length"})
                return
            payload = json.loads(self.rfile.read(length).decode("utf-8"))
            if not isinstance(payload, dict):
                self._send(422, {"error": "JSON object required"})
                return
            self._send(200, analyze_margins(payload))
        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            self._send(400, {"error": f"bad request: {exc}"})
        except Exception as exc:  # pragma: no cover - defensive
            self._send(500, {"error": f"co-pilot failure: {exc}"})
