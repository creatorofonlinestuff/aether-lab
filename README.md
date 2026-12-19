# AETHERLAB

**Real-Time Orbital Mechanics, Satellite Constellation & Laser-Mesh Network Simulator.**

A zero-cost, polyglot mission-control platform: a custom Three.js Earth with day/night
terminator lighting, Keplerian trajectory rendering, optical inter-satellite links and
a Rust/Wasm physics kernel backed by Go and Python serverless functions.

Live: **https://aether-lab-ten.vercel.app** · Repo: **https://github.com/creatorofonlinestuff/aether-lab**

## Mission presets

| Preset | What it demonstrates |
| --- | --- |
| **NavIC / IRNSS** | 3 GEO + 4 IGSO satellites, J2 nodal precession, ground segment over India |
| **Global LEO Laser-Mesh** | 120-satellite Walker Delta shell routing Gurugram -> New York -> Tokyo packets with ms ping telemetry |
| **Hohmann Transfer** | Interactive prograde/normal burn planner morphing the transfer ellipse, apogee/perigee, plane change |
| **Kessler Cascade** | Hypervelocity breakup, momentum-conserving debris clouds, secondary collisions, atmospheric decay |

## Polyglot architecture

```
                      +-------------------------------+
                      |  React 19 + Vite + Three.js   |
                      |  mission-control UI / WebGL   |
                      +---------------+---------------+
                                      |
            +-------------------------+-------------------------+
            |                         |                         |
  +---------v----------+   +----------v-----------+   +---------v---------+
  | Rust -> Wasm       |   | Go edge function     |   | Python function   |
  | Kepler / J2 / drag |   | Dijkstra laser mesh  |   | Tsiolkovsky /     |
  | / collision kernel |   | ray-sphere LOS      |   | azimuth / Hohmann |
  +--------------------+   +----------------------+   +-------------------+
            |
  TypeScript fallback for every layer (always available, deterministic)
```

- **Rust/Wasm** (`rust-orbital/`): Newton-Raphson Kepler solver, J2 secular rates,
  exponential drag decay, ray-sphere occlusion, zero-mean fragmentation impulses.
  Compiled with the plain C ABI (`wasm32-unknown-unknown`, no wasm-bindgen).
- **Go** (`api/go/mesh-router.go`): Vercel function; Dijkstra over the 3D laser mesh,
  Earth occlusion, speed-of-light edge weights.
- **Python** (`api/py/launch_optimizer.py`): Vercel function; multi-stage Tsiolkovsky,
  launch azimuth, Hohmann vs bi-elliptic trade-offs.
- **TypeScript** (`src/sim/`): the full simulation core - orbit propagation, constellations,
  routing fallback, Kessler field, maneuver DSL - plus the always-on fallback path.

## Flight computer DSL

The burn console accepts timed maneuvers:

```
AT T+00:01:00 BURN PROGRADE 250 m/s;
AT T+00:03:00 BURN NORMAL -40 m/s;
DEPLOY PAYLOAD "AETHER-1";
```

Statements without `AT` inherit the previous timestamp. Executed burns re-epoch the
selected spacecraft's osculating elements from the current state vector.

## Quick start

```powershell
npm install
npm run dev
```

## Verification (4 languages)

```powershell
npx tsc --noEmit -p tsconfig.app.json   # TypeScript
npx vitest run                         # TS: Kepler, routing, DSL, Kessler, launch math
go test ./...                          # Go edge router
python -m pytest tests/python -q       # Python optimizer
cd rust-orbital; cargo test            # Rust kernel
npm run build                         # production bundle
```

## API contracts

`POST /api/go/mesh-router`

```json
{
  "from": { "id": "GUR", "pos": [x, y, z] },
  "to": { "id": "NYC", "pos": [x, y, z] },
  "satellites": [{ "id": "LEO-01A", "pos": [x, y, z] }],
  "maxRangeKm": 4200
}
```

returns `{ reachable, path[], totalKm, latencyMs, legs[] }` with all positions in
Earth-Centered Earth-Fixed km and latency in milliseconds.

`POST /api/py/launch_optimizer`

```json
{
  "inclinationDeg": 51.6,
  "latitudeDeg": 13.72,
  "targetAltitudeKm": 35786,
  "stages": [{ "ispSeconds": 280, "wetMassKg": 500000, "dryMassKg": 60000 }]
}
```

returns `{ azimuthDeg, stageDeltaVKmS[], totalDeltaVKmS, hohmann, biElliptic, feasible, note }`.

Both are optional: the client falls back to the TypeScript implementation on timeout
(1.2 s), HTTP error or schema mismatch.

## Deployment

```powershell
vercel link --yes
vercel --prod
```

No paid API keys and no environment variables are required. `.env.example`
documents optional overrides only.

## Ground segment

SDSC SHAR (Sriharikota), ISTRAC Bengaluru, Guiana Space Centre (Kourou),
Cape Canaveral SFS, Svalbard Satellite Station, plus Gurugram / New York / Tokyo
uplink endpoints for mesh routing.
