# AetherLab - Project AGENTS.md

Scope: this file documents the aether-lab repository for agent sessions.
It supplements the global AGENTS.md.

## What this repository is

AetherLab is a real-time orbital mechanics, satellite constellation and
laser-mesh simulator. It is a Vite + React + TypeScript SPA with Three.js
rendering, plus Go and Python Vercel serverless functions and a Rust/Wasm
physics kernel.

## Routes and API contracts

Frontend routes: single page (`/`), five mission presets rendered client-side.
Flight Director sheets: `O` orbit, `D` docking, `G` GNC, `P` porkchop, `S` swarm
designer, `C` cislunar, `X` crisis drills, `V` vault.

| Route | Runtime | Contract |
| --- | --- | --- |
| `POST /api/go/mesh-router` | Go (`api/go/mesh-router.go`) | `{ from: {id, pos[3]}, to: {id, pos[3]}, satellites: [{id, pos[3]}], maxRangeKm }` -> `{ reachable, path[], totalKm, latencyMs, legs[] }` (ECEF km) |
| `POST /api/py/launch_optimizer` | Python (`api/py/launch_optimizer.py`) | `{ inclinationDeg, latitudeDeg, targetAltitudeKm, stages: [{ispSeconds, wetMassKg, dryMassKg}] }` -> `{ azimuthDeg, stageDeltaVKmS[], totalDeltaVKmS, hohmann, biElliptic, feasible, note }` |
| `POST /api/optimal-control` | Go (`api/optimal-control/index.go`) | `{ x1, x2, dt }` -> `{ points[], switchingCurve[], controls[], switches, finalTime, finalError }` |
| `POST /api/monte-carlo` | Go (`api/monte-carlo/index.go`) | `{ r[3], v[3], sigmaPosKm, sigmaVelKmS, samples, dt, seed }` -> `{ mean, stdDevKm, semiMajor3SigmaKm, semiMinor3SigmaKm, angleDeg, containedFraction, elapsedMicros }` |
| `POST /api/py/kalman_orbit` | Python (`api/py/kalman_orbit.py`) | `{ state[6], measurements[{ground[3], rangeKm, rangeRateKmS, dt}], p0Diag? }` -> `{ estimate, covarianceTrace, positionSigmaKm, traceHistory, updates }` |
| `POST /api/py/gnc_copilot` | Python (`api/py/gnc_copilot.py`) | `{ propellantKg, dryMassKg, ispSeconds, requiredDeltaVMs, thermalMarginC, linkMarginDb, batterySoc, clockSeconds }` -> `{ status, margins, patches[{command, rationale}], summary }` |
| `POST /api/py/nav_filters` | Python (`api/py/nav_filters.py`) | `{ runs, seed, steps, dt, starSigma, gyroNoise, biasRandomWalk }` -> `{ mekNees, ukfNees, mekfConsistent, ukfConsistent, samples }` (Monte Carlo covariance consistency) |
| `POST /api/py/primer_optimizer` | Python (`api/py/primer_optimizer.py`) | `{ A: number[][], b: number[] }` -> `{ feasible, u[], cost, dual[], support[], residualNorm }` (exact min-L1 impulse solution) |
| `POST /api/py/formation_gnc` | Python (`api/py/formation_gnc.py`) | `{ mu, a, e, theta, dTheta, qPosition, qVelocity, rControl }` -> `{ state, stm, controlInfluence, gain, dareIterations, dareResidual, lyapunovBefore, lyapunovAfter, stabilizing }` |

Both endpoints are optional at runtime: the client falls back to the
TypeScript implementation (`src/api/remote.ts` guards with AbortController,
1.2 s timeout and schema validation).

Static asset: `/wasm/aether_orbital.wasm` served with `application/wasm`.

## Environment variables

No variables are required. See `.env.example` for optional overrides
(`VITE_EDGE_BASE_URL`, `VITE_DEBRIS_CAP`) and CLI-only deployment credentials
(`VERCEL_TOKEN`, `GH_TOKEN`). Never commit real values.

## Build and test pipeline (4 languages)

```powershell
npm install
npm run dev            # Vite dev server
npx tsc --noEmit       # TypeScript typecheck (tsc -b in build)
npx vitest run         # TypeScript simulation + DSL + routing tests
npm run build          # production bundle

# Rust/Wasm kernel
cd rust-orbital
cargo test                                   # native unit tests
cargo build --target wasm32-unknown-unknown --release
# copy target/wasm32-unknown-unknown/release/aether_orbital.wasm to ../public/wasm/

# Go edge router (from repo root)
go test ./...

# Python optimizer
python -m pytest tests/python -q
```

On Windows without MSVC, install the GNU Rust toolchain:
`rustup toolchain install stable-x86_64-pc-windows-gnu` and run
`cargo +stable-x86_64-pc-windows-gnu test`.

## Deployment

```powershell
vercel link --yes
vercel --prod
```

Static fallback when the Vercel quota is exhausted: `.github/workflows/pages.yml`
builds with `GITHUB_PAGES=true` (Vite base `/<repo>/`) and publishes `dist` to
GitHub Pages. Cloudflare Pages can use the same build: command `npm run build`,
output directory `dist`. Verify locally with `npm run build && npm run preview`.

Project name: `aether-lab`. Framework preset: Vite. Output: `dist`.
Vercel CLI auth is separate from app runtime; no secrets are baked in.

## GitHub

`gh repo create aether-lab --public --source=. --remote=origin --push`
(falls back to manual instructions when `gh` is not authenticated).

## Conventions

- Units: km, seconds, km/s; angles radians internally, degrees in UI.
- Physics must stay deterministic and testable without a browser.
- Rust/Wasm is optional at runtime; TypeScript is the always-available fallback.
- Keep heavy loops out of React render; UI snapshots at ~7 Hz from `MissionWorld`.
- New next-tier modules: `src/sim/constellationDesigner.ts` (Walker shell, coverage,
  crosslinks), `src/sim/kessler.ts` (`simulateCascade`, `planAvoidanceBurn`),
  `src/sim/cislunar.ts` (CR3BP libration points, halo shooting, manifolds,
  station-keeping) and `src/sim/crisisDrills.ts` (four scored scenarios).
- Panels: `ConstellationDesigner`, `CislunarPanel`, `CrisisDrillPanel` mounted from
  `MissionSheets`; `MissionWorld` exposes `loadConstellation`, `injectBreakup` and
  `setKesslerCascade`.
- Extreme astrodynamics: `src/sim/cr3bp.ts` (DOP853 8th order, 42-state variational
  STM, monodromy eigen-analysis, STM differential correction, multiple shooting),
  `src/sim/primerVector.ts` (exact L1 impulses, primer history) and
  `src/sim/navigationFilter.ts` (MEKF + UKF anomaly drills). Rust mirrors the
  integrator/STM in `rust-orbital/src/lib.rs`.
- Low-bandwidth telemetry: `src/lib/telemetry/ephemerisCodec.ts` (Go parity in
  `internal/telemetry/ephemeris.go`, shared golden fixture under
  `internal/telemetry/testdata/`), `src/sim/csrConstellation.ts`,
  `src/lib/telemetry/pcg64.ts` and `src/lib/telemetry/flightRecorder.ts`.
- Console panels: `NrhoGncPanel`, `TelemetryLinkPanel`, `FormationGncPanel` and
  `TransferPlannerPanel` (inside `CislunarPanel` tabs) and
  `AnomalyRecoveryConsole` (inside the drills sheet).
- Formation GNC: `src/sim/formationGnc.ts` (Tschauner-Hempel STM, DARE/LQR,
  keep-out ellipsoid) mirrored in `rust-orbital/src/lib.rs` and
  `api/py/formation_gnc.py`. Cislunar transfer: `src/sim/cislunarTransfer.ts`
  (universal Lambert seed + CR3BP multiple-shooting correction, porkchop).
  Dispersion: `src/sim/monteCarloDispersion.ts` with Go parity in
  `internal/dispersion/montecarlo.go` and a shared golden fixture.
