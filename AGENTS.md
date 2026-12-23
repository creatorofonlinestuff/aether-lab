# AetherLab - Project AGENTS.md

Scope: this file documents the aether-lab repository for agent sessions.
It supplements the global AGENTS.md.

## What this repository is

AetherLab is a real-time orbital mechanics, satellite constellation and
laser-mesh simulator. It is a Vite + React + TypeScript SPA with Three.js
rendering, plus Go and Python Vercel serverless functions and a Rust/Wasm
physics kernel.

## Module blueprints

`docs/modules/` is the deep engineering reference; this file is the short index.
Read the matching blueprint before changing a subsystem:

| Blueprint | Scope |
| --- | --- |
| `docs/modules/README.md` | Index, layering rule, 1e-9 parity policy, verification commands |
| `01-cr3bp-stm-and-nrho-manifolds.md` | DOP853, 42-state variational STM, Jacobi conservation, halo shooting, manifolds, multiple shooting |
| `02-mekf-ukf-anomaly-navigation.md` | Multiplicative EKF, sigma-point UKF, innovation gating, NEES, fault drills |
| `03-formation-gnc-lambert-and-sep.md` | Tschauner-Hempel STM, DARE/LQR, keep-out, multi-rev Lambert, SEP primer vector |
| `04-convex-lunar-landing-guidance.md` | LCvx powered descent, projected ADMM + SOC projection, TOF bisection, dispersion ellipses; 6-DOF SCvx with hazard avoidance, Euler rigid body, dual quaternions |
| `05-elias-fano-ephemeris-and-isl-graph.md` | Delta-ZigZag + Elias-Fano codec, CSR ISL graph, GDOP/PDOP, link budget, PCG64/Merkle |
| `06-mission-control-ui-and-mobile-rail.md` | Cislunar Lab tabs, Director sheets, 34 px mobile rail, WebGL lifecycle invariants |

`npm run check:graph` enforces the zero-circular-dependency layering rule over
`src/` (152 files, 448 local edges at this milestone).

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
npm run check:graph    # zero-cycle + layering gate over src/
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
- CR3BP→descent handoff: `src/sim/descentHandoff.ts` converts a synodic state
  into a Moon-relative ENU `LunarLandingConfig`. LCvx diagnostics and dual
  warm-starts live in `src/sim/lunarLandingGnc.ts`; the MEKF 3σ ellipse is in
  `src/components/LandingSepPanel.tsx`.
- Numerics are leaves: `src/sim/dop853.ts` (adaptive DOP853) and
  `src/sim/linalg.ts` (dense linear algebra) import no dynamics; `cr3bp.ts`
  re-exports their public surface for compatibility. Solvers import the leaf
  directly instead of reaching through the CR3BP hub.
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
- 6-DOF descent: `src/sim/poweredDescent6dof.ts` (dual-quaternion pose algebra,
  Euler rigid body with gimbal/RCS/slosh torques, hazard keep-out map,
  trust-region SCvx, terminal shooting polish and the < 5 cm pinpoint gate).
  Parity kernels: `api/py/descent_6dof.py`, `rust-orbital/src/lib.rs` and
  `internal/descent6dof/` against `shared/descent6dof-vectors.json`.
  UI card in `LandingSepPanel` with `Descent3DView` (Three.js DEM, hazards,
  attitude, plume, RCS, slosh, timeline scrubber).
- Pinpoint presets and feeds: `src/sim/lunarSites.ts` (LOLA site presets with
  SPICE DE440 gravity), `src/data/celestrak.ts` (live GP TLE + cached fallback)
  and `src/wasm/orbitalKernel.ts` (`aether_solve_lunar_landing` Rust/Wasm seed,
  engine switcher in the landing card).
- Pinpoint verification: `src/sim/__tests__/descentFixture.ts` (shared preset),
  `src/sim/__tests__/descentPresets.test.ts` (every site/preset < 5 cm),
  `tests/descentMonteCarlo.test.ts` (100-run adversarial dispersion, >= 98 %)
  and `src/wasm/__tests__/descentKernelWasm.test.ts` (Wasm seed parity +
  end-to-end gate).
- Multi-planet descent: `src/sim/descentPlanets.ts` (Moon / Mars EDL / Earth
  VTVL bodies and sites). The atmosphere, drag, wind, aero-moment and grid-fin
  model lives in `poweredDescent6dof.ts`; atmospheric modes use the drag-aware
  hoverslam seed plus terminal shooting instead of the vacuum convex SCvx.
  Tests: `src/sim/__tests__/descentPlanets.test.ts` and
  `tests/descentMultiPlanetMonteCarlo.test.ts` (150 runs, >= 98 %).
- Conjunction workbench: `src/sim/conjunction.ts` (SGP4/SDP4 via
  `satellite.js` for TLE/OMM objects, Kepler + J2 fallback, golden-section TCA,
  B-plane anisotropic-covariance Pc, multi-rev Lambert rendezvous and
  minimum-Δv CAM) with the `CONJUNCTION` tab in `ConstellationDesigner`. Tests:
  `src/sim/__tests__/conjunction.test.ts` and
  `src/sim/__tests__/sgp4Vallado.test.ts` (python-sgp4 reference vectors).
- Portable SGP4/SDP4 kernel: `src/sim/sgp4.ts` with parity ports
  `api/py/sgp4_kernel.py`, `internal/sgp4/sgp4.go` and
  `rust-orbital/src/sgp4.rs`, all checked against `shared/sgp4-vectors.json`
  (LEO, SSO, Molniya, GEO, GPS at 0/360/1440/4320 min) within 1e-6 km and
  1e-9 km/s. Tests: `src/sim/__tests__/sgp4Kernel.test.ts`,
  `tests/python/test_sgp4.py`, `internal/sgp4/sgp4_test.go` and
  `rust-orbital/tests/sgp4_vectors.rs`.
- Portable RTN conjunction kernel: `src/sim/rtnConjunction.ts` (RTN frame with
  transport-theorem velocity, Brent TCA, B-plane covariance projection,
  Gauss-Legendre Pc, CW minimum-Δv CAM) with parity ports
  `api/py/rtn_conjunction.py`, `internal/rtnconjunction/` and
  `rust-orbital/src/rtn_conjunction.rs` against
  `shared/rtn-conjunction-vectors.json` (generated by
  `scripts/generate-rtn-vectors.py` from python-sgp4 + golden-section TCA +
  midpoint Pc + closed-form CW). Tests:
  `src/sim/__tests__/rtnConjunction.test.ts`,
  `tests/python/test_rtn_conjunction.py`,
  `internal/rtnconjunction/rtnconjunction_test.go` and
  `rust-orbital/tests/rtn_conjunction.rs`.
- 3D RTN encounter view: `src/components/Rtn3DView.tsx` (RTN axes, secondary
  ribbon, 1σ/3σ B-plane ellipses, HBR sphere, post-burn ghost) rendered in the
  `CONJUNCTION` tab of `ConstellationDesigner`.
- HIL replay: `Descent3DView` carries the live telemetry strip (altitude,
  vertical/horizontal velocity, thrust vs drag, tilt vs wall, mass, terminal
  miss, hazard clearance), the tilt-cone envelope and 1×-50× playback; the
  `PoweredDescent6DofCard` adds a 3σ harsh-dispersion replay toggle.
- Unified solver endpoint: `src/api/solveApi.ts` (`POST /api/solve`) serves both
  conjunction screening and 6-DOF descent, with `X-Solver-Runtime` /
  `X-Solve-Ms` headers; bundled to `api/solve.js` by
  `scripts/build-edge-solve.mjs`. Test: `tests/solveApi.test.ts`.
- CCSDS telemetry: `src/export/ccsds.ts` (OEM v2.0 + CDM KVN export, strict
  parser, round-trip validator). Test: `src/export/__tests__/ccsds.test.ts`.
- Harsh dispersion: `tests/descentMultiPlanetMonteCarlo250.test.ts` (250 runs
  with 3σ state, ±15 % mass, ±20 % density and 25 m/s crosswind). Current pass
  rate 100 % (regression floor 98 %), exceeding the 99.2 % flight-readiness
  target; the free-final-time shooter levers are described in the README.
- Edge API solver: `api/descent/solve.ts` (`POST /api/descent/solve`, Node
  serverless, strict bounded inputs) powers the `EDGE API` engine chip. Test:
  `api/descent/__tests__/solve.test.ts`. UI documentation lives in
  `docs/ui/multi-planet-and-conjunction.md` because the Figma MCP is
  rate-limited on the Starter plan.
