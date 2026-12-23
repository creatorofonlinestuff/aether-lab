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
| **Lunar Free-Return** | RK45 CR3BP Earth-Moon free return, lunar SOI entry, periselene, re-entry corridor, peak G, thermal load, live TLI slider |

## Level 2 · Deep-Space GNC

- **Editorial design system** - Velvet Midnight + Archival Parchment themes, Fraunces /
  Inter / JetBrains Mono, three progressive modes: Observer, Flight Planner, GNC Lab.
- **6-DOF docking** - [D] camera, RCS translation on IJKL/HN, attitude on Q/E, R-bar /
  V-bar alignment rings, precision gate (< 0.10 m/s closing, < 1.0° alignment), scored runs.
- **Lambert + Clohessy-Wiltshire** universal-variable intercept guidance.
- **Math & GNC Lab** - six live visualizers: symplectic Verlet vs Euler energy drift,
  Stumpff/Lambert transfer, Pontryagin switching parabola, EKF covariance shrinking,
  Lyapunov attitude energy, relativistic Doppler + Earth umbra/battery.
- **Lunar free return** - adaptive Dormand-Prince RK45 in the CR3BP with live TLI
  re-integration, Moon + SOI shell rendering, corridor and thermal metrics.
- **Mission sonification** - Web Audio S-band Doppler beacon, AOS/LOS, burn and
  collision cues.
- **Eclipse power model** - conical umbra/penumbra, solar array wattage, battery state of
  charge and first-order thermal balance.
- **Mission Vault** - versioned, self-healing localStorage persistence plus NORAD TLE and
  JSON mission export.
- **Ground-track inset** - live Mercator map with constellation tracks, footprint swath
  and station markers.

## Level 3 · Interplanetary Windows, Entry & Fault-Tolerant GNC

- **Lambert porkchop plotter** - Earth→Mars and LEO→Moon departure/arrival grids
  (Stumpff universal variables), marching-squares Δv contours, hover/pin window
  inspection, Hohmann / bi-elliptic baselines, fuel-budget margin and one-click
  handoff of the departure Δv to the Flight Computer.
- **Atmospheric entry & aerobraking solver** - exponential atmosphere, Sutton-Graves
  stagnation heating `q̇ = k√(ρ/Rn)·v³`, planar lifting entry with RK4, bank-angle
  modulation (heat-rate hold / G-load hold / manual), Chapman corridor scan with
  capture-vs-skip classification, heat load and peak-load margins.
- **Fault-tolerant GNC** - star-tracker Sun blinding, IMU gyro bias and stuck-open
  thruster injection. The supervisor rejects outliers with innovation gating,
  re-acquires after a gating timeout, estimates gyro bias, and isolates the stuck
  valve onto the redundant thruster set. Naive vs fault-tolerant pointing error,
  detection latency and recovery are plotted live.
- **NORAD TLE import** - paste or upload a `.tle` file from the Mission Vault; parsed
  objects merge into the active constellation (round-trip tested against the exporter).

## Level 4 · Authenticated Space Link & Dual-Signed Vault

- **Ascon-128a + BLAKE3 sequence frames** - every simulated ground-station uplink and
  downlink is sealed with the NIST lightweight AEAD (KAT-validated against ascon-c),
  authenticated again with a keyed BLAKE3 MAC, and protected by a 64-frame replay
  window. The Mission Vault shows live sequence numbers, MAC prefixes and verified
  frames, plus a replay-attack test.
- **ML-DSA-65 + Ed25519 dual signatures** - exported TLE constellations and docking logs
  are signed with both a post-quantum and a classical signature. Verification requires
  the payload hash and both signatures to pass.
- Full format, key derivation, threat model and limitations: [`CRYPTO_SPEC.md`](CRYPTO_SPEC.md).

## Level 5 · Swarm Design, Cislunar Station-Keeping & Crisis Drills

- **Walker-Delta constellation designer** - live `i : T / P / F` shell editing with
  RAAN spacing `360/P` and inter-plane phasing `F·360/T`, one-click load into the 3D scene.
- **Coverage cones and laser crosslinks** - minimum-elevation footprint
  `ψ = acos(R cos ε / r) − ε`, per-station access tables, and Earth-occulted optical
  ISL edges with speed-of-light latency.
- **Kessler cascade screening** - fragmentation cloud propagation against a protected
  constellation, conjunction counting and minimum-norm radial avoidance burns.
- **Cislunar CR3BP lab** - differential-correction shooting of the Gateway NRHO, an
  Earth-Moon L1 halo and a Sun-Earth L2 halo; stable/unstable manifold tubes from the
  monodromy matrix; least-squares station-keeping impulse schedules.
- **Flight-director crisis drills** - four playable anomaly scenarios (LOX rupture,
  reaction-wheel saturation, star-tracker blinding, entry-corridor narrowing) scored on
  Δv efficiency, thermal margin and EKF convergence.

## Level 6 · Pinpoint 6-DOF Lunar Descent, Live Feeds & Solver Engines

- **Coupled 6-DOF SCvx powered descent** - Euler rigid body with gimbal, RCS and
  slosh torques, dual-quaternion pose output, terrain keep-out half-spaces and a
  trust-region outer loop. Terminal shooting polish drives the realized
  position/velocity residual to zero on the nonlinear plant.
- **Pinpoint terminal gate** - every preset is required to reach
  `terminal position < 0.05 m`, `terminal velocity < 0.05 m/s` and strictly
  positive hazard clearance. The UI badge, solver HUD and alert all read the same
  gate; there is no "25 m is close enough" threshold left.
- **Live Rust/Wasm solver engine** - the Rust `aether_solve_lunar_landing` export
  runs the LCvx guidance seed in the browser. The engine switcher chooses
  `TS` or `RUST WASM`; the HUD reports engine, solve time, SCvx iterations,
  terminal miss (cm) and fuel (kg) side by side. The Wasm binary also powers the
  Kepler backend. The 6-DOF SCvx outer loop stays in TypeScript, so the HUD
  always shows the engine that actually produced the seed. `EDGE API` is
  disabled: the Python/Go descent modules are parity kernels, not an SCvx solve
  endpoint.
- **Interactive 3D descent viewport** - Three.js lunar DEM, hazard cylinders and
  cones, vehicle attitude from the dual-quaternion stream, thrust vector and
  plume, RCS puffs and slosh displacement, with a `t = 0 … t_f` scrubber,
  play/pause and 1x / 5x playback.
- **Real data feeds with offline fallbacks** - CelesTrak GP TLE groups
  (`stations`, `gps-ops`, `starlink`, `oneweb`, `active`) load into the mission
  shell; a deterministic cached snapshot is used when the live feed is
  unreachable. LOLA lunar site presets cover Shackleton Crater Rim, Mare
  Tranquillitatis, Aristarchus Plateau and Malapert Massif with SPICE DE440
  `GM/R²` gravity.
- **100-run adversarial Monte Carlo** (`tests/descentMonteCarlo.test.ts`) -
  initial position ±150 m, velocity ±15 m/s, mass ±5 %, thrust/Isp ±5 %, slosh
  frequency/damping ±10-20 % and multi-hazard placement. The suite requires
  ≥ 98 % success (`miss < 0.25 m`, tilt inside the envelope, clearance > 0) with
  zero non-finite runs.

### Root cause of the in-app vs Node divergence

It was not last-bit floating-point noise. Four compounding defects:

1. `solvePoweredDescent6Dof` defaulted to 8 integration substeps, 6 SCvx
   iterations and a 400 m initial trust region. Those defaults land at
   **6.7 m** terminal miss; 8 substeps alone diverge to kilometres because the
   attitude RK4 step is under-resolved. The panel happened to override the
   substeps to 48, so the same code produced a different answer depending on
   which preset was used.
2. The terminal aim correction was capped at three re-solves with no hard
   acceptance gate, and the UI badge treated **25 m as success**.
3. The gimbal cone was applied to the realized thrust, so when the attitude
   loop lagged, the vehicle silently lost thrust authority instead of the
   solver seeing the attitude error.
4. The seed held a body-frame thrust command for a whole 24 s node. As the
   vehicle rotated, the realized thrust rotated with it, so the seed itself
   started 17-29 km off the pad and SCvx wasted its trust region recovering.
   The seed now integrates through the same substep-level inertial thrust
   realization as the guidance rollout.

The fix raises the solver defaults (48 substeps, 10 SCvx iterations, 500 m
trust region), adds a damped terminal aim line search, a finite-difference
terminal shooting polish, feasible control projection inside the inner solve,
and a single strict `< 5 cm` gate shared by the solver, tests and UI.

### Solver evidence

| Check | Result |
| --- | --- |
| TypeScript presets (`descentPresets.test.ts`) | 8/8 presets below 5 cm, clearance > 0 |
| 100-run Monte Carlo | 100 % success, 0 failures, max miss 0.001 m |
| Rust/Wasm seed parity | terminal state < 1 cm; end-to-end 6-DOF gate passes |
| Browser (Playwright, Rust WASM engine) | `POS 0.01 cm`, gate passed |

### Playwright visual audit

Audited with the Playwright MCP at **1440×900** and **390×844**: the Cislunar
`LANDING / SEP` sheet, the 6-DOF card, the 3D viewport timeline, the solver
switcher (TS → Rust Wasm), all four lunar site presets and the CelesTrak feed.
The mobile sheet has no horizontal overflow (389 px client / 389 px scroll) and
the HUD reflows to two columns. Screenshots are kept under `.playwright-mcp/`
(`landing-1440.png`, `landing-6dof-1440-v3.png`, `landing-mobile-390.png`,
`constellation-celestrak-1440.png`).

### Figma design system

The file **AetherLab · Mission Control & 6-DOF GNC UI System** was created at
<https://www.figma.com/design/VIp4pz1lHICaAaO04UiZ8Z>. The Figma MCP account is
on the Starter plan and hit its MCP tool-call limit immediately after file
creation, so the token/component/layout pages could not be populated and no
named version ID was produced in this session. The file is intentionally left
empty rather than misrepresented as complete. UI updates are documented in
[`docs/ui/multi-planet-and-conjunction.md`](docs/ui/multi-planet-and-conjunction.md).

## Level 7 · Multi-Planet Descent, Edge Solver & Conjunction Workbench

- **Mars EDL** - Martian gravity (3.721 m/s²), exponential CO₂ atmosphere,
  `½ ρ v² C_d A` drag, aerodynamic pitching moment and grid-fin/retropropulsion
  authority. Jezero Crater Delta and Olympus Mensa presets.
- **Earth VTVL** - 9.80665 m/s² gravity, sea-level density with an 8.5 km scale
  height, wind gusts, high-authority grid fins and hoverslam terminal guidance
  onto an ASDS drone ship or a coastal pad.
- **Edge API engine** - `POST /api/descent/solve` runs the full 6-DOF SCvx
  solver in a Vercel Node function with strict input bounds. The `EDGE API`
  switcher benchmarks network + compute latency, SCvx iterations, terminal miss
  and fuel against the in-browser engines. The Python/Go descent modules remain
  parity kernels rather than a divergent second solver.
- **Conjunction screening** - Kepler + J2 propagation of the live CelesTrak
  snapshot (or the Walker shell), two-stage range gating, golden-section TCA,
  miss distance, relative velocity and a 2D-Gaussian collision probability.
- **Avoidance burn planner** - select a conjunction, choose Δv and an in-track,
  radial or cross-track impulse, and immediately see the new osculating orbit,
  the raised miss distance and the Tsiolkovsky propellant cost.
- **Multi-planet dispersion** - `tests/descentMultiPlanetMonteCarlo.test.ts`
  runs 150 dispersed cases across all three bodies (state, mass, thrust/Isp,
  slosh and hazard perturbations) and requires ≥ 98 % success.

### Multi-planet evidence

| Check | Result |
| --- | --- |
| All planetary sites (8) | pinpoint gate passed: Moon 0.00 cm, Mars 0.40/0.49 cm, Earth 2.65/1.59 cm |
| 150-run multi-planet Monte Carlo | **100 % success**, 0 failures, max miss 0.134 m |
| 100-run lunar Monte Carlo | **100 % success**, 0 failures |
| Edge endpoint (`tests/edgeDescentApi.test.ts`) | 200 on POST, 405 on GET, clamps out-of-range input |

## Level 8 · SGP4, B-Plane Pc, Multi-Burn CAM & CCSDS Telemetry

- **SGP4/SDP4 conjunction propagation** - TLE and OMM objects are propagated with
  Vallado SGP4/SDP4 (`satellite.js`), including near-Earth `B*` drag decay and
  deep-space lunar-solar/resonance terms. Element-only objects keep the
  Kepler + J2 fallback. TLE ingestion validates line length, checksums, catalog
  match, epoch plausibility and mean motion; OMM JSON is accepted through the
  same kernel.
- **B-plane encounter geometry** - the miss vector and combined anisotropic
  covariance are projected onto the `ξ/ζ` plane perpendicular to the relative
  velocity. The collision probability is integrated over the hard-body disk and
  plotted as a B-plane diagram (miss vector, 1σ/3σ ellipse, HBR circle).
- **Multi-burn targeting** - multi-revolution Lambert rendezvous options
  (`N = 0..3`, short/long-way branches) ranked by total Δv, plus a minimum-Δv
  CAM scan over RTN directions and 0.5-3 orbit lead times.
- **CCSDS telemetry** - OEM v2.0 KVN export (metadata, covariance block) and
  CDM export from the conjunction workbench, with a strict parser and round-trip
  validator.

### SGP4 and Pc evidence

| Check | Result |
| --- | --- |
| SGP4 parity vs python-sgp4 (Vallado lineage) | max residual **4.6e-13 km** (ISS), **7.3e-12 km** (GPS SDP4), **7.3e-12 km** (Molniya) |
| 4-runtime SGP4/SDP4 parity (`shared/sgp4-vectors.json`) | TypeScript, Python, Go and Rust kernels each within **1e-6 km / 1e-9 km/s** across LEO, SSO, Molniya, GEO and GPS at 0/360/1440/4320 min |
| B-plane Pc vs 300k-sample Monte Carlo | inside the 3σ binomial band |
| OEM round trip | position and velocity error below 1e-9 km |
| 250-run harsh dispersion (3σ state, ±15 % mass, ±20 % density, 25 m/s crosswind) | **100 %** gate pass (Moon 100 %, Mars 100 %, Earth 100 %), max miss 0.074 m, 174 s - exceeds the 99.2 % flight-readiness target |

The atmospheric shooter now treats the final time as a decision variable
(bounded 0.65-1.45x the nominal horizon), seeds the polynomial warm start with
the analytic scale-height drag feedforward, and retries once from a lofted
braking profile when the primary start misses the landing gate. The vacuum
polish uses the same free-final-time lever, and a horizon retry covers cases
where braking is tilt-limited. Together these raised the 250-run rate from
95.2 % to 100 %.

Cross-language SGP4 parity now covers all four runtimes: `src/sim/sgp4.ts`
(TypeScript), `api/py/sgp4_kernel.py` (Python), `internal/sgp4` (Go) and
`rust-orbital/src/sgp4.rs` (Rust) are independent ports of the Vallado
SGP4/SDP4 formulation, each asserted against `shared/sgp4-vectors.json`
(LEO, SSO, Molniya, GEO and GPS at 0, 360, 1440 and 4320 minutes) within
1e-6 km position and 1e-9 km/s velocity. The conjunction workbench keeps
`satellite.js` for OMM JSON ingestion.

### Level 8 production audit (Playwright MCP)

- **1440×900, live**: SGP4 conjunction screening on the live CelesTrak feed
  (ISS/Progress/CSS pairs), B-plane encounter diagram, multi-revolution Lambert
  rendezvous (`N0R · 47 m/s · 60 min`), and a real `EXPORT OEM` download
  captured from the page (`CCSDS_OEM_VERS = 2.0`, EME2000, UTC).
- **390×844, live**: Earth VTVL landing sheet with the `0.15 m / 0.5 m/s` gate;
  `sheetScrollWidth = 389` against `clientWidth = 389` (zero horizontal
  overflow) and **zero console/WebGL errors**.
- The 3D covariance-ellipsoid / RTN-triad / trajectory-ghosting viewport
  upgrades were not completed in that sprint; the RTN viewport now ships in
  Level 9.

## Level 9 · RTN Conjunction Workbench, HIL Replay & Unified Solver API

- **RTN encounter engine** (`src/sim/rtnConjunction.ts`) - instantaneous
  Radial-Transverse-Normal frame with the transport-theorem relative velocity
  (`dv_RTN = Q(dv_ECI - ω × dr_ECI)`), Brent TCA root finding on SGP4/SDP4 arcs,
  3D B-plane covariance projection and Gauss-Legendre collision probability,
  and a minimum-Δv Clohessy-Wiltshire avoidance burn. Parity ports in Rust
  (`rust-orbital/src/rtn_conjunction.rs`), Python
  (`api/py/rtn_conjunction.py`) and Go (`internal/rtnconjunction`) are all
  checked against `shared/rtn-conjunction-vectors.json`.
- **3D RTN encounter viewport** (`src/components/Rtn3DView.tsx`) - primary asset
  at the RTN origin with velocity/nadir axes, secondary relative-trajectory
  ribbon, 1σ/3σ covariance ellipses and B-plane encounter disk at TCA,
  hard-body keep-out sphere and a post-avoidance ghost miss marker, with live
  Pc / miss / relative-speed readouts.
- **Closed-loop HIL replay** (`Descent3DView`) - live telemetry strip
  (altitude, vertical and horizontal velocity, thrust vs drag force, tilt
  against the safety wall, mass, terminal miss, hazard clearance), the tilt
  cone envelope, 1×-50× playback, and a 3σ harsh-dispersion replay toggle that
  re-solves the perturbed descent live.
- **Unified solver endpoint** (`POST /api/solve`) - `kind: "conjunction"`
  screens TLE pairs through the RTN engine, `kind: "descent"` delegates to the
  6-DOF solver; both return `X-Solver-Runtime` and `X-Solve-Ms` headers with
  structured 400 diagnostics for malformed input.

| Check | Result |
| --- | --- |
| RTN parity across TS / Rust / Python / Go (`shared/rtn-conjunction-vectors.json`) | RTN ≤ 1e-7 km, TCA ≤ 1e-4 s, Pc ≤ 1e-6 relative, CAM Δv ≤ 1e-7 km/s |
| 6-DOF 250-run harsh dispersion | **100 %** gate pass (Moon/Mars/Earth 100 %), max miss 0.074 m |
| Visual audit 1440×900 / 390×844 | 0 px overflow, 0 page errors |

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
npx oxlint                             # TS/React lint
npm run check:graph                    # zero circular deps + layering gate
npx vitest run                         # TS: sim, parity, presets, 100-run descent Monte Carlo
go vet ./...; go test ./...             # Go edge router
python -m pytest tests/python -q       # Python optimizer
cd rust-orbital; cargo test            # Rust kernel
cd rust-orbital; cargo build --target wasm32-unknown-unknown --release
npm run build                          # production bundle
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

`POST /api/optimal-control` (Go) - `{ x1, x2, dt }` -> bang-bang trajectory, switching curve,
controls, final time.

`POST /api/monte-carlo` (Go) - dispersed state propagation (500 samples) -> mean,
3-sigma ellipse axes/angle, containment fraction, elapsed microseconds.

`POST /api/py/kalman_orbit` (Python) - 6-state EKF over range/Doppler measurements ->
estimate, covariance trace history, position sigma.

`POST /api/py/gnc_copilot` (Python) - propellant/thermal/link/power margins -> GO/CAUTION/
NO-GO verdict and corrective Flight Computer DSL burn patches.

`POST /api/descent/solve` (Node) - `{ body: "moon" | "mars" | "earth", site?, nodes?, horizonS?, scpIterations?, admmIterations?, terminalToleranceM? }`
-> full 6-DOF SCvx solution metrics: `{ solveTimeMs, scpIterations, terminalMissCm, terminalVelocityMS, propellantKg, maxTiltDeg, maxGimbalDeg, minHazardClearanceM, pinpointGatePassed, terminalNode }`.
Inputs are clamped to safe bounds (`nodes` 4-20, `horizonS` 30-600, `admmIterations` 50-1200,
`terminalToleranceM` 0.001-10). The Landing/SEP UI falls back to the local solver if the
endpoint is unreachable.

All are optional: the client falls back to the TypeScript implementation on timeout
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
