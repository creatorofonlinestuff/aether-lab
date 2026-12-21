# AetherLab Modular Blueprints

Deep-reference documentation for the AetherLab astrodynamics, GNC, telemetry and
mission-control subsystems. `AGENTS.md` is the short index; this directory is the
engineering reference: contracts, governing equations, reference code and the
numerical invariants that gate every commit.

The project has four executable languages: **TypeScript** (Vite/React UI and the
always-available simulation path), **Rust** (Wasm physics kernel), **Go** (edge
router, telemetry codec, dispersion parity) and **Python** (Vercel validation
functions and Monte Carlo checks).

## Blueprint index

| # | Blueprint | Runtime modules | Languages | Status |
| --- | --- | --- | --- | --- |
| 01 | [CR3BP STM & NRHO manifolds](./01-cr3bp-stm-and-nrho-manifolds.md) | `src/sim/cr3bp.ts`, `src/sim/dop853.ts`, `src/sim/linalg.ts`, `src/sim/cislunar.ts`; `rust-orbital/src/lib.rs` | TS, Rust | Shipped |
| 02 | [MEKF/UKF anomaly navigation](./02-mekf-ukf-anomaly-navigation.md) | `src/sim/navigationFilter.ts`; `api/py/nav_filters.py` | TS, Python | Shipped |
| 03 | [Formation GNC, Lambert & SEP](./03-formation-gnc-lambert-and-sep.md) | `src/sim/formationGnc.ts`, `src/sim/multiRevLambert.ts`, `src/sim/lowThrustSep.ts`; `rust-orbital/src/lib.rs`; `api/py/formation_gnc.py` | TS, Rust, Python | Shipped (SEP parity is TS-only) |
| 04 | [Convex lunar landing guidance](./04-convex-lunar-landing-guidance.md) | `src/sim/monteCarloDispersion.ts` + `internal/dispersion` shipped; LCvx reference is a blueprint | TS, Rust, Python, Go | Dispersion shipped · LCvx target |
| 05 | [Elias-Fano ephemeris & ISL graph](./05-elias-fano-ephemeris-and-isl-graph.md) | `src/lib/telemetry/ephemerisCodec.ts`, `pcg64.ts`, `flightRecorder.ts`, `src/sim/csrConstellation.ts`; `internal/telemetry` | TS, Go | Codec/CSR/recorder shipped · GDOP/link budget target |
| 06 | [Mission Control UI & mobile rail](./06-mission-control-ui-and-mobile-rail.md) | `src/components/CislunarPanel.tsx`, `MissionSheets.tsx`, `FlightDirectorConsole.tsx`, `src/styles.css`, `src/render/AetherScene.ts` | TS/React | Cislunar Lab + 34 px rail shipped · LANDING/SEP tab target |

**Status discipline:** a blueprint marked *target* specifies a module that is not
yet in the runtime tree. Its code listings are complete reference
implementations and its section 5 lists the invariants the implementation must
satisfy; they are not claims that a test suite already passes. Blueprints marked
*shipped* cite code and bounds that exist in this repository today.

## Layering rule (zero circular dependencies)

Dependencies may only point **downward** through this stack:

```
  UI / React panels          src/components, src/App.tsx
        │
  Orchestrators              src/sim/world.ts, cislunar.ts, cislunarTransfer.ts
        │
  Solvers                    cr3bp.ts, formationGnc.ts, multiRevLambert.ts,
                             lowThrustSep.ts, navigationFilter.ts, primerVector.ts
        │
  Primitives                 dop853.ts, integrators.ts, linalg.ts, orbit.ts,
                             kepler.ts, vec.ts, constants.ts
        │
  Leaves                     no local imports
```

Additional rules:

- `src/sim/**` never imports from `src/components/**` or `src/state/**`.
- `src/lib/telemetry/**` imports only external packages (for example
  `@noble/hashes`), never `src/sim/**`.
- A solver that only needs numerics imports `dop853.ts` / `linalg.ts` directly,
  not the `cr3bp.ts` hub. `cr3bp.ts` re-exports the legacy surface so existing
  callers and tests keep working.
- Every new edge must be checked by `npm run check:graph` (see section 5 of the
  UI blueprint for the cycle detector).

## Cross-language parity rules (`1e-9`)

Parity is a contract, not a vibe. The same rule set applies in every blueprint:

| Rule | Applies to | Criterion |
| --- | --- | --- |
| **P1 · exact** | RNG streams, CSR offsets/targets, Elias-Fano bytes, Merkle hashes, integer counts | Bit-for-bit equality. No tolerance. |
| **P2 · float** | Real-valued outputs (states, Δv, STM entries, NEES, GDOP, Eb/N0) | `abs(a - b) <= 1e-9 * max(1, abs(a), abs(b))` per component, or L2 error `<= 1e-9 * max(1, norm(a))` for a vector. |
| **P3 · angles** | Transfer angles, anomalies, attitude | Wrap to `[-pi, pi)` before applying P2. |
| **P4 · ordering** | Sets, graph neighbours, support vectors | Canonicalise (sort by index/lexicographic key) before comparing. |
| **P5 · no tolerance inflation** | Every parity test | A tolerance may only be relaxed with a comment naming the physical cause and the measured error. |

`1e-9` is deliberately tighter than the error floor of the integrators. When a
quantity cannot meet it (chaotic manifold divergence, multi-rev Lambert near a
turning point), the blueprint must state the separate bound and why.

## Verification commands

Run the complete gate before committing:

```powershell
npx tsc -b
npx oxlint
npx vitest run --reporter=dot
cd rust-orbital; cargo test -q; cd ..
go vet ./...; go test ./...
python -m pytest tests/python -q
npm run build
```

Reference counts at this milestone: 326 Vitest tests, 28 Cargo tests and 36
pytest tests. Counts are a floor, never a target to game: add tests for new
behaviour instead of deleting failing ones.
