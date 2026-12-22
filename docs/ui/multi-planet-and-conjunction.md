# UI Update · Multi-Planet Descent, Edge API & Conjunction Workbench

This document records the interface changes that could not be mirrored into
Figma because the Starter-plan Figma MCP tool limit was exhausted. The Figma
file remains at <https://www.figma.com/design/VIp4pz1lHICaAaO04UiZ8Z>.

## Landing / SEP card (`LandingSepPanel`)

- **Body selector** - `MOON`, `MARS EDL`, `EARTH VTVL`. Each body exposes its
  own site chips (four LOLA lunar sites, two Mars sites, two Earth VTVL pads).
- **Per-site gate** - the HUD prints the active terminal gate
  (`GATE 0.05 m / 0.05 m/s` for the Moon, `0.15 m / 0.25 m/s` for Mars,
  `0.15 m / 0.50 m/s` for Earth VTVL). The POS/VEL badges and the alert use the
  same values, so a site can never be green under a laxer local threshold.
- **Solver switcher** - `TS`, `RUST WASM` (vacuum LCvx seed only) and
  `EDGE API` (serverless `POST /api/descent/solve`).
- **Solver HUD** - engine, solve time, SCvx iterations, terminal miss in cm and
  fuel in kg. An `EDGE` HUD appears for the API engine with network + compute
  latency, server SCvx iterations, server miss and server fuel.
- **3D descent viewport** - Three.js lunar DEM, hazard volumes, vehicle pose,
  thrust vector and plume, RCS puffs, slosh displacement, timeline scrubber,
  play/pause and 1x/5x speed.

## Constellation Designer · Conjunction tab

- **Screening** - two-stage Kepler + J2 propagation over 90 minutes with a
  golden-section TCA refinement. The table lists pair, TCA, miss distance,
  relative velocity and 2D-Gaussian collision probability.
- **Avoidance Burn Planner** - select an event, choose Δv and an in-track,
  radial or cross-track impulse, then apply. The panel reports the before/after
  miss distance and the Tsiolkovsky propellant cost.
- **Data source** - uses the live CelesTrak TLE snapshot when loaded, otherwise
  the current Walker-Delta shell.

## Layout rules

- Desktop (1440x900): the landing sheet is a right-hand director sheet; the
  solver HUD is a five-column grid and the conjunction table sits inside the
  Swarm sheet.
- Mobile (390x844): the HUD collapses to two columns, the 3D canvas shrinks to
  240 px and the sheet body never scrolls horizontally.
- All telemetry values use the existing mono type scale; no new colours were
  introduced beyond the cyan/amber/red status palette.

## Verification

Playwright MCP screenshots are written under `.playwright-mcp/` (gitignored):
`multi-planet-1440.png`, `conjunction-1440.png`, `edge-api-1440.png` and
`multi-planet-mobile-390.png`.
