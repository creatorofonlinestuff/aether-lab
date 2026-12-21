# 06 · Mission Control UI & Mobile Rail

> **Status: shipped.** TypeScript/React: `src/components/CislunarPanel.tsx`,
> `src/components/LandingSepPanel.tsx`, `src/components/MissionSheets.tsx`,
> `src/components/FlightDirectorConsole.tsx`, `src/components/SceneView.tsx`,
> `src/render/AetherScene.ts`, `src/styles.css`.
> Visual audits: `docs/visual-audit/`.

## 1. Purpose & Aerospace Problem Solved

Mission control is a dense, glanceable cockpit: operators switch between
orbit design, GNC, formation flying, transfers and telemetry without losing
the 3D situation display. On a 390×844 phone the same console must remain
usable with one hand, which forces a compact icon rail rather than a sidebar.

The UI problem is therefore twofold:

1. **Information architecture:** every analysis panel is a tab inside a
   Director sheet, and every sheet is reachable from a hotkey (`O`, `D`, `G`,
   `P`, `S`, `C`, `X`, `V`) and from the mobile rail.
2. **Rendering invariants:** the Three.js viewport must resize with its
   container, cap pixel ratio at 2, run exactly one animation frame loop, and
   dispose every geometry/material/observer on unmount. A leak here degrades a
   long mission-control session.

The `LANDING / SEP` tab adds the powered-descent, SEP-vs-Lambert comparator
and relay link-budget cards described in blueprints 04 and 05.

## 2. Architecture & Data Flow Diagram

```
  App.tsx
    ├─ TopBar
    ├─ LeftRail (presets, constellation, ground segment)
    ├─ SceneView ──▶ AetherScene (WebGL, ResizeObserver, single RAF)
    │                  └─ MissionWorld.tick(dt)
    ├─ RightRail
    ├─ FlightDirectorConsole  (hotkeys O D G P S C X V)
    │     └─ DirectorSheetId
    └─ MissionSheets
          ├─ Orbit & Burn Planner (Tabs: VEHICLE / PLAN / BURN)
          ├─ 6-DOF Docking
          ├─ GNC & Kalman Lab (Tabs: MODELS / ENTRY / FAULTS / CO-PILOT / AUDIO)
          ├─ Porkchop
          ├─ Swarm Designer
          ├─ Cislunar Station-Keeping ◀── CislunarPanel
          │      Tabs: ORBIT │ GNC │ FORMATION │ TRANSFER │ TELEMETRY
          │            + LANDING / SEP
          ├─ Flight Director Drills
          └─ TLE & Vault

  Mobile (<= 760 px):
    fd-console becomes a bottom pill
      .fd-entry { width: 34px; height: 32px }
      labels + hotkey badges hidden
      groups laid out in a row
```

## 3. Public Contracts, Governing Equations & `1e-9` Parity Rules

### 3.1 Contracts

```ts
export type DirectorSheetId =
  | 'orbit' | 'docking' | 'gnc' | 'porkchop'
  | 'vault' | 'swarm' | 'cislunar' | 'drills';

interface CislunarPanelProps {
  onInsertPatch?: (command: string) => void;
}

interface DirectorSheetProps {
  id: DirectorSheetId;
  active: DirectorSheetId | null;
  onOpenChange: (id: DirectorSheetId | null) => void;
  title: string;
  subtitle: string;
  badge: string;
  width?: 'md' | 'wide';
  children: ReactNode;
}
```

Every panel is a pure function of props plus local UI state; none may import
from `src/sim/world.ts` beyond the `Snapshot` type, and none may mutate the
world except through the callbacks passed down.

### 3.2 Layout equations

For the mobile rail at viewport width `W`:

\[
\text{rail width} \le W - 16\ \text{px},\qquad
\text{entry width} = 34\ \text{px},\qquad
\text{entry height} = 32\ \text{px}.
\]

No horizontal overflow means

\[
\text{scrollWidth} = \text{clientWidth}.
\]

The WebGL drawing buffer is

\[
\text{buffer} = \left(\text{css size}\right)\times \min(\text{devicePixelRatio}, 2),
\]

so a 3× phone does not quadruple fragment cost. The viewport clamps to at
least `320×240` CSS pixels to keep the camera aspect finite.

### 3.3 UI parity rules

Unlike numerical modules, the UI is not compared at `1e-9`. The equivalent
contract is structural and visual:

| Rule | Check |
| --- | --- |
| **U1 · no overflow** | `document.documentElement.scrollWidth === clientWidth` at `390×844` and `1440×900`. |
| **U2 · rail geometry** | Each `.fd-entry` bounding box is exactly `34×32` CSS px at `390×844`; label and hotkey are `display:none`. |
| **U3 · clean console** | Zero `console.error`, page errors, or failed requests during the scripted audit. |
| **U4 · render budget** | Pixel ratio `<= 2`; exactly one `requestAnimationFrame` loop; no WebGL context-loss warnings. |
| **U5 · deterministic text** | Fixed `toFixed` precision for every numeric readout; no locale-dependent formatting in snapshots. |
| **U6 · accessibility** | Tabs and rail buttons are keyboard reachable with `aria-pressed` / `aria-expanded` state. |

## 4. Core Reference Implementation Code

### 4.1 Cislunar Lab tab host (TypeScript/React)

```tsx
// src/components/CislunarPanel.tsx
<Tabs defaultValue="orbit">
  <TabsList>
    <TabsTrigger value="orbit">ORBIT</TabsTrigger>
    <TabsTrigger value="gnc">GNC</TabsTrigger>
    <TabsTrigger value="formation">FORMATION</TabsTrigger>
    <TabsTrigger value="transfer">TRANSFER</TabsTrigger>
    <TabsTrigger value="telemetry">TELEMETRY</TabsTrigger>
  </TabsList>
  <TabsContent value="orbit">{/* preset cards, stats, OrbitPlot, manifold toggle */}</TabsContent>
  <TabsContent value="gnc">
    <NrhoGncPanel system={preset.system} preset={preset} orbit={orbit} />
  </TabsContent>
  <TabsContent value="formation">
    <FormationGncPanel />
  </TabsContent>
  <TabsContent value="transfer">
    <TransferPlannerPanel system={preset.system} orbit={orbit} />
  </TabsContent>
  <TabsContent value="telemetry">
    <TelemetryLinkPanel system={preset.system} orbit={orbit} />
  </TabsContent>
</Tabs>
```

### 4.2 Director sheet wrapper

```tsx
// src/components/MissionSheets.tsx
function DirectorSheet({ id, active, onOpenChange, title, subtitle, badge, width = 'md', children }: {...}) {
  return (
    <Sheet open={active === id} onOpenChange={(open) => onOpenChange(open ? id : null)}>
      <SheetContent side="right" width={width} className="director-sheet">
        <SheetHeader>
          <div className="director-sheet-heading">
            <SheetTitle>{title}</SheetTitle>
            <SheetDescription>{subtitle}</SheetDescription>
          </div>
          <Badge variant="cyan">{badge}</Badge>
        </SheetHeader>
        <SheetBody>{children}</SheetBody>
      </SheetContent>
    </Sheet>
  );
}
```

### 4.3 Manifold plot projector with NaN guard

```tsx
// src/components/CislunarPanel.tsx
function projectorOf(orbit: HaloOrbit, tubes: ManifoldTube[]): Projector {
  const points = [...orbit.points, ...tubes.flatMap((tube) => tube.polylines.flat())];
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  for (const point of points) {
    minX = Math.min(minX, point[0]); maxX = Math.max(maxX, point[0]);
    const y = -point[2];
    minY = Math.min(minY, y); maxY = Math.max(maxY, y);
  }
  if (!Number.isFinite(minX)) return (point) => [PLOT_W / 2, PLOT_H / 2 + point[2]];
  const spanX = Math.max(maxX - minX, 1e-9);
  const spanY = Math.max(maxY - minY, 1e-9);
  const padX = spanX * 0.07;
  const padY = spanY * 0.07;
  return (point) => [
    ((point[0] - minX + padX) / (spanX + 2 * padX)) * PLOT_W,
    ((-point[2] - minY + padY) / (spanY + 2 * padY)) * PLOT_H,
  ];
}
```

The `1e-9` span floor is the only numerical tolerance in the UI: it prevents a
degenerate (single-point) manifold from producing `NaN` SVG coordinates.

### 4.4 Mobile icon rail (CSS)

```css
/* src/styles.css */
@media (max-width: 760px) {
  .fd-console,
  .fd-console.is-collapsed {
    left: 50%;
    bottom: 20px;
    top: auto;
    transform: translateX(-50%);
    width: auto;
    max-width: calc(100% - 16px);
    flex-direction: row;
    align-items: center;
    gap: 2px;
    padding: 4px 5px;
    border-radius: 99px;
    overflow: visible;
  }
  .fd-console-head { display: none; }
  .fd-console-groups { flex-direction: row; gap: 2px; overflow: visible; }
  .fd-group { flex-direction: row; padding: 0; border: 0; }
  .fd-group-label { display: none; }
  .fd-group-entries { flex-direction: row; gap: 2px; }
  .fd-entry {
    width: 34px;
    min-height: 32px;
    height: 32px;
    padding: 3px;
    justify-content: center;
  }
  .fd-entry-label,
  .fd-entry-key { display: none; }
  .fd-console-foot {
    flex-direction: row;
    border-top: 0;
    border-left: 1px solid var(--line);
    padding: 0 0 0 3px;
  }
  .fd-console-foot .fd-entry { flex: 0 0 auto; width: 34px; }
  .fd-console-collapse,
  .fd-console-info { display: none; }
  .fd-console .ui-badge { display: none; }
}
```

The rail entry itself keeps its icon-only accessible name:

```tsx
// src/components/FlightDirectorConsole.tsx
<button
  className={`fd-entry ${active === entry.id ? 'is-active' : ''}`}
  onClick={() => onOpen(entry.id)}
  aria-pressed={active === entry.id}
>
  <Icon size={13} strokeWidth={1.7} />
  {!collapsed && <span className="fd-entry-label">{entry.label}</span>}
  {!collapsed && <kbd className="fd-entry-key">{entry.hotkey}</kbd>}
</button>
```

### 4.5 WebGL lifecycle invariants

```ts
// src/render/AetherScene.ts
constructor(container: HTMLElement, world: MissionWorld) {
  const width = Math.max(container.clientWidth, 320);
  const height = Math.max(container.clientHeight, 240);
  this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
  this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  this.renderer.setSize(width, height);
  this.resizeObserver = new ResizeObserver(() => this.resize());
  this.resizeObserver.observe(container);
  this.raf = requestAnimationFrame(this.frame);
}

private resize(): void {
  const width = Math.max(this.container.clientWidth, 320);
  const height = Math.max(this.container.clientHeight, 240);
  this.renderer.setSize(width, height);
  this.camera.aspect = width / height;
  this.camera.updateProjectionMatrix();
}

private frame = (now: number): void => {
  if (this.disposed) return;
  const dt = Math.min((now - this.lastFrame) / 1000, 0.1);
  this.lastFrame = now;
  this.world.tick(dt);
  this.syncPreset();
  this.update(now);
  this.renderer.render(this.scene, this.camera);
  this.raf = requestAnimationFrame(this.frame);
};

dispose(): void {
  this.disposed = true;
  cancelAnimationFrame(this.raf);
  this.resizeObserver.disconnect();
  this.controls.dispose();
  this.scene.traverse((obj) => {
    const mesh = obj as THREE.Mesh;
    if (mesh.geometry) mesh.geometry.dispose();
    const material = mesh.material as THREE.Material | THREE.Material[] | undefined;
    if (Array.isArray(material)) material.forEach((m) => m.dispose());
    else material?.dispose();
  });
  this.renderer.dispose();
  this.overlay.remove();
  this.renderer.domElement.remove();
}
```

`SceneView` owns exactly one `AetherScene` per `world` instance and returns
`() => scene.dispose()` from its effect. React 19 StrictMode mounts effects
twice in development, so disposal must be idempotent: the `disposed` flag and
`cancelAnimationFrame` guarantee no zombie loop.

### 4.6 `LANDING / SEP` tab reference

```tsx
// src/components/LandingSepPanel.tsx (shipped shape; the runtime file is authoritative)
import { Alert, AlertDescription, AlertTitle } from './ui/alert';
import { Badge } from './ui/badge';
import { Card, CardContent, CardDescription, CardHeader, CardTitle } from './ui/card';
import { Progress } from './ui/progress';
import { Slider } from './ui/slider';
import { Tooltip, TooltipContent, TooltipTrigger } from './ui/tooltip';
import { solveLunarLanding, type LunarLandingConfig } from '../sim/lunarLandingGnc';
import { linkBudget, relayDop, type RelaySite } from '../lib/telemetry/lunarNavLink';

const PAD: [number, number, number] = [0, 0, 0];
const RELAYS: RelaySite[] = [
  { id: 'NRHO-1', positionKm: [900, 1200, 3800] },
  { id: 'NRHO-2', positionKm: [-1500, 900, 3200] },
  { id: 'FROZEN-1', positionKm: [300, -2200, 2800] },
  { id: 'FROZEN-2', positionKm: [-800, -1600, 2400] },
];

export function LandingSepPanel({ config }: { config: LunarLandingConfig }) {
  const landing = solveLunarLanding(config);
  const dop = relayDop(PAD, RELAYS, 5);
  const link = linkBudget({
    transmitPowerDbW: 10,
    transmitGainDb: 38,
    receiveGainDb: 32,
    frequencyGHz: 26.5,
    rangeKm: 400_000,
    systemLossDb: 3,
    noiseFigureDb: 2.5,
    bandwidthHz: 2e6,
    dataRateBps: 64e3,
    requiredEbN0Db: 4.5,
    ldpcCodingGainDb: 6.2,
    implementationMarginDb: 1.5,
  });
  return (
    <div className="landing-sep-grid">
      <Card>
        <CardHeader>
          <CardTitle>Powered Descent</CardTitle>
          <CardDescription>ADMM + SOC projection · {landing.nodes.length} nodes · T/W feasible</CardDescription>
        </CardHeader>
        <CardContent>
          <svg viewBox="0 0 320 140" role="img" aria-label="Altitude versus range with glideslope">
            {landing.nodes.map((node, index) => (
              <circle key={index} cx={160 + node.positionM[0] / 60} cy={130 - node.positionM[2] / 20} r={1.6} />
            ))}
          </svg>
          <Progress value={(landing.propellantKg / (config.initialState.massKg - config.dryMassKg)) * 100} />
          <Badge variant={landing.converged ? 'ok' : 'danger'}>
            TERMINAL {landing.terminalPositionErrorM.toFixed(2)} m · {landing.terminalVelocityMS.toFixed(3)} m/s
          </Badge>
        </CardContent>
      </Card>

      <Card>
        <CardHeader>
          <CardTitle>Relay Link Budget</CardTitle>
          <CardDescription>Ka-band · Shackleton site · {dop.visible} relays visible</CardDescription>
        </CardHeader>
        <CardContent>
          <div className="stat-grid">
            <div className="stat-cell"><span className="stat-value">{Number.isFinite(dop.pdop) ? dop.pdop.toFixed(2) : '--'}</span><span className="stat-label">PDOP</span></div>
            <div className="stat-cell"><span className="stat-value">{Number.isFinite(dop.gdop) ? dop.gdop.toFixed(2) : '--'}</span><span className="stat-label">GDOP</span></div>
            <div className="stat-cell"><span className="stat-value">{link.ebN0Db.toFixed(1)}</span><span className="stat-label">Eb/N0 dB</span></div>
            <div className="stat-cell"><span className="stat-value">{Math.max(0, link.maxDataRateKbps).toFixed(1)}</span><span className="stat-label">KBPS</span></div>
          </div>
          <Alert variant={link.closes ? 'default' : 'destructive'}>
            <AlertTitle>{link.closes ? 'LINK CLOSES' : 'LINK MARGIN NEGATIVE'}</AlertTitle>
            <AlertDescription>{link.linkMarginDb.toFixed(1)} dB margin · max rate {link.maxDataRateKbps.toFixed(1)} kbps</AlertDescription>
          </Alert>
        </CardContent>
      </Card>

      <Card>
        <CardHeader>
          <CardTitle>SEP vs Multi-Rev Lambert</CardTitle>
          <CardDescription>Δv / time-of-flight comparator</CardDescription>
        </CardHeader>
        <CardContent>
          <Tooltip>
            <TooltipTrigger asChild>
              <div><Badge variant="outline">SEP</Badge><span>low-thrust spiral</span></div>
            </TooltipTrigger>
            <TooltipContent>Continuous thrust: higher Δv, longer TOF, lower propellant fraction.</TooltipContent>
          </Tooltip>
          <Slider defaultValue={[62]} max={100} step={1} aria-label="SEP duration fraction" />
        </CardContent>
      </Card>
    </div>
  );
}
```

The tab is mounted from `CislunarPanel` exactly like the existing five:

```tsx
<TabsTrigger value="landing">LANDING / SEP</TabsTrigger>
<TabsContent value="landing"><LandingSepPanel config={LANDING_CONFIG} /></TabsContent>
```

## 5. Failure Modes, Numerical Bounds & Test Invariants

| Failure mode | Mechanism | Guard / bound | Audit invariant |
| --- | --- | --- | --- |
| Horizontal overflow on phone | Long labels, fixed-width tables, 3-column grids | `minmax(0,1fr)`, `overflow-x:auto` on tables, `max-width: calc(100% - 16px)` on the rail | `scrollWidth === clientWidth` at `390×844` |
| Rail entries grow/shrink | Flex `1 1 auto` on buttons | `flex: 0 0 auto; width: 34px` | Every `.fd-entry` box is `34×32` |
| Labels leak on mobile | Conditional render vs CSS | Labels rendered only when `!collapsed`; CSS hides at `≤760 px` | `.fd-entry-label` computed `display === 'none'` |
| WebGL context leak | StrictMode double mount | Idempotent `dispose()`, one RAF, observer disconnect | No duplicate canvases; no RAF after unmount |
| Blurry or expensive render | Pixel ratio uncapped | `min(devicePixelRatio, 2)` | Renderer pixel ratio `<= 2` |
| Degenerate plot NaN | Zero-span manifold | `Math.max(span, 1e-9)` and finite guard | SVG path contains no `NaN` |
| Tab content unmounted | Radix `TabsContent` behavior | Keep panels mounted or re-derive from props | Switching tabs preserves inputs |
| Keyboard trap | Missing ARIA | `aria-pressed`, `aria-expanded`, Radix tabs | Tab/arrow keys reach every trigger |
| Console noise | NaN in SVG, missing key, failed asset | Deterministic formatting, stable keys | Zero console errors during audit |
| Target panel lies about results | Solver not converged | `Badge` shows `converged`; `Alert` shows negative margin | UI never displays a green state when `converged === false` |

**Visual audit protocol (Playwright MCP):** serve the production build
(`npm run build && npm run preview -- --port 4175`), open `1440×900` and
`390×844`, exercise the Cislunar sheet and the LANDING/SEP tab, assert U1/U2/U3,
and capture `docs/visual-audit/06-landing-sep-desktop.png` and
`06b-landing-sep-mobile-390x844.png`. Screenshots are reviewed artefacts, not
pixel-exact golden files: antialiasing differs across GPUs.
