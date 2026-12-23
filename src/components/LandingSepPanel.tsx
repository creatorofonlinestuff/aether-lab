import { useDeferredValue, useEffect, useMemo, useState } from 'react';
import { AlertTriangle, Radio, Rocket, Satellite, Shield, ShieldOff } from 'lucide-react';
import {
  landingNodesFromFixedTime,
  solveLunarLandingFixedTime,
  type LandingNode,
  type LunarLandingConfig,
} from '../sim/lunarLandingGnc';
import {
  solvePoweredDescent6Dof,
  type Descent6DofConfig,
  type Descent6DofSolution,
  type DescentSolverEngine,
  type TerrainHazard,
} from '../sim/poweredDescent6dof';
import { DESCENT_BODIES, findBody } from '../sim/descentPlanets';
import { solveLunarLandingSeedWasm } from '../wasm/orbitalKernel';
import { Descent3DView } from './Descent3DView';
import { solveLambertMultiRev } from '../sim/multiRevLambert';
import { planSepSpiral } from '../sim/lowThrustSep';
import { Mekf, quatFromRotationVector, quatMultiply, type Vec3 } from '../sim/navigationFilter';
import { linkBudget, relayDop, type LinkBudgetConfig, type RelaySite } from '../lib/telemetry/lunarNavLink';
import { Badge } from './ui/badge';
import { Card, CardContent, CardDescription, CardHeader, CardTitle } from './ui/card';
import { Progress } from './ui/progress';
import { Slider } from './ui/slider';
import { Tooltip, TooltipContent, TooltipTrigger } from './ui/tooltip';
import { Alert, AlertDescription, AlertTitle } from './ui/alert';
import { Switch } from './ui/switch';

const PAD: [number, number, number] = [0, 0, -1737.4];
// One relay over the south pole and three in a ring: a well-conditioned
// tetrahedral-like geometry instead of a clustered arc.
const RELAYS: RelaySite[] = [
  { id: 'NRHO-A', positionKm: [0, 0, -5200] },
  { id: 'NRHO-B', positionKm: [4200, 0, -2600] },
  { id: 'FROZEN-C', positionKm: [-2200, 3600, -2600] },
  { id: 'FROZEN-D', positionKm: [-2200, -3600, -2600] },
];

const LANDING_BASE: LunarLandingConfig = {
  initialState: { positionM: [6000, 3000, 2200], velocityMS: [-45, -25, -30], massKg: 1500 },
  dryMassKg: 700,
  thrustMaxN: 16000,
  thrustMinN: 1000,
  ispS: 311,
  nodes: 16,
  admmIterations: 600,
  admmTolerance: 1e-3,
  rhoPosition: 10,
  glideslopeFromVerticalDeg: 85,
  polishIterations: 3000,
};

const SEP_CONFIG = {
  mu: 398600.4418,
  r0Km: 6778,
  rfKm: 8000,
  thrustN: 2,
  massKg: 2000,
  ispS: 3000,
  arcs: 5,
  durationDays: 30,
};

const LINK: LinkBudgetConfig = {
  transmitPowerDbW: 20,
  transmitGainDb: 45,
  receiveGainDb: 40,
  frequencyGHz: 26.5,
  rangeKm: 3000,
  systemLossDb: 3,
  noiseFigureDb: 2.5,
  bandwidthHz: 100e3,
  dataRateBps: 64e3,
  requiredEbN0Db: 4.5,
  ldpcCodingGainDb: 6.2,
  implementationMarginDb: 1.5,
};

function horizontalRange(node: LandingNode): number {
  return Math.hypot(node.positionM[0], node.positionM[1]);
}

const DEG = Math.PI / 180;

/** Deterministic MEKF run; returns the 3-sigma attitude ellipse geometry. */
function runMekfEllipse() {
  const identity = (n: number): number[][] =>
    Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => (i === j ? 1 : 0)));
  const mekf = new Mekf(
    [1, 0, 0, 0],
    [0, 0, 0],
    identity(6).map((row, i) =>
      row.map((_, j) => (i === j ? (i < 3 ? ([1, 0.01, 0.5][i] * DEG) ** 2 : (0.05 * DEG) ** 2) : 0)),
    ),
    { starSigma: 0.05 * DEG, sunSigma: 5e-4, gyroNoise: 1e-6, biasRandomWalk: 1e-11 },
  );
  for (let k = 0; k < 6; k++) {
    mekf.predict([1e-4 * Math.sin(k * 0.1), 5e-5 * Math.cos(k * 0.07), 2e-5], 0.1);
    const noise: Vec3 = [2e-5 * Math.sin(k * 0.31), 2e-5 * Math.cos(k * 0.17), 1e-5 * Math.sin(k * 0.23)];
    mekf.updateStarTracker(quatMultiply(quatFromRotationVector(noise), [1, 0, 0, 0]));
  }
  const c11 = mekf.P[0][0];
  const c22 = mekf.P[1][1];
  const c12 = mekf.P[0][1];
  const mean = (c11 + c22) / 2;
  const radius = Math.hypot((c11 - c22) / 2, c12);
  const lambdaMajor = Math.max(mean + radius, 0);
  const lambdaMinor = Math.max(mean - radius, 0);
  const angleRad = 0.5 * Math.atan2(2 * c12, c11 - c22);
  return {
    majorDeg: 3 * Math.sqrt(lambdaMajor) / DEG,
    minorDeg: 3 * Math.sqrt(lambdaMinor) / DEG,
    angleDeg: angleRad / DEG,
    bias3SigmaDegS: 3 * Math.sqrt(Math.max(mekf.P[3][3], 0)) / DEG,
  };
}

function MekfEllipseCard() {
  const ellipse = useMemo(() => runMekfEllipse(), []);
  const scale = 40 / Math.max(ellipse.majorDeg, 1e-12);
  const rx = Math.min(88, Math.max(2, ellipse.majorDeg * scale));
  const ry = Math.min(52, Math.max(1, ellipse.minorDeg * scale));
  return (
    <Card>
      <CardHeader>
        <CardTitle><Satellite size={12} /> MEKF Attitude 3σ</CardTitle>
        <CardDescription>Quaternion MEKF · 6 star-tracker updates · covariance ellipse</CardDescription>
      </CardHeader>
      <CardContent>
        <svg className="mekf-ellipse" viewBox="0 0 200 120" role="img" aria-label="MEKF 3-sigma attitude covariance ellipse">
          <line x1={100} y1={8} x2={100} y2={112} className="viz-axis" />
          <line x1={12} y1={60} x2={188} y2={60} className="viz-axis" />
          <ellipse
            cx={100}
            cy={60}
            rx={rx}
            ry={ry}
            transform={`rotate(${(-ellipse.angleDeg).toFixed(3)} 100 60)`}
            fill="rgba(98,217,239,0.10)"
            stroke="#62d9ef"
            strokeWidth={1.4}
          />
          <line
            x1={100 - rx * Math.cos(ellipse.angleDeg * DEG)}
            y1={60 + rx * Math.sin(ellipse.angleDeg * DEG)}
            x2={100 + rx * Math.cos(ellipse.angleDeg * DEG)}
            y2={60 - rx * Math.sin(ellipse.angleDeg * DEG)}
            stroke="#ffb454"
            strokeWidth={1}
          />
          <circle cx={100} cy={60} r={1.8} fill="#ffb454" />
        </svg>
        <div className="landing-metrics">
          <Badge variant="cyan">3σ MAJ {ellipse.majorDeg.toExponential(2)}°</Badge>
          <Badge variant="amber">3σ MIN {ellipse.minorDeg.toExponential(2)}°</Badge>
          <Badge variant="outline">BIAS 3σ {ellipse.bias3SigmaDegS.toExponential(2)}°/s</Badge>
        </div>
        <Tooltip>
          <TooltipTrigger asChild>
            <span className="hint-note">ELLIPSE FROM THE TOP-LEFT 2×2 BLOCK OF P · 3σ MAHALANOBIS</span>
          </TooltipTrigger>
          <TooltipContent>
            The covariance ellipse axes are 3× the square roots of the eigenvalues of the x-y attitude
            covariance; the rotation is the principal-axis angle.
          </TooltipContent>
        </Tooltip>
      </CardContent>
    </Card>
  );
}

function DescentPlot({ nodes }: { nodes: LandingNode[] }) {
  const points = nodes.filter(
    (node) => Number.isFinite(node.positionM[2]) && Number.isFinite(horizontalRange(node)),
  );
  const maxRange = Math.max(1, ...points.map(horizontalRange));
  const maxAltitude = Math.max(1, ...points.map((node) => Math.max(0, node.positionM[2])));
  const path = points
    .map((node, index) => {
      const x = 8 + (horizontalRange(node) / maxRange) * 304;
      const y = 132 - (Math.max(0, node.positionM[2]) / maxAltitude) * 116;
      return `${index === 0 ? 'M' : 'L'}${x.toFixed(2)},${y.toFixed(2)}`;
    })
    .join(' ');
  return (
    <svg className="descent-plot" viewBox="0 0 320 140" role="img" aria-label="Altitude versus range descent profile">
      {[0.25, 0.5, 0.75].map((fraction) => (
        <line key={fraction} x1={8} x2={312} y1={132 - 116 * fraction} y2={132 - 116 * fraction} className="viz-grid" />
      ))}
      <line x1={8} x2={312} y1={132} y2={132} className="viz-axis" />
      <path d={path} fill="none" stroke="#62d9ef" strokeWidth={1.4} />
      {points.length > 0 && (
        <circle cx={8 + 304} cy={132} r={2.2} fill="#ffb454" aria-label="landing pad" />
      )}
    </svg>
  );
}

function HazardDescentPlot({ solution, hazards }: { solution: Descent6DofSolution; hazards: TerrainHazard[] }) {
  const width = 320;
  const height = 190;
  const pad = 16;
  const points: [number, number][] = solution.nodes.map((node) => [node.positionM[0], node.positionM[1]]);
  const footprints = hazards.map((hazard) => ({
    x: hazard.centerXy[0],
    y: hazard.centerXy[1],
    radius: hazard.kind === 'cylinder' ? hazard.radiusM : hazard.baseRadiusM,
    kind: hazard.kind,
  }));
  const xs = [...points.map((point) => point[0]), ...footprints.flatMap((f) => [f.x - f.radius, f.x + f.radius]), 0];
  const ys = [...points.map((point) => point[1]), ...footprints.flatMap((f) => [f.y - f.radius, f.y + f.radius]), 0];
  const minX = Math.min(...xs);
  const maxX = Math.max(...xs);
  const minY = Math.min(...ys);
  const maxY = Math.max(...ys);
  const span = Math.max(maxX - minX, maxY - minY, 1);
  const scale = Math.min((width - 2 * pad) / span, (height - 2 * pad) / span);
  const project = ([x, y]: [number, number]): [number, number] => [
    pad + (x - minX) * scale,
    height - pad - (y - minY) * scale,
  ];
  const path = points
    .map((point, index) => {
      const [x, y] = project(point);
      return `${index === 0 ? 'M' : 'L'}${x.toFixed(2)},${y.toFixed(2)}`;
    })
    .join(' ');
  const [startX, startY] = project(points[0]);
  const [padX, padY] = project([0, 0]);
  return (
    <div className="cislunar-plot">
      <svg className="descent-plot" viewBox={`0 0 ${width} ${height}`} role="img" aria-label="Top-down 6-DOF descent track with terrain hazard footprints">
        {[0.25, 0.5, 0.75].map((fraction) => (
          <g key={fraction}>
            <line x1={pad + fraction * (width - 2 * pad)} x2={pad + fraction * (width - 2 * pad)} y1={pad} y2={height - pad} className="viz-grid" />
            <line x1={pad} x2={width - pad} y1={pad + fraction * (height - 2 * pad)} y2={pad + fraction * (height - 2 * pad)} className="viz-grid" />
          </g>
        ))}
        {footprints.map((footprint, index) => {
          const [cx, cy] = project([footprint.x, footprint.y]);
          return (
            <circle
              key={index}
              cx={cx}
              cy={cy}
              r={Math.max(2, footprint.radius * scale)}
              fill={footprint.kind === 'cylinder' ? 'rgba(255,107,107,0.12)' : 'rgba(255,180,84,0.10)'}
              stroke={footprint.kind === 'cylinder' ? '#ff6b6b' : '#ffb454'}
              strokeWidth={0.9}
              strokeDasharray="3 2"
            />
          );
        })}
        <line x1={startX} y1={startY} x2={padX} y2={padY} stroke="#5b6670" strokeWidth={0.8} strokeDasharray="2 3" />
        <path d={path} fill="none" stroke="#62d9ef" strokeWidth={1.6} />
        {points.map((point, index) => {
          const [x, y] = project(point);
          return <circle key={index} cx={x} cy={y} r={1.4} fill={index === points.length - 1 ? '#ffb454' : '#62d9ef'} />;
        })}
        <circle cx={padX} cy={padY} r={3} fill="none" stroke="#ffb454" strokeWidth={1.2} />
        <text x={padX + 5} y={padY - 4} className="cislunar-label" fontSize={5}>PAD</text>
      </svg>
      <div className="cislunar-legend">
        <span><i style={{ background: '#62d9ef' }} /> TRACK</span>
        <span><i style={{ background: '#ff6b6b' }} /> BOULDER</span>
        <span><i style={{ background: '#ffb454' }} /> CRATER CONE</span>
        <span>TOP-DOWN XY</span>
      </div>
    </div>
  );
}

const ENGINE_LABEL: Record<DescentSolverEngine, string> = {
  typescript: 'TS',
  'rust-wasm': 'RUST WASM',
  api: 'EDGE API',
};

interface EdgeDescentMetrics {
  engine: string;
  body: string;
  site: string;
  solveTimeMs: number;
  scpIterations: number;
  terminalMissCm: number;
  terminalVelocityMS: number;
  propellantKg: number;
  pinpointGatePassed: boolean;
}

function PoweredDescent6DofCard() {
  const [bodyId, setBodyId] = useState('moon');
  const [siteId, setSiteId] = useState('shackleton');
  const [hazardsEnabled, setHazardsEnabled] = useState(true);
  const [dispersion, setDispersion] = useState(false);
  const [engine, setEngine] = useState<DescentSolverEngine>('typescript');
  const body = findBody(bodyId);
  const site = body.sites.find((entry) => entry.id === siteId) ?? body.sites[0];
  const vacuum = !site.config.environment?.atmosphere;
  const hazards = useMemo(() => (hazardsEnabled ? site.config.hazards : []), [hazardsEnabled, site]);
  const wasmSeed = useMemo(() => {
    if (engine !== 'rust-wasm' || !vacuum) return null;
    const config = site.config;
    return solveLunarLandingSeedWasm(
      {
        initialState: {
          positionM: config.initialState.positionM,
          velocityMS: config.initialState.velocityMS,
          massKg: config.initialState.massKg,
        },
        dryMassKg: config.inertia.dryMassKg,
        thrustMaxN: config.limits.thrustMaxN,
        thrustMinN: config.limits.thrustMinN,
        ispS: config.inertia.ispS,
        gravityMS2: config.environment?.gravityMS2 ?? config.gravityMS2 ?? 1.625,
        tiltDeg: config.limits.tiltMaxDeg,
        glideslopeFromVerticalDeg: 85,
        nodes: config.nodes,
        admmIterations: config.admmIterations,
        rhoPosition: 10,
      },
      config.horizonS ?? 240,
    );
  }, [engine, site, vacuum]);
  const effectiveEngine: DescentSolverEngine = wasmSeed ? 'rust-wasm' : 'typescript';
  const config = useMemo<Descent6DofConfig>(
    () => {
      const baseConfig: Descent6DofConfig = {
        ...site.config,
        hazards,
        engine: effectiveEngine,
        seedU: wasmSeed?.U,
      };
      if (!dispersion) return baseConfig;
      // Deterministic 3-sigma replay matching the harsh Monte Carlo envelope:
      // 450 m entry position, 45 m/s velocity, +/-15% mass, +/-20% density and
      // a 25 m/s crosswind.
      let state = 0x9e3779b9;
      const random = (): number => {
        state = (state * 1664525 + 1013904223) >>> 0;
        return state / 0x100000000;
      };
      const uniform = (lo: number, hi: number): number => lo + (hi - lo) * random();
      const initial = baseConfig.initialState;
      const atmosphere = baseConfig.environment?.atmosphere;
      const aero = baseConfig.environment?.aero;
      return {
        ...baseConfig,
        initialState: {
          ...initial,
          positionM: [
            initial.positionM[0] + uniform(-450, 450),
            initial.positionM[1] + uniform(-450, 450),
            initial.positionM[2] + uniform(-450, 450),
          ],
          velocityMS: [
            initial.velocityMS[0] + uniform(-45, 45),
            initial.velocityMS[1] + uniform(-45, 45),
            initial.velocityMS[2] + uniform(-45, 45),
          ],
          massKg: initial.massKg * uniform(0.85, 1.15),
        },
        environment: baseConfig.environment
          ? {
            ...baseConfig.environment,
            atmosphere: atmosphere
              ? { ...atmosphere, densityKgM3: atmosphere.densityKgM3 * uniform(0.8, 1.2) }
              : undefined,
            aero: aero
              ? {
                ...aero,
                windMS: [
                  aero.windMS[0] + uniform(-25, 25),
                  aero.windMS[1] + uniform(-25, 25),
                  aero.windMS[2],
                ],
              }
              : undefined,
          }
          : undefined,
      };
    },
    [site, hazards, effectiveEngine, wasmSeed, dispersion],
  );
  const solution = useMemo(() => solvePoweredDescent6Dof(config), [config]);
  const [edgeMetrics, setEdgeMetrics] = useState<EdgeDescentMetrics | null>(null);
  const [edgeLatencyMs, setEdgeLatencyMs] = useState<number | null>(null);
  const [edgeError, setEdgeError] = useState<string | null>(null);
  useEffect(() => {
    if (engine !== 'api') {
      setEdgeMetrics(null);
      setEdgeError(null);
      setEdgeLatencyMs(null);
      return;
    }
    let cancelled = false;
    const controller = new AbortController();
    const started = performance.now();
    setEdgeError(null);
    fetch('/api/descent/solve', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ body: bodyId, site: site.id }),
      signal: controller.signal,
    })
      .then(async (response) => {
        if (!response.ok) throw new Error(`HTTP ${response.status}`);
        return (await response.json()) as EdgeDescentMetrics;
      })
      .then((payload) => {
        if (cancelled) return;
        setEdgeMetrics(payload);
        setEdgeLatencyMs(performance.now() - started);
      })
      .catch((error: unknown) => {
        if (cancelled || (error instanceof DOMException && error.name === 'AbortError')) return;
        setEdgeMetrics(null);
        setEdgeLatencyMs(performance.now() - started);
        setEdgeError(error instanceof Error ? error.message : 'edge request failed');
      });
    return () => {
      cancelled = true;
      controller.abort();
    };
  }, [engine, bodyId, site.id]);
  const terminal = solution.nodes[solution.nodes.length - 1];
  const rateLimitRad = (site.config.limits.rateMaxDegS * Math.PI) / 180;
  const positionTolerance = site.config.terminalToleranceM ?? 0.05;
  const velocityTolerance = site.config.terminalVelocityToleranceMS ?? 0.05;
  const withinLimits =
    solution.maxTiltDeg <= site.config.limits.tiltMaxDeg + 1e-6 &&
    solution.maxRateRadS <= rateLimitRad + 1e-6 &&
    solution.maxTorqueNm <= site.config.limits.rcsTorqueMaxNm + 1e-6 &&
    solution.maxGimbalDeg <= site.config.limits.gimbalMaxDeg + 1e-6;
  const pinpoint = solution.pinpointGatePassed;
  return (
    <Card>
      <CardHeader>
        <CardTitle><Shield size={12} /> 6-DOF Coupled Descent · SCvx</CardTitle>
        <CardDescription>Euler rigid body · dual quaternion · gimbal + RCS · hazard half-spaces</CardDescription>
      </CardHeader>
      <CardContent>
        <div className="site-selector" role="group" aria-label="Landing body">
          {DESCENT_BODIES.map((entry) => (
            <button
              key={entry.id}
              type="button"
              className={`site-chip${entry.id === body.id ? ' active' : ''}`}
              onClick={() => {
                setBodyId(entry.id);
                setSiteId(entry.sites[0].id);
              }}
            >
              {entry.name}
            </button>
          ))}
        </div>
        <div className="site-selector" role="group" aria-label="Landing site preset">
          {body.sites.map((entry) => (
            <button
              key={entry.id}
              type="button"
              className={`site-chip${entry.id === site.id ? ' active' : ''}`}
              onClick={() => setSiteId(entry.id)}
            >
              {entry.name}
            </button>
          ))}
        </div>
        <div className="hint-note">
          {body.tagline} · {site.region} · g {(site.config.environment?.gravityMS2 ?? 1.6249).toFixed(4)} m/s² · GATE {positionTolerance.toFixed(2)} m / {velocityTolerance.toFixed(2)} m/s
        </div>
        <div className="solver-switcher" role="group" aria-label="Solver engine">
          {(Object.keys(ENGINE_LABEL) as DescentSolverEngine[]).map((entry) => (
            <button
              key={entry}
              type="button"
              className={`site-chip${engine === entry ? ' active' : ''}`}
              onClick={() => setEngine(entry)}
              disabled={entry === 'rust-wasm' && !vacuum}
              title={
                entry === 'rust-wasm' && !vacuum
                  ? 'Rust/Wasm seed is vacuum LCvx; atmospheric modes use the drag-aware seed'
                  : entry === 'api'
                    ? 'Serverless POST /api/descent/solve (Node edge function)'
                    : undefined
              }
            >
              {ENGINE_LABEL[entry]}
            </button>
          ))}
        </div>
        <div className="solver-hud" aria-label="Solver comparison HUD">
          <div><span>ENGINE</span><b>{ENGINE_LABEL[solution.engine]}</b></div>
          <div><span>SOLVE</span><b>{solution.solveTimeMs.toFixed(0)} ms</b></div>
          <div><span>SCVX</span><b>{solution.scpIterations} it</b></div>
          <div><span>MISS</span><b>{solution.terminalMissCm.toFixed(2)} cm</b></div>
          <div><span>FUEL</span><b>{solution.propellantKg.toFixed(1)} kg</b></div>
        </div>
        {engine === 'api' && (
          <div className="solver-hud" aria-label="Edge API benchmark">
            <div><span>EDGE</span><b>{edgeMetrics ? `${edgeMetrics.body.toUpperCase()}/${edgeMetrics.site.toUpperCase()}` : 'PENDING'}</b></div>
            <div><span>NET+COMPUTE</span><b>{edgeLatencyMs === null ? '--' : `${edgeLatencyMs.toFixed(0)} ms`}</b></div>
            <div><span>SERVER SCVX</span><b>{edgeMetrics ? `${edgeMetrics.scpIterations} it` : '--'}</b></div>
            <div><span>SERVER MISS</span><b>{edgeMetrics ? `${edgeMetrics.terminalMissCm.toFixed(2)} cm` : '--'}</b></div>
            <div><span>SERVER FUEL</span><b>{edgeMetrics ? `${edgeMetrics.propellantKg.toFixed(1)} kg` : '--'}</b></div>
          </div>
        )}
        {engine === 'api' && edgeError && (
          <div className="hint-note">EDGE API UNAVAILABLE ({edgeError}) · LOCAL SOLVER REMAINS AUTHORITATIVE</div>
        )}
        <Descent3DView
          solution={solution}
          hazards={hazards}
          atmosphere={site.config.environment?.atmosphere}
          aero={site.config.environment?.aero}
          tiltMaxDeg={site.config.limits.tiltMaxDeg}
        />
        <div className="toggle-row">
          <span>
            <b>3σ HARSH DISPERSION REPLAY</b>
            <small>Entry state, mass, density and crosswind perturbed; the free-final-time solver re-converges live.</small>
          </span>
          <Switch checked={dispersion} onCheckedChange={setDispersion} aria-label="Toggle harsh dispersion replay" />
        </div>
        <div className="toggle-row">
          <span>
            <b>LIDAR / DEM HAZARD FIELD</b>
            <small>Keep-out cylinders and cones linearized each SCvx iteration.</small>
          </span>
          <Switch checked={hazardsEnabled} onCheckedChange={setHazardsEnabled} aria-label="Toggle terrain hazard field" />
        </div>
        <HazardDescentPlot solution={solution} hazards={hazards} />
        <div className="throttle-bars" aria-label="Attitude tilt profile per node">
          {solution.nodes.slice(0, -1).map((node, index) => (
            <span
              key={index}
              className="throttle-bar throttle-bar-attitude"
              style={{ height: `${Math.max(4, Math.min(100, (node.tiltDeg / Math.max(site.config.limits.tiltMaxDeg, 1)) * 100))}%` }}
            />
          ))}
        </div>
        <div className="landing-metrics">
          <Badge variant={solution.terminalPositionErrorM < positionTolerance ? 'ok' : 'danger'}>POS {solution.terminalMissCm.toFixed(2)} cm</Badge>
          <Badge variant={solution.terminalVelocityMS < velocityTolerance ? 'ok' : 'danger'}>VEL {solution.terminalVelocityMS.toFixed(4)} m/s</Badge>
          <Badge variant={solution.maxTiltDeg <= site.config.limits.tiltMaxDeg ? 'ok' : 'danger'}>TILT {solution.maxTiltDeg.toFixed(1)}°</Badge>
          <Badge variant={solution.maxRateRadS <= rateLimitRad ? 'ok' : 'danger'}>RATE {((solution.maxRateRadS * 180) / Math.PI).toFixed(2)}°/s</Badge>
          <Badge variant={solution.maxGimbalDeg <= site.config.limits.gimbalMaxDeg ? 'ok' : 'amber'}>GIMBAL {solution.maxGimbalDeg.toFixed(1)}°</Badge>
          <Badge variant="outline">RCS {solution.maxTorqueNm.toFixed(0)} N·m</Badge>
          <Badge variant={solution.minHazardClearanceM > 0 ? 'ok' : 'danger'}>HAZ {Number.isFinite(solution.minHazardClearanceM) ? `${solution.minHazardClearanceM.toFixed(0)} m` : '--'}</Badge>
          <Badge variant="cyan">DIVERT {solution.hazardDivertM.toFixed(0)} m</Badge>
          <Badge variant="amber">PROP {solution.propellantKg.toFixed(1)} kg</Badge>
          <Badge variant="outline">SLOSH {solution.sloshEnergyFinalJ.toFixed(1)} J · ζ {solution.sloshDampingRatio.toFixed(2)}</Badge>
        </div>
        <Alert variant={pinpoint && withinLimits ? 'success' : 'warning'}>
          <AlertTriangle size={12} />
          <AlertTitle>{pinpoint ? `PINPOINT GATE PASSED · < ${positionTolerance.toFixed(2)} M` : 'PINPOINT GATE OPEN'}</AlertTitle>
          <AlertDescription>
            POS {solution.terminalMissCm.toFixed(2)} cm · VEL {solution.terminalVelocityMS.toFixed(4)} m/s · HAZ {Number.isFinite(solution.minHazardClearanceM) ? `${solution.minHazardClearanceM.toFixed(0)} m` : '--'} · {solution.terminalPolishSteps} polish steps · trust {solution.trustRegionM.toFixed(0)} m · ADMM r_p {solution.admmPrimalResidual.toExponential(1)}
          </AlertDescription>
        </Alert>
        <div className="hint-note">
          TERM DQ q=[{terminal.attitude.map((value) => value.toFixed(3)).join(', ')}] · t=[{terminal.positionM.map((value) => value.toFixed(1)).join(', ')}]
        </div>
        <div className="hint-flex">
          <Tooltip>
            <TooltipTrigger asChild>
              <span className="hint-note">DUAL QUATERNION POSE · SCVX TRUST REGION</span>
            </TooltipTrigger>
            <TooltipContent>
              The pose is a unit dual quaternion (rotation + translation). Each SCvx iteration linearizes the terrain
              keep-outs as half-spaces and the 6-DOF flow around the reference, solves the convexified subproblem on the
              terminal-pinpoint null space, and accepts the step only if the nonlinear merit improves. The attitude loop
              allocates RCS torque through the Euler equation Jω̇ + ω×Jω = r<sub>gimbal</sub>×T + τ<sub>RCS</sub> + τ<sub>slosh</sub>.
            </TooltipContent>
          </Tooltip>
          <Badge variant="outline">{hazardsEnabled ? <Shield size={9} /> : <ShieldOff size={9} />} {hazardsEnabled ? 'HAZARD AVOIDANCE ON' : 'HAZARD AVOIDANCE OFF'}</Badge>
        </div>
      </CardContent>
    </Card>
  );
}

export function LandingSepPanel() {
  const [timeOfFlight, setTimeOfFlight] = useState(300);
  const [lambertTof, setLambertTof] = useState(9000);
  const deferredTimeOfFlight = useDeferredValue(timeOfFlight);

  const landing = useMemo(
    () => solveLunarLandingFixedTime(LANDING_BASE, deferredTimeOfFlight),
    [deferredTimeOfFlight],
  );
  const landingNodes = useMemo(() => landingNodesFromFixedTime(landing, LANDING_BASE), [landing]);
  const sep = useMemo(() => planSepSpiral(SEP_CONFIG), []);
  const lambert = useMemo(() => solveLambertMultiRev([7000, 0, 0], [-3000, 6000, 1000], lambertTof, 398600.4418, { revolutions: 1, branch: 'right' }), [lambertTof]);
  const dop = useMemo(() => relayDop(PAD, RELAYS, 0), []);
  const link = useMemo(() => linkBudget(LINK), []);

  const lambertDeltaV = useMemo(() => {
    if (!lambert) return Number.NaN;
    const departure = Math.sqrt(398600.4418 / 7000);
    const arrival = Math.sqrt(398600.4418 / Math.hypot(-3000, 6000, 1000));
    return Math.hypot(
      lambert.v1[0],
      lambert.v1[1] - departure,
      lambert.v1[2],
    ) + Math.hypot(lambert.v2[0], lambert.v2[1], lambert.v2[2] - arrival);
  }, [lambert]);

  const propellantFraction = (landing.propellantKg / (LANDING_BASE.initialState.massKg - LANDING_BASE.dryMassKg)) * 100;
  const terminalOk =
    landing.terminalPositionErrorM < 0.5 &&
    landing.terminalVelocityMS < 0.1 &&
    landing.maxConeViolation < 1e-3;

  return (
    <div className="landing-sep-grid">
      <Card>
        <CardHeader>
          <CardTitle><Rocket size={12} /> Lunar South-Pole Powered Descent</CardTitle>
          <CardDescription>LCvx · projected ADMM · N={LANDING_BASE.nodes} · g=1.625 m/s²</CardDescription>
        </CardHeader>
        <CardContent>
          <label className="landing-slider-label" htmlFor="landing-tof">
            TIME OF FLIGHT <b>{timeOfFlight.toFixed(0)} s</b>
          </label>
          <Slider id="landing-tof" min={180} max={420} step={10} value={[timeOfFlight]} onValueChange={([value]) => setTimeOfFlight(value)} />
          <DescentPlot nodes={landingNodes} />
          <div className="throttle-bars" aria-label="Thrust throttle profile">
            {landingNodes.slice(0, -1).map((node, index) => (
              <span key={index} className="throttle-bar" style={{ height: `${Math.max(4, node.throttle * 100)}%` }} />
            ))}
          </div>
          <Progress value={propellantFraction} tone={propellantFraction > 90 ? 'danger' : 'cyan'} />
          <div className="landing-metrics">
            <Badge variant={landing.terminalPositionErrorM < 0.5 ? 'ok' : 'danger'}>POS {landing.terminalPositionErrorM.toFixed(3)} m</Badge>
            <Badge variant={landing.terminalVelocityMS < 0.1 ? 'ok' : 'danger'}>VEL {landing.terminalVelocityMS.toFixed(4)} m/s</Badge>
            <Badge variant={landing.maxConeViolation < 1e-3 ? 'ok' : 'amber'}>CONE {landing.maxConeViolation.toExponential(1)}</Badge>
            <Badge variant={landing.maxGlideslopeViolationM < 1e-3 ? 'ok' : 'amber'}>GS {landing.maxGlideslopeViolationM.toFixed(2)} m</Badge>
            <Badge variant="outline">PROP {landing.propellantKg.toFixed(1)} kg</Badge>
          </div>
          <Alert variant={terminalOk ? 'success' : 'warning'}>
            <AlertTriangle size={12} />
            <AlertTitle>{terminalOk ? 'TERMINAL GATE MET' : 'TERMINAL GATE OPEN'}</AlertTitle>
            <AlertDescription>
              ADMM primal {landing.primalResidual.toExponential(2)} · dual {landing.dualResidual.toExponential(2)} · mass {landing.finalMassKg.toFixed(1)} kg
            </AlertDescription>
          </Alert>
        </CardContent>
      </Card>

      <PoweredDescent6DofCard />

      <MekfEllipseCard />

      <Card>
        <CardHeader>
          <CardTitle><Rocket size={12} /> SEP Spiral vs Multi-Rev Lambert</CardTitle>
          <CardDescription>Low-thrust continuous spiral versus a 1-rev Lambert arc</CardDescription>
        </CardHeader>
        <CardContent>
          <div className="comparator-row">
            <Badge variant="cyan">SEP</Badge>
            <span>Δv <b>{sep.deltaVKmS.toFixed(3)} km/s</b></span>
            <span>TOF <b>{SEP_CONFIG.durationDays} d</b></span>
            <span>PROP <b>{sep.propellantKg.toFixed(1)} kg</b></span>
          </div>
          <div className="comparator-row">
            <Badge variant="amber">LAMBERT</Badge>
            <span>Δv <b>{Number.isFinite(lambertDeltaV) ? `${lambertDeltaV.toFixed(3)} km/s` : '--'}</b></span>
            <span>TOF <b>{lambertTof.toFixed(0)} s</b></span>
            <span>REV <b>1</b></span>
          </div>
          <label className="landing-slider-label" htmlFor="lambert-tof">
            LAMBERT TIME OF FLIGHT <b>{lambertTof} s</b>
          </label>
          <Slider id="lambert-tof" min={8000} max={16000} step={250} value={[lambertTof]} onValueChange={([value]) => setLambertTof(value)} />
          <Tooltip>
            <TooltipTrigger asChild>
              <span className="hint-note">LAMBERT Δv = DEPARTURE + ARRIVAL IMPULSES VS CIRCULAR ORBITS</span>
            </TooltipTrigger>
            <TooltipContent>
              SEP integrates the rocket equation over the spiral; Lambert sums the two impulsive burns needed from circular
              parking orbits at r1 and r2.
            </TooltipContent>
          </Tooltip>
        </CardContent>
      </Card>

      <Card>
        <CardHeader>
          <CardTitle><Satellite size={12} /> Relay DOP & Ka-Band Link</CardTitle>
          <CardDescription>Shackleton site · {dop.visible} NRHO/frozen relays visible</CardDescription>
        </CardHeader>
        <CardContent>
          <div className="stat-grid">
            <div className="stat-cell"><span className="stat-value">{Number.isFinite(dop.pdop) ? dop.pdop.toFixed(2) : '--'}</span><span className="stat-label">PDOP</span></div>
            <div className="stat-cell"><span className="stat-value">{Number.isFinite(dop.gdop) ? dop.gdop.toFixed(2) : '--'}</span><span className="stat-label">GDOP</span></div>
            <div className="stat-cell"><span className="stat-value">{link.ebN0Db.toFixed(1)}</span><span className="stat-label">Eb/N0 dB</span></div>
            <div className="stat-cell"><span className="stat-value">{link.maxDataRateKbps.toFixed(0)}</span><span className="stat-label">MAX KBPS</span></div>
          </div>
          <div className="hint-flex">
            <Badge variant="outline">FSPL {link.fsplDb.toFixed(1)} dB</Badge>
            <Badge variant="outline">NF {LINK.noiseFigureDb.toFixed(1)} dB</Badge>
            <Badge variant="outline">LDPC +{LINK.ldpcCodingGainDb.toFixed(1)} dB</Badge>
          </div>
          <Progress value={Math.max(0, Math.min(100, 50 + link.linkMarginDb * 4))} tone={link.closes ? 'ok' : 'danger'} />
          <Alert variant={link.closes ? 'success' : 'critical'}>
            <Radio size={12} />
            <AlertTitle>{link.closes ? 'LINK CLOSES' : 'LINK MARGIN NEGATIVE'}</AlertTitle>
            <AlertDescription>
              {link.linkMarginDb.toFixed(1)} dB margin · required Eb/N0 {link.requiredEbN0Db.toFixed(1)} dB
            </AlertDescription>
          </Alert>
        </CardContent>
      </Card>
    </div>
  );
}

