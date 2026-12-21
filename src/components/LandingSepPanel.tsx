import { useDeferredValue, useMemo, useState } from 'react';
import { AlertTriangle, Radio, Rocket, Satellite } from 'lucide-react';
import {
  landingNodesFromFixedTime,
  solveLunarLandingFixedTime,
  type LandingNode,
  type LunarLandingConfig,
} from '../sim/lunarLandingGnc';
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
