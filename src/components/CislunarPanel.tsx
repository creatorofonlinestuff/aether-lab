import { useMemo, useState } from 'react';
import { Compass, GitBranch, Rocket } from 'lucide-react';
import {
  CISLUNAR_PRESETS,
  computeHaloOrbit,
  computeManifolds,
  planStationKeeping,
  type CislunarPreset,
  type HaloOrbit,
  type ManifoldTube,
} from '../sim/cislunar';
import { fmt, fmtKm } from '../ui/format';
import { Badge } from './ui/badge';
import { Switch } from './ui/switch';
import { Table, TableBody, TableCell, TableHead, TableHeader, TableRow } from './ui/table';
import { Tabs, TabsContent, TabsList, TabsTrigger } from './ui/tabs';
import { HowPopover } from './viz/HowPopover';
import { Panel } from './Panel';
import { NrhoGncPanel } from './NrhoGncPanel';
import { TelemetryLinkPanel } from './TelemetryLinkPanel';
import { FormationGncPanel } from './FormationGncPanel';
import { TransferPlannerPanel } from './TransferPlannerPanel';
import { LandingSepPanel } from './LandingSepPanel';

interface CislunarPanelProps {
  onInsertPatch?: (command: string) => void;
}

const PLOT_W = 100;
const PLOT_H = 44;

type Projector = (point: [number, number, number]) => [number, number];

function projectorOf(orbit: HaloOrbit, tubes: ManifoldTube[]): Projector {
  const points = [...orbit.points, ...tubes.flatMap((tube) => tube.polylines.flat())];
  let minX = Infinity;
  let maxX = -Infinity;
  let minY = Infinity;
  let maxY = -Infinity;
  for (const point of points) {
    minX = Math.min(minX, point[0]);
    maxX = Math.max(maxX, point[0]);
    const y = -point[2];
    minY = Math.min(minY, y);
    maxY = Math.max(maxY, y);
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

function OrbitPlot({ orbit, tubes }: { orbit: HaloOrbit; tubes: ManifoldTube[] }) {
  const project = useMemo(() => projectorOf(orbit, tubes), [orbit, tubes]);
  const path = (points: [number, number, number][]): string =>
    points
      .map((point, index) => {
        const [x, y] = project(point);
        return `${index === 0 ? 'M' : 'L'}${x.toFixed(3)},${y.toFixed(3)}`;
      })
      .join(' ');
  const secondaryX = orbit.systemId === 'earth-moon' ? 1 - 0.0121505856 : 1 - 3.0034806e-6;
  const [secondaryPx, secondaryPy] = project([secondaryX, 0, 0]);
  const [lpointPx, lpointPy] = project([orbit.initialState[0], 0, 0]);
  const [, zeroY] = project([orbit.initialState[0], 0, 0]);
  const fontSize = 2.4;
  return (
    <div className="cislunar-plot">
      <svg viewBox={`0 0 ${PLOT_W} ${PLOT_H}`} preserveAspectRatio="xMidYMid meet" role="img" aria-label="Rotating-frame orbit and manifold tubes">
        {[0.25, 0.5, 0.75].map((fraction) => (
          <g key={fraction}>
            <line x1={PLOT_W * fraction} x2={PLOT_W * fraction} y1={0} y2={PLOT_H} className="viz-grid" vectorEffect="non-scaling-stroke" />
            <line x1={0} x2={PLOT_W} y1={PLOT_H * fraction} y2={PLOT_H * fraction} className="viz-grid" vectorEffect="non-scaling-stroke" />
          </g>
        ))}
        <line x1={0} x2={PLOT_W} y1={zeroY} y2={zeroY} className="viz-axis" vectorEffect="non-scaling-stroke" />
        <line x1={lpointPx} x2={lpointPx} y1={0} y2={PLOT_H} className="viz-axis" vectorEffect="non-scaling-stroke" opacity={0.45} />
        {tubes.map((tube) =>
          tube.polylines.map((points, index) => (
            <path
              key={`${tube.kind}-${tube.branch}-${index}`}
              d={path(points)}
              fill="none"
              stroke={tube.kind === 'stable' ? '#63d6a3' : '#ff6b6b'}
              strokeOpacity={0.55}
              strokeWidth={0.9}
              vectorEffect="non-scaling-stroke"
            />
          )),
        )}
        <path d={path(orbit.points)} fill="none" stroke="#62d9ef" strokeWidth={1.7} vectorEffect="non-scaling-stroke" />
        <circle cx={secondaryPx} cy={secondaryPy} r={1.1} className="cislunar-primary" />
        <circle cx={lpointPx} cy={lpointPy} r={0.8} className="cislunar-point" />
        <text x={secondaryPx} y={secondaryPy - 2} textAnchor="middle" fontSize={fontSize} className="cislunar-label">
          {orbit.systemId === 'earth-moon' ? 'MOON' : 'EARTH'}
        </text>
        <text x={lpointPx} y={lpointPy + 4} textAnchor="middle" fontSize={fontSize} className="cislunar-label">
          {orbit.lpoint}
        </text>
      </svg>
      <div className="cislunar-legend">
        <span><i style={{ background: '#62d9ef' }} /> ORBIT</span>
        <span><i style={{ background: '#63d6a3' }} /> STABLE TUBE</span>
        <span><i style={{ background: '#ff6b6b' }} /> UNSTABLE TUBE</span>
        <span>AUTO-FIT X-Z</span>
      </div>
    </div>
  );
}

export function CislunarPanel({ onInsertPatch }: CislunarPanelProps) {
  const [presetId, setPresetId] = useState<CislunarPreset['id']>('nrho');
  const [showManifolds, setShowManifolds] = useState(true);
  const preset = CISLUNAR_PRESETS.find((entry) => entry.id === presetId) ?? CISLUNAR_PRESETS[0];

  const orbit = useMemo(
    () =>
      computeHaloOrbit(preset.system, preset.lpoint, preset.z0, {
        family: preset.family,
        periodHintTU: preset.periodHintTU,
        seed: preset.seed,
      }),
    [preset],
  );
  const tubes = useMemo(
    () => (orbit && showManifolds ? computeManifolds(orbit, preset.system, { samples: 5, duration: 0.9 }) : []),
    [orbit, preset.system, showManifolds],
  );
  const stationKeeping = useMemo(
    () => (orbit ? planStationKeeping(orbit, preset.system, { orbits: 8, driftKm: 2, maxDvMs: 5 }) : null),
    [orbit, preset.system],
  );

  return (
    <>
      <section className="panel">
        <div className="panel-head">
          <span className="panel-title">Cislunar Lab</span>
          <span className="panel-meta">CR3BP · {preset.system.name.toUpperCase()}</span>
        </div>
        <div className="panel-body">
          <Tabs defaultValue="orbit">
            <TabsList>
              <TabsTrigger value="orbit">ORBIT</TabsTrigger>
              <TabsTrigger value="gnc">GNC</TabsTrigger>
              <TabsTrigger value="formation">FORMATION</TabsTrigger>
              <TabsTrigger value="transfer">TRANSFER</TabsTrigger>
              <TabsTrigger value="telemetry">TELEMETRY</TabsTrigger>
              <TabsTrigger value="landing">LANDING / SEP</TabsTrigger>
            </TabsList>
            <TabsContent value="orbit">
          <div className="preset-list">
            {CISLUNAR_PRESETS.map((entry) => (
              <button
                key={entry.id}
                className={`preset-card ${entry.id === presetId ? 'is-active' : ''}`}
                style={{ ['--accent' as string]: entry.id === 'se-l2-halo' ? '#62d9ef' : '#c98a5e' }}
                onClick={() => setPresetId(entry.id)}
              >
                <span className="preset-code">{entry.system.name.toUpperCase()} · {entry.lpoint}</span>
                <span className="preset-name">{entry.label}</span>
                <span className="preset-sub">{entry.subtitle}</span>
              </button>
            ))}
          </div>
          {orbit ? (
            <>
              <div className="stat-grid">
                <div className="stat-cell"><span className="stat-value">{orbit.periodDays.toFixed(2)}</span><span className="stat-label">PERIOD DAYS</span></div>
                <div className="stat-cell"><span className="stat-value">{fmtKm(orbit.periluneAltKm)}</span><span className="stat-label">PERILUNE</span></div>
                <div className="stat-cell"><span className="stat-value">{fmtKm(orbit.apoluneAltKm)}</span><span className="stat-label">APOLUNE</span></div>
                <div className="stat-cell"><span className="stat-value">{orbit.stabilityIndex.toFixed(2)}</span><span className="stat-label">STABILITY IDX</span></div>
                <div className="stat-cell"><span className="stat-value">λ {orbit.unstableEigenvalue.toFixed(3)}</span><span className="stat-label">UNSTABLE λ</span></div>
                <div className="stat-cell"><span className="stat-value">{orbit.jacobi.toFixed(4)}</span><span className="stat-label">JACOBI C</span></div>
              </div>
              <div className="hint-flex">
                <HowPopover
                  title="Halo shooting"
                  formula={'y0 = [x0, 0, z0, 0, vy0, 0]\nF(x0, vy0) = [vx(Th), vz(Th)] = 0'}
                  steps={[
                    'Fix the out-of-plane amplitude z0 and start on the x-z symmetry plane.',
                    'Integrate the CR3BP until the first return to y = 0 (half period).',
                    'Correct x0 and vy0 with a damped least-squares step until vx and vz vanish.',
                    'Mirroring the half arc gives a periodic halo; the Jacobi constant is conserved.',
                  ]}
                />
              </div>
              <div className="toggle-row">
                <span>
                  <b><GitBranch size={11} /> MANIFOLD TUBES</b>
                  <small>Stable and unstable eigenvectors of the monodromy matrix.</small>
                </span>
                <Switch checked={showManifolds} onCheckedChange={setShowManifolds} aria-label="Toggle manifold tubes" />
              </div>
              <OrbitPlot orbit={orbit} tubes={tubes} />
              <div className="hint-flex">
                <Badge variant="amber"><Compass size={9} /> {preset.lpoint} ROTATING FRAME</Badge>
                <Badge variant="outline">{orbit.points.length} SAMPLES</Badge>
                <Badge variant="cyan">J-CONSERVED</Badge>
              </div>
            </>
          ) : (
            <div className="empty-note">SHOOTER DID NOT CONVERGE FOR THIS PRESET</div>
          )}
            </TabsContent>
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
            <TabsContent value="landing">
              <LandingSepPanel />
            </TabsContent>
          </Tabs>
        </div>
      </section>

      {stationKeeping && orbit && (
        <Panel title="Station-Keeping Scheduler" meta={`${stationKeeping.totalDvMs.toFixed(1)} M/S / ${stationKeeping.impulses.length} REVS`}>
          <div className="stat-grid">
            <div className="stat-cell"><span className="stat-value">{stationKeeping.totalDvMs.toFixed(2)}</span><span className="stat-label">TOTAL Δv M/S</span></div>
            <div className="stat-cell"><span className="stat-value">{stationKeeping.annualDvMs.toFixed(1)}</span><span className="stat-label">ANNUALIZED M/S</span></div>
            <div className="stat-cell"><span className="stat-value">{stationKeeping.meanResidualKm.toFixed(1)}</span><span className="stat-label">RESIDUAL KM</span></div>
            <div className="stat-cell"><span className="stat-value">{stationKeeping.impulses.reduce((max, impulse) => Math.max(max, impulse.dvMs), 0).toFixed(2)}</span><span className="stat-label">PEAK Δv M/S</span></div>
          </div>
          <Table>
            <TableHeader>
              <TableRow>
                <TableHead>REV</TableHead>
                <TableHead className="is-num">DAY</TableHead>
                <TableHead className="is-num">Δv M/S</TableHead>
                <TableHead className="is-num">PRE KM</TableHead>
                <TableHead className="is-num">POST KM</TableHead>
              </TableRow>
            </TableHeader>
            <TableBody>
              {stationKeeping.impulses.slice(0, 6).map((impulse) => (
                <TableRow key={impulse.orbitIndex}>
                  <TableCell className="is-mono">{impulse.orbitIndex}</TableCell>
                  <TableCell className="is-num">{impulse.timeDays.toFixed(1)}</TableCell>
                  <TableCell className="is-num">{impulse.dvMs.toFixed(2)}</TableCell>
                  <TableCell className="is-num">{fmt(impulse.preErrorKm, 1)}</TableCell>
                  <TableCell className="is-num">{fmt(impulse.postErrorKm, 1)}</TableCell>
                </TableRow>
              ))}
            </TableBody>
          </Table>
          {onInsertPatch && stationKeeping.impulses[0] && (
            <div className="console-actions">
              <button
                className="primary-btn"
                onClick={() =>
                  onInsertPatch(`AT T+02:00:00 BURN PROGRADE ${stationKeeping.impulses[0].dvMs.toFixed(2)} m/s;`)
                }
              >
                <Rocket size={11} /> PATCH FIRST SK BURN
              </button>
            </div>
          )}
          <div className="hint-note">
            LEAST-SQUARES VELOCITY CORRECTION FROM THE MONODROMY MATRIX · CLAMPED AT 5 M/S PER REV
          </div>
          <div className="hint-flex">
            <HowPopover
              title="Station-keeping"
              formula={'dx_T = Phi dx + A dv,  A = Phi_v\ndv = -(A^T A)^-1 A^T Phi dx'}
              steps={[
                'Linearize the one-revolution flow with the monodromy matrix Phi.',
                'Only the three velocity columns A can be commanded impulsively.',
                'Solve the normal equations for the least-squares correction dv.',
                'Apply at perilune, clamp to the propellant budget and repeat next rev.',
              ]}
            />
          </div>
        </Panel>
      )}
    </>
  );
}
