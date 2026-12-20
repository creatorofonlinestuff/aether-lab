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
import { Panel } from './Panel';

interface CislunarPanelProps {
  onInsertPatch?: (command: string) => void;
}

interface Bounds {
  minX: number;
  maxX: number;
  minY: number;
  maxY: number;
}

function boundsOf(orbit: HaloOrbit, tubes: ManifoldTube[]): Bounds {
  const points = [...orbit.points, ...tubes.flatMap((tube) => tube.polylines.flat())];
  const xs = points.map((point) => point[0]);
  const ys = points.map((point) => -point[2]);
  const minX = Math.min(...xs);
  const maxX = Math.max(...xs);
  const minY = Math.min(...ys);
  const maxY = Math.max(...ys);
  const padX = Math.max((maxX - minX) * 0.12, 1e-4);
  const padY = Math.max((maxY - minY) * 0.12, 1e-4);
  return { minX: minX - padX, maxX: maxX + padX, minY: minY - padY, maxY: maxY + padY };
}

function OrbitPlot({ orbit, tubes }: { orbit: HaloOrbit; tubes: ManifoldTube[] }) {
  const bounds = useMemo(() => boundsOf(orbit, tubes), [orbit, tubes]);
  const width = bounds.maxX - bounds.minX;
  const height = bounds.maxY - bounds.minY;
  const path = (points: [number, number, number][]): string =>
    points.map((point, index) => `${index === 0 ? 'M' : 'L'}${point[0].toFixed(6)},${(-point[2]).toFixed(6)}`).join(' ');
  const moonX = orbit.systemId === 'earth-moon' ? 1 - 0.0121505856 : 1 - 3.0034806e-6;
  const markerRadius = Math.max(Math.min(width, height) * 0.012, 1e-5);
  const fontSize = Math.min(width, height) * 0.045;
  return (
    <div className="cislunar-plot">
      <svg viewBox={`${bounds.minX} ${bounds.minY} ${width} ${height}`} preserveAspectRatio="xMidYMid meet" role="img" aria-label="Rotating-frame orbit and manifold tubes">
        <line x1={bounds.minX} x2={bounds.maxX} y1={0} y2={0} className="viz-axis" vectorEffect="non-scaling-stroke" />
        <line x1={orbit.initialState[0]} x2={orbit.initialState[0]} y1={bounds.minY} y2={bounds.maxY} className="viz-grid" vectorEffect="non-scaling-stroke" />
        {tubes.map((tube) =>
          tube.polylines.map((points, index) => (
            <path
              key={`${tube.kind}-${tube.branch}-${index}`}
              d={path(points)}
              fill="none"
              stroke={tube.kind === 'stable' ? '#63d6a3' : '#ff6b6b'}
              strokeOpacity={0.42}
              strokeWidth={0.7}
              vectorEffect="non-scaling-stroke"
            />
          )),
        )}
        <path d={path(orbit.points)} fill="none" stroke="#62d9ef" strokeWidth={1.6} vectorEffect="non-scaling-stroke" />
        <circle cx={moonX} cy={0} r={markerRadius} className="cislunar-primary" />
        <circle cx={orbit.initialState[0]} cy={0} r={markerRadius * 0.7} className="cislunar-point" />
        <text x={moonX} y={markerRadius * 4} textAnchor="middle" fontSize={fontSize} className="cislunar-label">
          {orbit.systemId === 'earth-moon' ? 'MOON' : 'EARTH'}
        </text>
        <text x={orbit.initialState[0]} y={-markerRadius * 3} textAnchor="middle" fontSize={fontSize} className="cislunar-label">
          {orbit.lpoint}
        </text>
      </svg>
      <div className="cislunar-legend">
        <span><i style={{ background: '#62d9ef' }} /> ORBIT</span>
        <span><i style={{ background: '#63d6a3' }} /> STABLE TUBE</span>
        <span><i style={{ background: '#ff6b6b' }} /> UNSTABLE TUBE</span>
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
        </Panel>
      )}
    </>
  );
}
