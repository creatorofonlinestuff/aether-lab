import { useMemo, useState } from 'react';
import { Rocket, Radar, Waypoints } from 'lucide-react';
import { cr3bpRhs, integrateDop853 } from '../sim/cr3bp';
import {
  circularReferenceVelocity,
  computePorkchop,
  designCislunarTransfer,
  type CislunarTransferRequest,
  type TransferSystem,
} from '../sim/cislunarTransfer';
import type { Cr3bpSystem, HaloOrbit } from '../sim/cislunar';
import { Badge } from './ui/badge';
import { Card, CardContent, CardDescription, CardHeader, CardTitle } from './ui/card';
import { SliderField } from './ui/slider-field';
import { Alert, AlertDescription, AlertTitle } from './ui/alert';

interface TransferPlannerPanelProps {
  system: Cr3bpSystem;
  orbit: HaloOrbit | null;
}

interface PeriluneState {
  state: number[];
  distanceKm: number;
}

function periluneOf(system: Cr3bpSystem, orbit: HaloOrbit): PeriluneState {
  const propagation = integrateDop853(cr3bpRhs(system.mu), orbit.initialState, 0, orbit.periodTU, {
    tolerance: 1e-12,
    maxStep: orbit.periodTU / 240,
    captureEvery: 1,
  });
  const moon = [1 - system.mu, 0, 0];
  let best = propagation.samples[0].y;
  let bestDistance = Infinity;
  for (const sample of propagation.samples) {
    const distance = Math.hypot(sample.y[0] - moon[0], sample.y[1] - moon[1], sample.y[2] - moon[2]);
    if (distance < bestDistance) {
      bestDistance = distance;
      best = sample.y;
    }
  }
  return { state: best.slice(0, 6), distanceKm: bestDistance * system.distanceKm };
}

const HEAT_LOW = [99, 214, 163];
const HEAT_HIGH = [255, 107, 107];

export function TransferPlannerPanel({ system, orbit }: TransferPlannerPanelProps) {
  const [tofTU, setTofTU] = useState(0.8);
  const transferSystem: TransferSystem = { mu: system.mu, distanceKm: system.distanceKm, timeUnitS: system.timeUnitS };
  const vUnitMs = (system.distanceKm / system.timeUnitS) * 1000;
  const leoRadius = (6378.137 + 300) / system.distanceKm;
  const departure = useMemo(() => [-system.mu - leoRadius, 0, 0] as [number, number, number], [system.mu, leoRadius]);

  const perilune = useMemo(() => (orbit ? periluneOf(system, orbit) : null), [system, orbit]);

  const baseRequest = useMemo<CislunarTransferRequest | null>(
    () =>
      perilune
        ? {
            system: transferSystem,
            departure,
            departureVelocity: circularReferenceVelocity(departure, transferSystem, false),
            target: [perilune.state[0], perilune.state[1], perilune.state[2]],
            targetVelocity: [perilune.state[3], perilune.state[4], perilune.state[5]],
            tofTU,
            prograde: true,
            segments: 4,
          }
        : null,
    [perilune, departure, transferSystem, tofTU],
  );

  const porkchop = useMemo(() => {
    if (!baseRequest || !orbit) return null;
    return computePorkchop(baseRequest, orbit.points, [0.5, 1.4], 12);
  }, [baseRequest, orbit]);

  const solution = useMemo(() => (baseRequest ? designCislunarTransfer(baseRequest) : null), [baseRequest]);

  const heat = useMemo(() => {
    if (!porkchop) return null;
    const finite = porkchop.values.flat().filter((value): value is number => value !== null && Number.isFinite(value));
    const min = Math.min(...finite);
    const max = Math.max(...finite);
    const cellWidth = 100 / porkchop.tofs.length;
    const cellHeight = 58 / porkchop.departures.length;
    const cells = porkchop.values.flatMap((row, rowIndex) =>
      row.map((value, columnIndex) => {
        if (value === null || !Number.isFinite(value)) return null;
        const ratio = max - min < 1e-12 ? 0 : (value - min) / (max - min);
        const color = `rgb(${Math.round(HEAT_LOW[0] + (HEAT_HIGH[0] - HEAT_LOW[0]) * ratio)},${Math.round(HEAT_LOW[1] + (HEAT_HIGH[1] - HEAT_LOW[1]) * ratio)},${Math.round(HEAT_LOW[2] + (HEAT_HIGH[2] - HEAT_LOW[2]) * ratio)})`;
        return { x: columnIndex * cellWidth, y: rowIndex * cellHeight, width: cellWidth, height: cellHeight, color, value };
      }),
    ).filter((cell): cell is NonNullable<typeof cell> => cell !== null);
    return { cells, min, max, cellWidth, cellHeight };
  }, [porkchop]);

  const trajectoryLayout = useMemo(() => {
    if (!solution || solution.trajectory.length === 0) return null;
    const points = solution.trajectory;
    const minX = Math.min(...points.map((point) => point[0]), -system.mu, 1 - system.mu);
    const maxX = Math.max(...points.map((point) => point[0]), -system.mu, 1 - system.mu);
    const minY = Math.min(...points.map((point) => point[1]), 0);
    const maxY = Math.max(...points.map((point) => point[1]), 0);
    const spanX = Math.max(maxX - minX, 1e-9);
    const spanY = Math.max(maxY - minY, 1e-9);
    const project = (point: number[]): [number, number] => [
      4 + ((point[0] - minX) / spanX) * 92,
      4 + ((point[1] - minY) / spanY) * 52,
    ];
    return {
      path: points.map((point) => project(point)).map(([x, y], index) => `${index === 0 ? 'M' : 'L'}${x.toFixed(2)},${y.toFixed(2)}`).join(' '),
      earth: project([-system.mu, 0, 0]),
      moon: project([1 - system.mu, 0, 0]),
      target: project([perilune!.state[0], perilune!.state[1], perilune!.state[2]]),
    };
  }, [solution, system.mu, perilune]);

  if (!orbit || !perilune) {
    return <div className="empty-note">CISLUNAR ORBIT UNAVAILABLE FOR TRANSFER DESIGN</div>;
  }

  return (
    <div className="gnc-grid">
      <Card className="gnc-span-2">
        <CardHeader>
          <CardTitle>
            <Rocket size={10} /> Two-impulse cislunar transfer · CR3BP multiple shooting
          </CardTitle>
          <CardDescription>
            Universal-variable Lambert seed in the Earth-centered inertial frame, corrected segment by segment with the CR3BP STM to rendezvous at NRHO perilune.
          </CardDescription>
        </CardHeader>
        <CardContent>
          <div className="hint-flex">
            <Badge variant={solution?.converged ? 'ok' : 'danger'}>{solution?.converged ? 'CONVERGED' : 'NOT CORRECTED'}</Badge>
            <Badge variant="outline">TOF {(tofTU * system.timeUnitS / 86400).toFixed(2)} d</Badge>
            <Badge variant="cyan">PERILUNE {(perilune.distanceKm - 1737.4).toFixed(0)} km ALT</Badge>
            <Badge variant={solution?.impactsMoon ? 'danger' : 'ok'}>{solution?.impactsMoon ? 'MOON IMPACT' : 'CLEAR OF MOON'}</Badge>
          </div>
          {solution ? (
            <>
              <div className="gnc-stat-row">
                <div className="gnc-stat is-amber">
                  <b>{(solution.departureDv * vUnitMs).toFixed(0)} m/s</b>
                  <span>DEPARTURE Δv</span>
                </div>
                <div className="gnc-stat is-amber">
                  <b>{(solution.arrivalDv * vUnitMs).toFixed(0)} m/s</b>
                  <span>ARRIVAL Δv</span>
                </div>
                <div className="gnc-stat is-ok">
                  <b>{(solution.totalDv * vUnitMs).toFixed(0)} m/s</b>
                  <span>TOTAL Δv</span>
                </div>
                <div className="gnc-stat">
                  <b>{solution.iterations}</b>
                  <span>CORRECTIONS</span>
                </div>
                <div className="gnc-stat">
                  <b>{solution.finalPositionErrorKm.toFixed(2)} km</b>
                  <span>MISS DISTANCE</span>
                </div>
                <div className="gnc-stat">
                  <b>{solution.minMoonDistanceKm.toFixed(0)} km</b>
                  <span>MIN MOON RANGE</span>
                </div>
              </div>
              {!solution.converged && (
                <Alert variant="warning">
                  <AlertTitle>Correction not converged</AlertTitle>
                  <AlertDescription>Try another time of flight; the Lambert seed is too far from the CR3BP geometry.</AlertDescription>
                </Alert>
              )}
              {solution.impactsMoon && (
                <Alert variant="critical">
                  <AlertTitle>Lunar impact trajectory</AlertTitle>
                  <AlertDescription>The transfer passes inside the Moon's radius. Adjust the departure phase or TOF.</AlertDescription>
                </Alert>
              )}
            </>
          ) : (
            <Alert variant="warning">
              <AlertTitle>No Lambert seed</AlertTitle>
              <AlertDescription>This geometry has no two-body solution for the selected time of flight.</AlertDescription>
            </Alert>
          )}
          <SliderField
            label="TIME OF FLIGHT"
            value={tofTU}
            min={0.5}
            max={1.4}
            step={0.02}
            unit="TU"
            format={(value) => `${((value * system.timeUnitS) / 86400).toFixed(2)} d`}
            onChange={setTofTU}
          />
        </CardContent>
      </Card>

      <Card>
        <CardHeader>
          <CardTitle>
            <Radar size={10} /> Porkchop · Lambert seed Δv
          </CardTitle>
          <CardDescription>Departure phase (rows) against time of flight (columns). Green is cheaper.</CardDescription>
        </CardHeader>
        <CardContent>
          {heat && porkchop ? (
            <>
              <svg viewBox="0 0 100 58" preserveAspectRatio="none" className="gnc-spark" role="img" aria-label="Porkchop delta-v heatmap" style={{ height: 96 }}>
                {heat.cells.map((cell, index) => (
                  <rect key={index} x={cell.x} y={cell.y} width={cell.width} height={cell.height} fill={cell.color} opacity={0.82} />
                ))}
                {porkchop.best && (
                  <rect
                    x={porkchop.best.tofIndex * heat.cellWidth}
                    y={porkchop.best.departureIndex * heat.cellHeight}
                    width={heat.cellWidth}
                    height={heat.cellHeight}
                    fill="none"
                    stroke="#f8f8f8"
                    strokeWidth={0.6}
                    vectorEffect="non-scaling-stroke"
                  />
                )}
              </svg>
              <div className="gnc-stat-row">
                <div className="gnc-stat is-ok">
                  <b>{(heat.min * vUnitMs).toFixed(0)} m/s</b>
                  <span>BEST SEED Δv</span>
                </div>
                <div className="gnc-stat">
                  <b>{(heat.max * vUnitMs).toFixed(0)} m/s</b>
                  <span>WORST SEED Δv</span>
                </div>
                <div className="gnc-stat is-amber">
                  <b>{porkchop.best ? porkchop.tofs[porkchop.best.tofIndex].toFixed(3) : '--'}</b>
                  <span>BEST TOF TU</span>
                </div>
              </div>
            </>
          ) : (
            <div className="hint-note">PORKCHOP UNAVAILABLE</div>
          )}
        </CardContent>
      </Card>

      <Card>
        <CardHeader>
          <CardTitle>
            <Waypoints size={10} /> Corrected ground path
          </CardTitle>
          <CardDescription>Earth-Moon rotating frame, X-Y projection.</CardDescription>
        </CardHeader>
        <CardContent>
          {trajectoryLayout ? (
            <svg viewBox="0 0 100 60" className="gnc-spark" preserveAspectRatio="none" role="img" aria-label="Transfer trajectory in the rotating frame">
              <path d={trajectoryLayout.path} fill="none" stroke="#62d9ef" strokeWidth={1} vectorEffect="non-scaling-stroke" />
              <circle cx={trajectoryLayout.earth[0]} cy={trajectoryLayout.earth[1]} r={1.2} fill="#6fa8ff" />
              <circle cx={trajectoryLayout.moon[0]} cy={trajectoryLayout.moon[1]} r={1} fill="#d8d8d8" />
              <circle cx={trajectoryLayout.target[0]} cy={trajectoryLayout.target[1]} r={1.4} fill="#f5b453" />
            </svg>
          ) : (
            <div className="hint-note">NO CORRECTED TRAJECTORY</div>
          )}
          <div className="hint-note">EARTH · MOON · TARGET NRHO PERILUNE (AMBER) · SEGMENTS RE-LINEARIZED EVERY QUARTER ARC</div>
        </CardContent>
      </Card>
    </div>
  );
}
