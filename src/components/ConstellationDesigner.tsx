import { useMemo, useState } from 'react';
import { RefreshCw, Satellite, ShieldAlert } from 'lucide-react';
import { GROUND_STATIONS } from '../sim/groundStations';
import {
  buildWalkerConstellation,
  coverageCone,
  summarizeConstellation,
  walkerNotation,
  type WalkerSpec,
} from '../sim/constellationDesigner';
import { simulateCascade } from '../sim/kessler';
import { elementsAtTime, stateFromElements } from '../sim/orbit';
import type { MissionWorld, Snapshot } from '../sim/world';
import { Badge } from './ui/badge';
import { SliderField } from './ui/slider-field';
import { Switch } from './ui/switch';
import { Table, TableBody, TableCell, TableHead, TableHeader, TableRow } from './ui/table';
import { Tabs, TabsContent, TabsList, TabsTrigger } from './ui/tabs';
import { SvgPlot } from './viz/SvgPlot';
import { Panel } from './Panel';

interface ConstellationDesignerProps {
  world: MissionWorld;
  snapshot: Snapshot;
}

const DEFAULT_SPEC: WalkerSpec = {
  inclinationDeg: 53,
  totalSats: 120,
  planes: 6,
  phaseFactor: 2,
  altitudeKm: 550,
};

const AMBER = '#f5b453';
const RED = '#ff6b6b';

export function ConstellationDesigner({ world, snapshot }: ConstellationDesignerProps) {
  const [spec, setSpec] = useState<WalkerSpec>(DEFAULT_SPEC);
  const [minElevation, setMinElevation] = useState(10);
  const [maxRange, setMaxRange] = useState(4200);
  const [cascadeOn, setCascadeOn] = useState(snapshot.kesslerCascade);
  const [loaded, setLoaded] = useState(false);

  const sats = useMemo(() => buildWalkerConstellation(spec), [spec]);
  const cone = useMemo(() => coverageCone(spec.altitudeKm, minElevation), [spec.altitudeKm, minElevation]);
  const summary = useMemo(
    () => summarizeConstellation(spec, sats, GROUND_STATIONS, 0, maxRange, minElevation),
    [spec, sats, maxRange, minElevation],
  );
  const cascade = useMemo(() => {
    if (!cascadeOn || sats.length === 0) return null;
    const parentEl = elementsAtTime(sats[0].orbit, 0);
    const parent = stateFromElements(parentEl);
    return simulateCascade(
      { id: sats[0].id, r: parent.r, v: parent.v },
      sats.slice(1, 9).map((sat) => ({ id: sat.id, orbit: sat.orbit })),
      0,
      { fragments: 700, seed: 2027, horizonS: 5400, steps: 54, thresholdKm: 30, leadTimeS: 600 },
    );
  }, [cascadeOn, sats]);

  const patch = (next: Partial<WalkerSpec>) =>
    setSpec((current) => {
      const merged = { ...current, ...next };
      merged.phaseFactor = Math.min(merged.phaseFactor, Math.max(0, merged.planes - 1));
      return merged;
    });

  const toggleCascade = (enabled: boolean) => {
    setCascadeOn(enabled);
    world.setKesslerCascade(enabled);
  };

  const loadIntoScene = () => {
    world.loadConstellation(sats, walkerNotation(spec));
    setLoaded(true);
    window.setTimeout(() => setLoaded(false), 1600);
  };

  return (
    <Tabs defaultValue="builder">
      <TabsList>
        <TabsTrigger value="builder">BUILDER</TabsTrigger>
        <TabsTrigger value="coverage">COVERAGE</TabsTrigger>
        <TabsTrigger value="links">CROSSLINKS</TabsTrigger>
        <TabsTrigger value="cascade">KESSLER</TabsTrigger>
      </TabsList>

      <TabsContent value="builder">
        <Panel title="Walker-Delta Shell" meta={walkerNotation(spec)}>
          <div className="designer-sliders">
            <SliderField label="INCLINATION" value={spec.inclinationDeg} min={0} max={100} step={0.5} unit="deg" onChange={(value) => patch({ inclinationDeg: value })} />
            <SliderField label="TOTAL SATS" value={spec.totalSats} min={12} max={240} step={12} unit="sats" onChange={(value) => patch({ totalSats: value })} />
            <SliderField label="PLANES P" value={spec.planes} min={1} max={12} step={1} unit="planes" onChange={(value) => patch({ planes: value })} />
            <SliderField label="PHASE F" value={spec.phaseFactor} min={0} max={Math.max(1, spec.planes - 1)} step={1} unit="F" onChange={(value) => patch({ phaseFactor: value })} />
            <SliderField label="ALTITUDE" value={spec.altitudeKm} min={300} max={1400} step={10} unit="km" onChange={(value) => patch({ altitudeKm: value })} />
          </div>
          <div className="stat-grid">
            <div className="stat-cell"><span className="stat-value">{summary.count}</span><span className="stat-label">SATELLITES</span></div>
            <div className="stat-cell"><span className="stat-value">{summary.perPlane}</span><span className="stat-label">PER PLANE</span></div>
            <div className="stat-cell"><span className="stat-value">{summary.periodMin.toFixed(0)}</span><span className="stat-label">PERIOD MIN</span></div>
            <div className="stat-cell"><span className="stat-value">{summary.crosslinks}</span><span className="stat-label">ISL EDGES</span></div>
          </div>
          <div className="console-actions">
            <button className="primary-btn" onClick={loadIntoScene}>
              <Satellite size={11} /> {loaded ? 'LOADED' : 'LOAD INTO SCENE'}
            </button>
            <button className="ghost-btn" onClick={() => setSpec(DEFAULT_SPEC)}>
              <RefreshCw size={11} /> RESET
            </button>
          </div>
          <div className="hint-note">
            i : T / P / F · RAAN SPACING 360/P · INTER-PLANE PHASE F·360/T · LOADING REPLACES THE LIVE SHELL
          </div>
        </Panel>
      </TabsContent>

      <TabsContent value="coverage">
        <Panel title="Ground-Station Coverage" meta={`${summary.stationAccess.reduce((sum, entry) => sum + entry.visible, 0)} ACCESSES`}>
          <SliderField label="MIN ELEVATION MASK" value={minElevation} min={0} max={45} step={1} unit="deg" onChange={setMinElevation} />
          <div className="stat-grid">
            <div className="stat-cell"><span className="stat-value">{cone.centralAngleDeg.toFixed(1)}°</span><span className="stat-label">CENTRAL ANGLE</span></div>
            <div className="stat-cell"><span className="stat-value">{cone.footprintRadiusKm.toFixed(0)}</span><span className="stat-label">RADIUS KM</span></div>
            <div className="stat-cell"><span className="stat-value">{cone.footprintAreaMkm2.toFixed(1)}</span><span className="stat-label">AREA MKM²</span></div>
            <div className="stat-cell"><span className="stat-value">{summary.stationAccess.filter((entry) => entry.visible > 0).length}/{summary.stationAccess.length}</span><span className="stat-label">STATIONS UP</span></div>
          </div>
          <Table>
            <TableHeader>
              <TableRow>
                <TableHead>STATION</TableHead>
                <TableHead className="is-num">IN VIEW</TableHead>
                <TableHead className="is-num">BEST EL</TableHead>
                <TableHead className="is-num">NEAREST</TableHead>
              </TableRow>
            </TableHeader>
            <TableBody>
              {summary.stationAccess.map((entry) => (
                <TableRow key={entry.stationId}>
                  <TableCell className="is-mono">{entry.stationName}</TableCell>
                  <TableCell className="is-num">{entry.visible}</TableCell>
                  <TableCell className="is-num">{entry.bestElevationDeg.toFixed(1)}°</TableCell>
                  <TableCell className="is-num">{entry.nearestKm.toFixed(0)} km</TableCell>
                </TableRow>
              ))}
            </TableBody>
          </Table>
          <div className="hint-flex">
            <Badge variant="cyan">ψ = {cone.centralAngleDeg.toFixed(2)}°</Badge>
            <Badge variant="outline">CONE @ {(spec.altitudeKm + 6378).toFixed(0)} km</Badge>
          </div>
        </Panel>
      </TabsContent>

      <TabsContent value="links">
        <Panel title="Laser Crosslink Graph" meta={`${summary.crosslinks} EDGES`}>
          <SliderField label="MAX ISL RANGE" value={maxRange} min={1500} max={12000} step={100} unit="km" onChange={setMaxRange} />
          <div className="stat-grid">
            <div className="stat-cell"><span className="stat-value">{summary.crosslinks}</span><span className="stat-label">OPTICAL LINKS</span></div>
            <div className="stat-cell"><span className="stat-value">{summary.meanLinkKm.toFixed(0)}</span><span className="stat-label">MEAN RANGE KM</span></div>
            <div className="stat-cell"><span className="stat-value">{((summary.meanLinkKm / 299792.458) * 1000).toFixed(1)}</span><span className="stat-label">MEAN LATENCY MS</span></div>
            <div className="stat-cell"><span className="stat-value">{((2 * summary.crosslinks) / Math.max(1, summary.count)).toFixed(1)}</span><span className="stat-label">DEGREE AVG</span></div>
          </div>
          <div className="hint-note">EDGES ARE RANGE-GATED AND EARTH-OCCULTED · SEGMENT-SPHERE TEST AT 6458 km</div>
        </Panel>
      </TabsContent>

      <TabsContent value="cascade">
        <Panel title="Kessler Cascade" meta={cascadeOn ? 'ARMED' : 'STANDBY'}>
          <div className="toggle-row">
            <span>
              <b>CASCADE SCREENING</b>
              <small>Fragment the lead satellite and propagate the cloud against the first eight guards.</small>
            </span>
            <Switch checked={cascadeOn} onCheckedChange={toggleCascade} aria-label="Toggle Kessler cascade" />
          </div>
          {cascade ? (
            <>
              <div className="stat-grid kessler-panel">
                <div className="stat-cell"><span className="stat-value">{cascade.fragments}</span><span className="stat-label">FRAGMENTS</span></div>
                <div className="stat-cell"><span className="stat-value">{cascade.conjunctions}</span><span className="stat-label">CONJUNCTIONS</span></div>
                <div className="stat-cell"><span className="stat-value">{cascade.burns}</span><span className="stat-label">AVOID BURNS</span></div>
                <div className="stat-cell"><span className="stat-value">{cascade.totalDvMs.toFixed(1)}</span><span className="stat-label">TOTAL Δv M/S</span></div>
              </div>
              <SvgPlot
                height={100}
                yLabel="CUMULATIVE AVOIDANCE Δv"
                series={[
                  { data: cascade.timeline.map((sample) => sample.cumulativeDvMs), color: RED, label: 'Δv m/s', width: 1.6 },
                  { data: cascade.timeline.map((sample) => sample.conjunctions), color: AMBER, label: 'CONJ', width: 1.2 },
                ]}
              />
              <div className="console-actions">
                <button className="danger-btn" onClick={() => world.injectBreakup()}>
                  <ShieldAlert size={11} /> INJECT BREAKUP INTO SCENE
                </button>
              </div>
            </>
          ) : (
            <div className="empty-note">ENABLE THE CASCADE TO SCREEN 700 FRAGMENTS OVER 90 MINUTES</div>
          )}
          <div className="hint-note">AVOIDANCE BURN = RADIAL MINIMUM-NORM CORRECTION OVER A 600 s LEAD TIME</div>
        </Panel>
      </TabsContent>
    </Tabs>
  );
}
