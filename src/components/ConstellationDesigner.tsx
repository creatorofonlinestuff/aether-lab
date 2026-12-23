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
import type { MissionSat } from '../sim/constellations';
import { CELESTRAK_GROUPS, fetchCelestrakGroup, type CelestrakGroup, type TleFeedResult } from '../data/celestrak';
import { applyAvoidanceBurn, makeKeplerPropagator, makePropagator, makeSgp4Propagator, optimizeCam, pairTca, planRendezvous, screenConjunctions, type CamOption, type ConjunctionEvent, type ConjunctionObject, type RendezvousOption } from '../sim/conjunction';
import { exportCdmKvn, exportOemKvn, formatOemEpoch, type OemMessage } from '../export/ccsds';
import { downloadText } from '../ui/download';
import type { MissionWorld, Snapshot } from '../sim/world';
import { Badge } from './ui/badge';
import { SliderField } from './ui/slider-field';
import { Switch } from './ui/switch';
import { Table, TableBody, TableCell, TableHead, TableHeader, TableRow } from './ui/table';
import { Tabs, TabsContent, TabsList, TabsTrigger } from './ui/tabs';
import { SvgPlot } from './viz/SvgPlot';
import { HowPopover } from './viz/HowPopover';
import { Panel } from './Panel';
import { Rtn3DView } from './Rtn3DView';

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

/** B-plane encounter diagram: miss vector, combined 1σ/3σ ellipse and HBR disk. */
function BPlanePlot({ event }: { event: ConjunctionEvent }) {
  const { bPlane } = event;
  const size = 220;
  const center = size / 2;
  const extent = Math.max(
    bPlane.majorSigmaKm * 3,
    bPlane.minorSigmaKm * 3,
    bPlane.hardBodyKm * 2,
    Math.hypot(bPlane.xiKm, bPlane.zetaKm) * 1.15,
    1e-3,
  );
  const scale = (size * 0.42) / extent;
  const missX = center + bPlane.xiKm * scale;
  const missY = center - bPlane.zetaKm * scale;
  const rotation = (-bPlane.angleRad * 180) / Math.PI;
  return (
    <div className="cislunar-plot">
      <svg className="descent-plot" viewBox={`0 0 ${size} ${size}`} role="img" aria-label="B-plane encounter diagram with miss vector, covariance ellipse and hard-body radius">
        {[0.25, 0.5, 0.75].map((fraction) => (
          <g key={fraction}>
            <line x1={size * fraction} x2={size * fraction} y1={8} y2={size - 8} className="viz-grid" />
            <line x1={8} x2={size - 8} y1={size * fraction} y2={size * fraction} className="viz-grid" />
          </g>
        ))}
        <line x1={8} x2={size - 8} y1={center} y2={center} className="viz-axis" />
        <line x1={center} x2={center} y1={8} y2={size - 8} className="viz-axis" />
        <circle cx={center} cy={center} r={Math.max(1.5, bPlane.hardBodyKm * scale)} fill="rgba(255,107,107,0.35)" stroke={RED} strokeWidth={1} />
        <ellipse cx={center} cy={center} rx={Math.max(1, bPlane.majorSigmaKm * 3 * scale)} ry={Math.max(0.7, bPlane.minorSigmaKm * 3 * scale)} transform={`rotate(${rotation.toFixed(2)} ${center} ${center})`} fill="rgba(98,217,239,0.06)" stroke="#62d9ef" strokeWidth={0.9} strokeDasharray="3 2" />
        <ellipse cx={center} cy={center} rx={Math.max(0.7, bPlane.majorSigmaKm * scale)} ry={Math.max(0.4, bPlane.minorSigmaKm * scale)} transform={`rotate(${rotation.toFixed(2)} ${center} ${center})`} fill="rgba(98,217,239,0.14)" stroke="#62d9ef" strokeWidth={1.1} />
        <line x1={center} y1={center} x2={missX} y2={missY} stroke={AMBER} strokeWidth={1.2} />
        <circle cx={missX} cy={missY} r={2.6} fill={AMBER} />
        <text x={missX + 5} y={missY - 4} className="cislunar-label" fontSize={6}>MISS</text>
        <text x={size - 34} y={center - 4} className="cislunar-label" fontSize={6}>ξ</text>
        <text x={center + 4} y={14} className="cislunar-label" fontSize={6}>ζ</text>
      </svg>
      <div className="cislunar-legend">
        <span><i style={{ background: '#62d9ef' }} /> 1σ / 3σ</span>
        <span><i style={{ background: RED }} /> HBR</span>
        <span><i style={{ background: AMBER }} /> MISS</span>
        <span>Pc {bPlane.probability.toExponential(2)}</span>
      </div>
    </div>
  );
}

export function ConstellationDesigner({ world, snapshot }: ConstellationDesignerProps) {
  const [spec, setSpec] = useState<WalkerSpec>(DEFAULT_SPEC);
  const [minElevation, setMinElevation] = useState(10);
  const [maxRange, setMaxRange] = useState(4200);
  const [cascadeOn, setCascadeOn] = useState(snapshot.kesslerCascade);
  const [loaded, setLoaded] = useState(false);
  const [tleGroup, setTleGroup] = useState<CelestrakGroup>('stations');
  const [feed, setFeed] = useState<TleFeedResult | null>(null);
  const [feedLoading, setFeedLoading] = useState(false);
  const [events, setEvents] = useState<ConjunctionEvent[] | null>(null);
  const [screening, setScreening] = useState(false);
  const [selectedEvent, setSelectedEvent] = useState<ConjunctionEvent | null>(null);
  const [burnDeltaVMps, setBurnDeltaVMps] = useState(2);
  const [burnDirection, setBurnDirection] = useState<'in-track' | 'radial' | 'cross-track'>('in-track');
  const [burnResult, setBurnResult] = useState<{ beforeKm: number; afterKm: number; propellantKg: number } | null>(null);
  const [camOptions, setCamOptions] = useState<CamOption[] | null>(null);
  const [rendezvousOptions, setRendezvousOptions] = useState<RendezvousOption[] | null>(null);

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

  const conjunctionObjects = useMemo<ConjunctionObject[]>(() => {
    if (feed && feed.sats.length > 1) {
      return feed.sats.slice(0, 60).map((tle, index) => ({
        id: `TLE-${tle.noradId}-${index}`,
        name: tle.name,
        orbit: tle.orbit,
        massKg: 800,
        ispS: 300,
      }));
    }
    return sats.slice(0, 60).map((sat) => ({ id: sat.id, name: sat.name, orbit: sat.orbit, massKg: sat.massKg, ispS: 300 }));
  }, [feed, sats]);

  const runScreening = () => {
    setScreening(true);
    setBurnResult(null);
    try {
      setEvents(
        screenConjunctions(conjunctionObjects, {
          horizonS: 5400,
          samples: 120,
          thresholdKm: 5,
          hardBodyKm: 0.01,
          positionSigmaKm: 0.5,
        }),
      );
    } finally {
      setScreening(false);
    }
  };

  const planBurn = () => {
    if (!selectedEvent) return;
    const primary = conjunctionObjects.find((object) => object.id === selectedEvent.primaryId);
    const secondary = conjunctionObjects.find((object) => object.id === selectedEvent.secondaryId);
    if (!primary?.orbit || !secondary?.orbit) return;
    const burn = applyAvoidanceBurn(
      primary.orbit,
      selectedEvent.tcaS,
      burnDeltaVMps / 1000,
      burnDirection,
      primary.massKg ?? 1200,
      primary.ispS ?? 300,
    );
    const after = pairTca(burn.orbit, secondary.orbit, Math.max(0, selectedEvent.tcaS - 900), selectedEvent.tcaS + 900);
    setBurnResult({ beforeKm: selectedEvent.missKm, afterKm: after.missKm, propellantKg: burn.propellantKg });
  };

  const planOptimalCam = () => {
    if (!selectedEvent) return;
    const primary = conjunctionObjects.find((object) => object.id === selectedEvent.primaryId);
    const secondary = conjunctionObjects.find((object) => object.id === selectedEvent.secondaryId);
    if (!primary?.orbit || !secondary?.orbit) return;
    setCamOptions(
      optimizeCam(primary.orbit, secondary.orbit, selectedEvent.tcaS, {
        targetMissKm: 5,
        massKg: primary.massKg ?? 1200,
        ispS: primary.ispS ?? 300,
      }),
    );
  };

  const planRendezvousOptions = () => {
    if (!selectedEvent) return;
    const primary = conjunctionObjects.find((object) => object.id === selectedEvent.primaryId);
    const secondary = conjunctionObjects.find((object) => object.id === selectedEvent.secondaryId);
    if (!primary?.orbit || !secondary?.orbit) return;
    setRendezvousOptions(planRendezvous(primary.orbit, secondary.orbit, 0, 3600));
  };

  const exportSelectedOem = () => {
    if (!selectedEvent) return;
    const primary = conjunctionObjects.find((object) => object.id === selectedEvent.primaryId);
    if (!primary) return;
    const propagator = primary.line1 && primary.line2
      ? makeSgp4Propagator(primary.line1, primary.line2)
      : primary.orbit
        ? makeKeplerPropagator(primary.orbit)
        : null;
    if (!propagator) return;
    const epochMs = Date.UTC(2026, 11, 23, 0, 0, 0);
    const states = Array.from({ length: 91 }, (_, index) => {
      const timeS = index * 60;
      const state = propagator(timeS);
      return {
        epoch: formatOemEpoch(new Date(epochMs + timeS * 1000)),
        positionKm: state.r,
        velocityKmS: state.v,
      };
    });
    const message: OemMessage = {
      version: '2.0',
      creationDate: formatOemEpoch(new Date()),
      originator: 'AETHERLAB',
      metadata: {
        objectName: primary.name,
        objectId: primary.id,
        centerName: 'EARTH',
        refFrame: 'EME2000',
        timeSystem: 'UTC',
        startTime: states[0].epoch,
        stopTime: states[states.length - 1].epoch,
      },
      states,
    };
    downloadText(`AETHERLAB-OEM-${primary.id.replace(/[^A-Za-z0-9]+/g, '-')}.oem`, exportOemKvn(message));
  };

  const exportSelectedCdm = () => {
    if (!selectedEvent) return;
    const epochMs = Date.UTC(2026, 11, 23, 0, 0, 0);
    const cdm = exportCdmKvn({
      creationDate: formatOemEpoch(new Date()),
      originator: 'AETHERLAB',
      messageId: `CDM-${selectedEvent.primaryId}-${selectedEvent.secondaryId}`,
      tca: formatOemEpoch(new Date(epochMs + selectedEvent.tcaS * 1000)),
      missDistanceM: selectedEvent.missKm * 1000,
      relativeSpeedMS: selectedEvent.relativeVelocityKmS * 1000,
      collisionProbability: selectedEvent.probability,
      hardBodyRadiusM: selectedEvent.hardBodyKm * 1000,
      primary: { designator: selectedEvent.primaryId, name: selectedEvent.primaryName },
      secondary: { designator: selectedEvent.secondaryId, name: selectedEvent.secondaryName },
    });
    downloadText(`AETHERLAB-CDM-${selectedEvent.primaryId}-${selectedEvent.secondaryId}.cdm`, cdm);
  };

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

  const loadTleFeed = async () => {
    setFeedLoading(true);
    try {
      setFeed(await fetchCelestrakGroup(tleGroup));
    } finally {
      setFeedLoading(false);
    }
  };

  const loadTleIntoScene = () => {
    if (!feed || feed.sats.length === 0) return;
    const liveSats: MissionSat[] = feed.sats.slice(0, 80).map((tle, index) => ({
      id: `TLE-${tle.noradId}-${index}`,
      name: tle.name,
      kind: 'leo',
      color: feed.source === 'live' ? '#62d9ef' : '#f5b453',
      orbit: tle.orbit,
      massKg: 800,
      alive: true,
    }));
    world.loadConstellation(liveSats, `CELESTRAK ${feed.group.toUpperCase()} · ${feed.source.toUpperCase()}`);
  };

  return (
    <Tabs defaultValue="builder">
      <TabsList>
        <TabsTrigger value="builder">BUILDER</TabsTrigger>
        <TabsTrigger value="coverage">COVERAGE</TabsTrigger>
        <TabsTrigger value="links">CROSSLINKS</TabsTrigger>
        <TabsTrigger value="cascade">KESSLER</TabsTrigger>
        <TabsTrigger value="conjunction">CONJUNCTION</TabsTrigger>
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
          <div className="hint-flex">
            <HowPopover
              title="Walker-Delta shell"
              formula={'Omega_p = 360 deg * p / P\nM(p,s) = 360 deg * s / (T/P) + 360 deg * F * p / T'}
              steps={[
                'Spread P planes evenly around the equator: RAAN = p * 360/P.',
                'Fill each plane with T/P satellites at 360/(T/P) spacing.',
                'Offset adjacent planes by F * 360/T to set the relative phasing.',
                'Altitude fixes the semi-major axis a = R + h and the period 2pi sqrt(a^3/mu).',
              ]}
            />
          </div>
        </Panel>

        <Panel title="CelesTrak GP Feed" meta={feed ? `${feed.source.toUpperCase()} · ${feed.sats.length} TLE` : 'LIVE / CACHED'}>
          <div className="site-selector" role="group" aria-label="CelesTrak satellite group">
            {CELESTRAK_GROUPS.map((group) => (
              <button
                key={group}
                type="button"
                className={`site-chip${tleGroup === group ? ' active' : ''}`}
                onClick={() => setTleGroup(group)}
              >
                {group.toUpperCase()}
              </button>
            ))}
          </div>
          <div className="stat-grid">
            <div className="stat-cell"><span className="stat-value">{feed ? feed.sats.length : '--'}</span><span className="stat-label">TLE OBJECTS</span></div>
            <div className="stat-cell"><span className="stat-value">{feed ? feed.source.toUpperCase() : 'IDLE'}</span><span className="stat-label">SOURCE</span></div>
            <div className="stat-cell"><span className="stat-value">{feed ? new Date(feed.fetchedAt).toLocaleTimeString() : '--'}</span><span className="stat-label">FETCHED</span></div>
          </div>
          {feed?.error && (
            <div className="hint-note">LIVE FEED UNAVAILABLE ({feed.error}) · CACHED SNAPSHOT IN USE</div>
          )}
          <div className="console-actions">
            <button className="primary-btn" onClick={() => void loadTleFeed()} disabled={feedLoading}>
              <RefreshCw size={11} /> {feedLoading ? 'FETCHING…' : 'FETCH GP FEED'}
            </button>
            <button className="ghost-btn" onClick={loadTleIntoScene} disabled={!feed}>
              <Satellite size={11} /> LOAD INTO SCENE
            </button>
          </div>
          <div className="hint-note">
            CELESTRAK.ORG GP TLE → MEAN ELEMENTS → MISSION SHELL · CORS/OFFLINE FALLS BACK TO THE CACHED SNAPSHOT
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
          <div className="hint-flex">
            <HowPopover
              title="Coverage cone"
              formula={'psi = acos(R cos(eps) / r) - eps\nA = 2 pi R^2 (1 - cos(psi))'}
              steps={[
                'The station sees the satellite when the elevation angle is at least the mask eps.',
                'Geometry of the Earth-satellite-station triangle gives the central angle psi.',
                'The spherical cap area follows from psi and the Earth radius.',
                'Station access counts every satellite above the mask at the current epoch.',
              ]}
            />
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
          <div className="hint-flex">
            <HowPopover
              title="Laser crosslinks"
              formula={'link  iff  |r_b - r_a| <= range  and  dist(segment, 0) > R_atm\nlatency = |r_b - r_a| / c'}
              steps={[
                'Project the Earth centre onto the a-b segment and clamp to the endpoints.',
                'If the closest approach is inside the atmosphere shell, the laser is occulted.',
                'Surviving edges are weighted by the speed-of-light one-way latency.',
              ]}
            />
          </div>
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
          <div className="hint-flex">
            <HowPopover
              title="Cascade screening"
              formula={'fragments ~ N(momentum-conserving impulses)\ndv = max(0, d_target - d_miss) / t_go\nm_prop = m (1 - exp(-dv / (Isp g0)))'}
              steps={[
                'A hypervelocity breakup generates fragments with zero-mean velocity impulses.',
                'Each fragment is propagated as a two-body orbit against the protected satellites.',
                'Pairs closer than the screening threshold are counted once and receive a burn.',
                'The radial burn grows the miss distance over the lead time; propellant follows Tsiolkovsky.',
              ]}
            />
          </div>
        </Panel>
      </TabsContent>

      <TabsContent value="conjunction">
        <Panel title="Conjunction Screening" meta={`${conjunctionObjects.length} OBJECTS · ${feed ? feed.source.toUpperCase() : 'WALKER SHELL'}`}>
          <div className="console-actions">
            <button className="primary-btn" onClick={runScreening} disabled={screening || conjunctionObjects.length < 2}>
              <ShieldAlert size={11} /> {screening ? 'SCREENING…' : 'SCREEN 90 MIN · < 5 KM'}
            </button>
            <button className="ghost-btn" onClick={() => { setEvents(null); setSelectedEvent(null); setBurnResult(null); }}>CLEAR</button>
          </div>
          <div className="hint-note">
            TWO-STAGE KEPLER + J2 SCREENING · GOLDEN-SECTION TCA · 2D ISOTROPIC GAUSSIAN Pc (σ = 0.5 KM, HBR = 10 M)
          </div>
          {events && events.length === 0 && <div className="hint-note">NO CLOSE APPROACHES UNDER 5 KM IN THE NEXT 90 MIN</div>}
          {events && events.length > 0 && (
            <Table>
              <TableHeader>
                <TableRow>
                  <TableHead>PAIR</TableHead>
                  <TableHead className="is-num">TCA</TableHead>
                  <TableHead className="is-num">MISS KM</TableHead>
                  <TableHead className="is-num">REL KM/S</TableHead>
                  <TableHead className="is-num">Pc</TableHead>
                  <TableHead />
                </TableRow>
              </TableHeader>
              <TableBody>
                {events.slice(0, 12).map((event, index) => (
                  <TableRow key={`${event.primaryId}-${event.secondaryId}-${index}`}>
                    <TableCell className="is-mono">{event.primaryName.slice(0, 10)} / {event.secondaryName.slice(0, 10)}</TableCell>
                    <TableCell className="is-num">T+{event.tcaS.toFixed(0)}s</TableCell>
                    <TableCell className="is-num">{event.missKm.toFixed(3)}</TableCell>
                    <TableCell className="is-num">{event.relativeVelocityKmS.toFixed(2)}</TableCell>
                    <TableCell className="is-num">{event.probability.toExponential(1)}</TableCell>
                    <TableCell>
                      <button className="ghost-btn" onClick={() => { setSelectedEvent(event); setBurnResult(null); }}>PLAN BURN</button>
                    </TableCell>
                  </TableRow>
                ))}
              </TableBody>
            </Table>
          )}
        </Panel>

        {selectedEvent && (
          <Panel title="Avoidance Burn Planner" meta={`${selectedEvent.primaryName.slice(0, 12)} → ${selectedEvent.secondaryName.slice(0, 12)}`}>
            <div className="designer-sliders">
              <SliderField label="Δv" value={burnDeltaVMps} min={0.1} max={20} step={0.1} unit="m/s" onChange={setBurnDeltaVMps} />
            </div>
            <div className="site-selector" role="group" aria-label="Burn direction">
              {(['in-track', 'radial', 'cross-track'] as const).map((direction) => (
                <button
                  key={direction}
                  type="button"
                  className={`site-chip${burnDirection === direction ? ' active' : ''}`}
                  onClick={() => setBurnDirection(direction)}
                >
                  {direction.toUpperCase()}
                </button>
              ))}
            </div>
            <div className="console-actions">
              <button className="primary-btn" onClick={planBurn}>APPLY IMPULSE &amp; RESCREEN PAIR</button>
            </div>
            {burnResult && (
              <div className="stat-grid">
                <div className="stat-cell"><span className="stat-value">{burnResult.beforeKm.toFixed(3)}</span><span className="stat-label">BEFORE KM</span></div>
                <div className="stat-cell"><span className="stat-value">{burnResult.afterKm.toFixed(3)}</span><span className="stat-label">AFTER KM</span></div>
                <div className="stat-cell"><span className="stat-value">{burnResult.propellantKg.toFixed(2)}</span><span className="stat-label">PROP KG</span></div>
                <div className="stat-cell"><span className="stat-value">{burnDeltaVMps.toFixed(1)}</span><span className="stat-label">Δv M/S</span></div>
              </div>
            )}
            <BPlanePlot event={selectedEvent} />
            <Rtn3DView
              event={selectedEvent}
              primary={(() => {
                const object = conjunctionObjects.find((entry) => entry.id === selectedEvent.primaryId);
                return object ? makePropagator(object) : null;
              })()}
              secondary={(() => {
                const object = conjunctionObjects.find((entry) => entry.id === selectedEvent.secondaryId);
                return object ? makePropagator(object) : null;
              })()}
              postBurnMissKm={burnResult?.afterKm}
            />
            <div className="console-actions">
              <button className="ghost-btn" onClick={planOptimalCam}>OPTIMAL CAM</button>
              <button className="ghost-btn" onClick={planRendezvousOptions}>LAMBERT RENDEZVOUS</button>
              <button className="ghost-btn" onClick={exportSelectedOem}>EXPORT OEM</button>
              <button className="ghost-btn" onClick={exportSelectedCdm}>EXPORT CDM</button>
            </div>
            {camOptions && camOptions.length > 0 && (
              <div className="hint-note">
                MIN-Δv CAM · {camOptions.slice(0, 3).map((option) => `${option.direction.toUpperCase()} @ T${option.burnTimeS.toFixed(0)}s · Δv ${(option.deltaVKmS * 1000).toFixed(1)} m/s · miss ${option.missKm.toFixed(2)} km · ${option.propellantKg.toFixed(2)} kg`).join('  |  ')}
              </div>
            )}
            {camOptions && camOptions.length === 0 && <div className="hint-note">NO CAM UNDER 50 M/S REACHES THE 5 KM TARGET</div>}
            {rendezvousOptions && rendezvousOptions.length > 0 && (
              <div className="hint-note">
                LAMBERT RENDEZVOUS · {rendezvousOptions.slice(0, 3).map((option) => `N${option.revolutions}${option.branch[0].toUpperCase()} · Δv ${(option.totalDeltaVKmS * 1000).toFixed(0)} m/s · ${(option.transferTimeS / 60).toFixed(0)} min`).join('  |  ')}
              </div>
            )}
            <div className="hint-note">
              IMPULSE AT TCA · {burnDirection.toUpperCase()} · OSCULATING ELEMENTS REFIT · RESCREEN ±900 S
            </div>
          </Panel>
        )}
      </TabsContent>
    </Tabs>
  );
}
