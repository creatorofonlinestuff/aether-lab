import { useEffect, useMemo, useRef, useState } from 'react';
import { AlertTriangle, Database, RadioTower, RotateCcw, ShieldCheck, Wrench } from 'lucide-react';
import { DEFAULT_NAV_FAULTS, runNavigationDrill, type NavFaults } from '../sim/navigationFilter';
import { IndexedDbFrameStore, MemoryFrameStore, MerkleFlightRecorder, type FrameStore } from '../lib/telemetry/flightRecorder';
import { Badge } from './ui/badge';
import { Card, CardContent, CardDescription, CardHeader, CardTitle } from './ui/card';
import { Tabs, TabsContent, TabsList, TabsTrigger } from './ui/tabs';
import { Alert, AlertDescription, AlertTitle } from './ui/alert';
import { Progress } from './ui/progress';

interface RecorderView {
  backend: 'INDEXEDDB' | 'MEMORY';
  tip: string;
  frames: number;
  replayBytes: number;
  ok: boolean;
}

const FAULT_ENTRIES: { key: keyof NavFaults; label: string }[] = [
  { key: 'starTrackerBlinding', label: 'STAR TRACKER DROPOUT' },
  { key: 'reactionWheelSaturation', label: 'RW DEGRADATION' },
  { key: 'thrusterStuckOpen', label: 'THRUSTER STUCK' },
  { key: 'solarStorm', label: 'SOLAR STORM' },
  { key: 'commsBlackout', label: 'COMMS BLACKOUT' },
];

function Sparkline({ drill }: { drill: ReturnType<typeof runNavigationDrill> }) {
  const { errorPath, sigmaPath } = useMemo(() => {
    const points = drill.samples.filter((_, index) => index % 20 === 0);
    const max = Math.max(...points.map((sample) => Math.max(sample.attitudeErrorDeg, sample.sigma3Deg)), 1e-6);
    const toPath = (selector: (sample: (typeof points)[number]) => number): string =>
      points
        .map((sample, index) => {
          const x = (index / Math.max(1, points.length - 1)) * 100;
          const y = 30 - (selector(sample) / max) * 28;
          return `${index === 0 ? 'M' : 'L'}${x.toFixed(2)},${y.toFixed(2)}`;
        })
        .join(' ');
    return {
      errorPath: toPath((sample) => sample.attitudeErrorDeg),
      sigmaPath: toPath((sample) => sample.sigma3Deg),
    };
  }, [drill]);
  return (
    <svg className="gnc-spark" viewBox="0 0 100 30" preserveAspectRatio="none" role="img" aria-label="Attitude error and 3 sigma bound">
      <path d={sigmaPath} fill="none" stroke="#f5b453" strokeWidth={0.7} vectorEffect="non-scaling-stroke" strokeDasharray="1.6 1.4" />
      <path d={errorPath} fill="none" stroke="#62d9ef" strokeWidth={0.9} vectorEffect="non-scaling-stroke" />
    </svg>
  );
}

export function AnomalyRecoveryConsole() {
  const [faults, setFaults] = useState<NavFaults>(DEFAULT_NAV_FAULTS);
  const [filterMode, setFilterMode] = useState<'naive' | 'fault-tolerant'>('fault-tolerant');
  const [log, setLog] = useState<{ time: string; action: string }[]>([]);
  const [recorder, setRecorder] = useState<RecorderView | null>(null);
  const storeRef = useRef<FrameStore | null>(null);
  const recorderRef = useRef<MerkleFlightRecorder | null>(null);

  const drill = useMemo(
    () => runNavigationDrill({ durationS: 100, dt: 0.05, seed: 2026, faults, filterMode }),
    [faults, filterMode],
  );

  useEffect(() => {
    let cancelled = false;
    const boot = async () => {
      let backend: RecorderView['backend'] = 'MEMORY';
      let store: FrameStore = new MemoryFrameStore();
      if (typeof indexedDB !== 'undefined') {
        try {
          store = new IndexedDbFrameStore();
          backend = 'INDEXEDDB';
        } catch {
          store = new MemoryFrameStore();
        }
      }
      storeRef.current = store;
      try {
        const flightRecorder = await MerkleFlightRecorder.open(store, 'aether-nrho-drill');
        if (cancelled) return;
        recorderRef.current = flightRecorder;
        const report = await flightRecorder.verify();
        const replayBytes = (await flightRecorder.exportReplay()).byteLength;
        if (!cancelled) {
          setRecorder({ backend, tip: flightRecorder.tip, frames: report.frames, replayBytes, ok: report.ok });
        }
      } catch {
        if (!cancelled) setRecorder(null);
      }
    };
    void boot();
    return () => {
      cancelled = true;
    };
  }, []);

  const record = (action: string, mutate: () => void) => {
    mutate();
    const time = new Date().toISOString().slice(11, 19);
    setLog((entries) => [{ time, action }, ...entries].slice(0, 24));
    const flightRecorder = recorderRef.current;
    if (!flightRecorder) return;
    void flightRecorder
      .append('recovery', { action, t: time })
      .then(async () => {
        const report = await flightRecorder.verify();
        const replayBytes = (await flightRecorder.exportReplay()).byteLength;
        setRecorder((current) =>
          current ? { ...current, tip: flightRecorder.tip, frames: report.frames, replayBytes, ok: report.ok } : current,
        );
      })
      .catch(() => setRecorder((current) => (current ? { ...current, ok: false } : current)));
  };

  const toggleFault = (key: keyof NavFaults) => record(`INJECT ${key}`, () => setFaults((current) => ({ ...current, [key]: !current[key] })));
  const activeFaults = FAULT_ENTRIES.filter((entry) => faults[entry.key]);
  const last = drill.samples[drill.samples.length - 1];

  return (
    <div className="gnc-grid">
      <Card className="gnc-span-2">
        <CardHeader>
          <CardTitle>
            <AlertTriangle size={10} /> Anomaly drill · fault injection and recovery
          </CardTitle>
          <CardDescription>
            MEKF attitude plus UKF cislunar navigation under injected spacecraft faults, scored on 3σ innovation consistency.
          </CardDescription>
        </CardHeader>
        <CardContent>
          <div className="gnc-fault-grid">
            {FAULT_ENTRIES.map((entry) => (
              <button
                key={entry.key}
                className={`gnc-fault ${faults[entry.key] ? 'is-active' : ''}`}
                onClick={() => toggleFault(entry.key)}
                aria-pressed={faults[entry.key]}
              >
                <span>{entry.label}</span>
                <i />
              </button>
            ))}
          </div>
          <div className="gnc-recovery-actions">
            <button className="primary-btn" onClick={() => record('GATE STAR TRACKER', () => setFilterMode('fault-tolerant'))}>
              <ShieldCheck size={11} /> GATE STAR TRACKER
            </button>
            <button className="ghost-btn" onClick={() => record('DESATURATE RW', () => setFaults((current) => ({ ...current, reactionWheelSaturation: false })))}>
              <Wrench size={11} /> DESATURATE RW
            </button>
            <button className="ghost-btn" onClick={() => record('ISOLATE THRUSTER', () => setFaults((current) => ({ ...current, thrusterStuckOpen: false })))}>
              <Wrench size={11} /> ISOLATE THRUSTER
            </button>
            <button className="ghost-btn" onClick={() => record('RESTORE UPLINK', () => setFaults((current) => ({ ...current, commsBlackout: false })))}>
              <RadioTower size={11} /> RESTORE UPLINK
            </button>
            <button
              className="ghost-btn"
              onClick={() =>
                record('RESET DRILL', () => {
                  setFaults(DEFAULT_NAV_FAULTS);
                  setFilterMode('fault-tolerant');
                })
              }
            >
              <RotateCcw size={11} /> RESET
            </button>
          </div>
          <Alert variant={activeFaults.length > 0 ? 'warning' : 'success'}>
            <AlertTitle>{activeFaults.length > 0 ? `${activeFaults.length} ACTIVE FAULT${activeFaults.length > 1 ? 'S' : ''}` : 'ALL SYSTEMS NOMINAL'}</AlertTitle>
            <AlertDescription>
              {activeFaults.length > 0
                ? activeFaults.map((entry) => entry.label).join(' · ')
                : 'No injected fault is active; the filters are tracking the reference trajectory.'}
            </AlertDescription>
          </Alert>
        </CardContent>
      </Card>

      <Card>
        <CardHeader>
          <CardTitle>MEKF · attitude filtering</CardTitle>
          <CardDescription>Star-tracker and sun-vector updates with gyro-bias estimation.</CardDescription>
        </CardHeader>
        <CardContent>
          <Sparkline drill={drill} />
          <div className="gnc-stat-row">
            <div className="gnc-stat">
              <b>{last?.attitudeErrorDeg.toFixed(3)}°</b>
              <span>ATT ERROR</span>
            </div>
            <div className="gnc-stat is-amber">
              <b>{last?.sigma3Deg.toFixed(3)}°</b>
              <span>3σ BOUND</span>
            </div>
            <div className="gnc-stat is-ok">
              <b>{drill.meanNeesAttitude.toFixed(2)}</b>
              <span>MEAN NEES</span>
            </div>
            <div className="gnc-stat">
              <b>{drill.finalBiasErrorDegS.toFixed(4)}°/s</b>
              <span>BIAS ERROR</span>
            </div>
            <div className="gnc-stat is-amber">
              <b>{drill.rejectedMeasurements}</b>
              <span>GATED</span>
            </div>
            <div className="gnc-stat">
              <b>{drill.rmsAttitudeErrorDeg.toFixed(3)}°</b>
              <span>RMS</span>
            </div>
          </div>
          <div className="gnc-control">
            <div className="gnc-control-head">
              <span>FILTER MODE</span>
              <b>{filterMode === 'fault-tolerant' ? 'GATED · FT' : 'NAIVE · TRUST'}</b>
            </div>
            <Progress value={filterMode === 'fault-tolerant' ? 100 : 35} tone={filterMode === 'fault-tolerant' ? 'ok' : 'danger'} />
          </div>
        </CardContent>
      </Card>

      <Card>
        <CardHeader>
          <CardTitle>UKF · cislunar navigation</CardTitle>
          <CardDescription>Range and range-rate from the DSN, sigma-point propagation.</CardDescription>
        </CardHeader>
        <CardContent>
          <Tabs defaultValue="residual">
            <TabsList>
              <TabsTrigger value="residual">RESIDUAL</TabsTrigger>
              <TabsTrigger value="geometry">GEOMETRY</TabsTrigger>
            </TabsList>
            <TabsContent value="residual">
              <div className="gnc-stat-row">
                <div className="gnc-stat">
                  <b>{last?.orbitInnovationKm.toFixed(3)} km</b>
                  <span>RANGE INNOVATION</span>
                </div>
                <div className="gnc-stat is-amber">
                  <b>{last?.orbitSigma3Km.toFixed(3)} km</b>
                  <span>3σ RANGE</span>
                </div>
                <div className="gnc-stat is-ok">
                  <b>{drill.meanNeesOrbit.toFixed(2)}</b>
                  <span>MEAN NEES</span>
                </div>
              </div>
            </TabsContent>
            <TabsContent value="geometry">
              <div className="gnc-stat-row">
                <div className="gnc-stat">
                  <b>{drill.samples.length}</b>
                  <span>FILTER EPOCHS</span>
                </div>
                <div className="gnc-stat is-amber">
                  <b>{drill.peakAttitudeErrorDeg.toFixed(3)}°</b>
                  <span>PEAK ERROR</span>
                </div>
                <div className="gnc-stat">
                  <b>{drill.detectedFaults.length}</b>
                  <span>FAULT FAMILIES</span>
                </div>
              </div>
            </TabsContent>
          </Tabs>
        </CardContent>
      </Card>

      <Card className="gnc-span-2">
        <CardHeader>
          <CardTitle>
            <Database size={10} /> Merkle-DAG flight recorder
          </CardTitle>
          <CardDescription>SHA-256 parent-linked frames; a drill replays from a seed and command log.</CardDescription>
        </CardHeader>
        <CardContent>
          {recorder ? (
            <>
              <div className="hint-flex">
                <Badge variant={recorder.backend === 'INDEXEDDB' ? 'ok' : 'amber'}>
                  {recorder.backend === 'INDEXEDDB' ? 'INDEXEDDB PERSISTENT' : 'SESSION MEMORY'}
                </Badge>
                <Badge variant={recorder.ok ? 'ok' : 'danger'}>{recorder.ok ? 'CHAIN VERIFIED' : 'CHAIN BROKEN'}</Badge>
                <Badge variant="outline">{recorder.frames} FRAMES</Badge>
                <Badge variant="cyan">{recorder.replayBytes} B REPLAY</Badge>
              </div>
              <div className="gnc-recorder-hash">TIP {recorder.tip}</div>
            </>
          ) : (
            <Alert variant="warning">
              <AlertTitle>Recorder unavailable</AlertTitle>
              <AlertDescription>Persistence failed to initialize; recovery actions are still logged in the session table.</AlertDescription>
            </Alert>
          )}
          <div className="gnc-log ui-scroll-area">
            {log.length === 0 ? (
              <div className="hint-note">NO RECOVERY ACTIONS YET · TOGGLE A FAULT OR RUN A RECOVERY STEP</div>
            ) : (
              log.map((entry, index) => (
                <div key={`${entry.time}-${index}`} className="gnc-log-row">
                  <b>{entry.time}</b>
                  <span>{entry.action}</span>
                </div>
              ))
            )}
          </div>
        </CardContent>
      </Card>
    </div>
  );
}
