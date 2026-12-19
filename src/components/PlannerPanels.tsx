import { useEffect, useState } from 'react';
import { DEG, MU_EARTH, R_EARTH } from '../sim/constants';
import type { MissionWorld, Snapshot } from '../sim/world';
import { optimizeLaunch, type LaunchResponse } from '../sim/launchOptimizer';
import { optimizeViaPython } from '../api/remote';
import { fmt } from '../ui/format';
import { Panel } from './Panel';

interface PlannerProps {
  world: MissionWorld;
  snapshot: Snapshot;
}

export function HohmannPanel({ world, snapshot }: PlannerProps) {
  const [dvPrograde, setDvPrograde] = useState(420);
  const [dvNormal, setDvNormal] = useState(0);
  const sat = snapshot.selected;

  const r1 = (sat?.altitudeKm ?? 400) + R_EARTH;
  const vCirc = Math.sqrt(MU_EARTH / r1);
  const vNew = vCirc + dvPrograde / 1000;
  const energy = (vNew * vNew) / 2 - MU_EARTH / r1;
  const escape = energy >= 0;
  const aNew = escape ? Infinity : -MU_EARTH / (2 * energy);
  const eNew = escape ? 1 : Math.max(0, 1 - r1 / aNew);
  const apoapsis = escape ? Infinity : 2 * aNew - r1;
  const periodMin = escape ? Infinity : (2 * Math.PI * Math.sqrt(aNew ** 3 / MU_EARTH)) / 60;
  const vApo = escape ? 0 : Math.sqrt(MU_EARTH * (2 / apoapsis - 1 / aNew));
  const vCircApo = escape ? 0 : Math.sqrt(MU_EARTH / apoapsis);
  const circDv = escape ? 0 : Math.abs(vCircApo - vApo) * 1000;
  const planeChangeDeg = sat
    ? (2 * Math.asin(Math.min(1, Math.abs(dvNormal) / (2 * vNew))) * 180) / Math.PI * Math.sign(dvNormal)
    : 0;
  const inclination = sat ? Math.min(180, Math.max(0, sat.inclinationDeg + planeChangeDeg)) : 0;

  useEffect(() => {
    if (!sat) return;
    if (escape) {
      world.setPreviewOrbit(null);
      return;
    }
    world.setPreviewOrbit({
      a: aNew,
      e: Math.min(eNew, 0.985),
      i: inclination * DEG,
      raan: sat.raanDeg * DEG,
      argp: sat.argpDeg * DEG,
      M: 0,
      epoch: world.clock,
    });
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [dvPrograde, dvNormal, sat?.id, escape]);

  useEffect(() => () => world.setPreviewOrbit(null), [world]);

  return (
    <Panel title="Transfer Planner" meta="HOHMANN / PLANE CHANGE" className="planner-panel">
      <div className="slider-row">
        <div className="slider-head"><span>PROGRADE Δv</span><b>{dvPrograde.toFixed(0)} m/s</b></div>
        <input type="range" min={0} max={3200} step={1} value={dvPrograde} onChange={(e) => setDvPrograde(Number(e.target.value))} />
      </div>
      <div className="slider-row">
        <div className="slider-head"><span>NORMAL Δv</span><b>{dvNormal.toFixed(0)} m/s</b></div>
        <input type="range" min={-600} max={600} step={1} value={dvNormal} onChange={(e) => setDvNormal(Number(e.target.value))} />
      </div>
      <div className="plan-grid">
        <div><span>APOGEE</span><b>{escape ? 'ESCAPE' : `${fmt(apoapsis - R_EARTH)} km`}</b></div>
        <div><span>PERIGEE</span><b>{fmt(r1 - R_EARTH)} km</b></div>
        <div><span>PERIOD</span><b>{escape ? '--' : `${periodMin.toFixed(1)} min`}</b></div>
        <div><span>CIRC @ APO</span><b>{escape ? '--' : `${circDv.toFixed(1)} m/s`}</b></div>
        <div><span>INCLINATION</span><b>{inclination.toFixed(2)}°</b></div>
        <div><span>ECCENTRICITY</span><b>{eNew.toFixed(4)}</b></div>
      </div>
      <div className="console-actions">
        <button className="primary-btn" onClick={() => world.applyPlannedBurn(dvPrograde, dvNormal)}>EXECUTE BURN</button>
        <button className="ghost-btn" onClick={() => { setDvPrograde(0); setDvNormal(0); }}>RESET</button>
      </div>
      <div className="hint-note">PREVIEW ELLIPSE RENDERED IN AMBER · BURN APPLIED TO SELECTED VEHICLE</div>
    </Panel>
  );
}

export function LaunchPanel() {
  const [inclination, setInclination] = useState(51.6);
  const [latitude, setLatitude] = useState(13.72);
  const [targetAlt, setTargetAlt] = useState(35786);
  const [isp1, setIsp1] = useState(280);
  const [isp2, setIsp2] = useState(340);
  const [result, setResult] = useState<(LaunchResponse & { source: string }) | null>(null);
  const [pending, setPending] = useState(false);

  const compute = async () => {
    const request = {
      inclinationDeg: inclination,
      latitudeDeg: latitude,
      targetAltitudeKm: targetAlt,
      stages: [
        { ispSeconds: isp1, wetMassKg: 500000, dryMassKg: 60000 },
        { ispSeconds: isp2, wetMassKg: 120000, dryMassKg: 10000 },
      ],
    };
    setResult({ ...optimizeLaunch(request), source: 'LOCAL' });
    setPending(true);
    const remote = await optimizeViaPython(request);
    if (remote) setResult({ ...remote, source: 'PY EDGE' });
    setPending(false);
  };

  return (
    <Panel title="Launch Optimizer" meta="TSIOLKOVSKY / AZIMUTH" className="planner-panel">
      <div className="input-grid">
        <label>INCLINATION°<input type="number" value={inclination} step={0.1} onChange={(e) => setInclination(Number(e.target.value))} /></label>
        <label>SITE LATITUDE°<input type="number" value={latitude} step={0.1} onChange={(e) => setLatitude(Number(e.target.value))} /></label>
        <label>TARGET ALT km<input type="number" value={targetAlt} step={100} onChange={(e) => setTargetAlt(Number(e.target.value))} /></label>
        <label>STAGE-1 ISP s<input type="number" value={isp1} step={1} onChange={(e) => setIsp1(Number(e.target.value))} /></label>
        <label>STAGE-2 ISP s<input type="number" value={isp2} step={1} onChange={(e) => setIsp2(Number(e.target.value))} /></label>
      </div>
      <div className="console-actions">
        <button className="primary-btn" onClick={compute} disabled={pending}>{pending ? 'COMPUTING…' : 'COMPUTE LAUNCH'}</button>
        {result && <span className={`edge-source ${result.source === 'PY EDGE' ? 'is-go' : 'is-fallback'}`}>[{result.source}]</span>}
      </div>
      {result && (
        <div className="plan-grid">
          <div><span>AZIMUTH</span><b>{result.azimuthDeg === null ? 'PLANE CHANGE' : `${result.azimuthDeg.toFixed(2)}°`}</b></div>
          <div><span>STACK Δv</span><b>{result.totalDeltaVKmS.toFixed(3)} km/s</b></div>
          <div><span>HOHMANN</span><b>{result.hohmann.totalKmS.toFixed(3)} km/s</b></div>
          <div><span>BI-ELLIPTIC</span><b>{result.biElliptic.totalKmS.toFixed(3)} km/s</b></div>
          <div><span>TRANSFER</span><b>{(result.hohmann.transferTimeS / 3600).toFixed(2)} h</b></div>
          <div><span>FEASIBLE</span><b className={result.feasible ? 'is-green' : 'is-red'}>{result.feasible ? 'YES' : 'NO'}</b></div>
        </div>
      )}
      {result && <div className="hint-note">{result.note}</div>}
    </Panel>
  );
}

export function KesslerPanel({ world, snapshot }: PlannerProps) {
  return (
    <Panel title="Debris Cascade Control" meta={`${snapshot.debrisAlive} ACTIVE`} className="kessler-panel">
      <div className="stat-grid">
        <div className="stat-cell"><span className="stat-value">{snapshot.debrisTotal}</span><span className="stat-label">TRACKED</span></div>
        <div className="stat-cell"><span className="stat-value">{snapshot.debrisAlive}</span><span className="stat-label">ALIVE</span></div>
        <div className="stat-cell"><span className="stat-value">{snapshot.debrisDecayed}</span><span className="stat-label">DECAYED</span></div>
        <div className="stat-cell"><span className="stat-value">{snapshot.collisions}</span><span className="stat-label">IMPACTS</span></div>
      </div>
      <button className="danger-btn" onClick={() => world.triggerKesslerBreakup()}>
        TRIGGER HYPERVELOCITY BREAKUP
      </button>
      <div className="hint-note">FRAGMENTS CONSERVE MOMENTUM · SPATIAL-GRID IMPACT DETECTION · 60 km CONJUNCTION RADIUS</div>
    </Panel>
  );
}
