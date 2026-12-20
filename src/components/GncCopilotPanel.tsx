import { useEffect, useState } from 'react';
import type { MissionWorld, Snapshot } from '../sim/world';
import { analyzeMargins, type CopilotPatch, type CopilotResult } from '../sim/gncCopilot';
import { copilotViaPython, monteCarloViaGo } from '../api/remote';
import { runMonteCarlo } from '../sim/monteCarlo';
import { elementsAtTime, stateFromElements } from '../sim/orbit';
import { samplePath } from '../sim/constellations';
import { norm, type Vec3 } from '../sim/vec';
import { useCanvas } from '../ui/useLiveCanvas';
import { clearMonteCarloOverlay, setMonteCarloOverlay } from '../state/mcOverlay';
import { Panel } from './Panel';

interface GncCopilotPanelProps {
  world: MissionWorld;
  snapshot: Snapshot;
  onInsertPatch: (command: string) => void;
}

interface CopilotView extends Omit<CopilotResult, 'status'> {
  status: string;
  source: 'LOCAL' | 'PY EDGE';
}

interface McView {
  semiMajor: number;
  semiMinor: number;
  angle: number;
  contained: number;
  samples: Vec3[];
  mean: Vec3;
  source: 'GO EDGE' | 'TS FALLBACK';
  elapsedUs: number;
}

function stateAt(world: MissionWorld, id: string, t: number): { r: Vec3; v: Vec3 } | null {
  const sat = world.sats.find((s) => s.id === id);
  if (!sat) return null;
  if (sat.path && sat.path.length > 0) {
    const sample = samplePath(sat.path, t);
    return { r: sample.r, v: sample.v };
  }
  return stateFromElements(elementsAtTime(sat.orbit, t, { j2: true }));
}

function tangentBasis(mean: Vec3): { u: Vec3; v: Vec3 } {
  const radial: Vec3 = [mean[0] / norm(mean), mean[1] / norm(mean), mean[2] / norm(mean)];
  const aid: Vec3 = Math.abs(radial[2]) < 0.9 ? [0, 0, 1] : [0, 1, 0];
  const rawU: Vec3 = [
    radial[1] * aid[2] - radial[2] * aid[1],
    radial[2] * aid[0] - radial[0] * aid[2],
    radial[0] * aid[1] - radial[1] * aid[0],
  ];
  const un = norm(rawU);
  const u: Vec3 = [rawU[0] / un, rawU[1] / un, rawU[2] / un];
  const v: Vec3 = [
    radial[1] * u[2] - radial[2] * u[1],
    radial[2] * u[0] - radial[0] * u[2],
    radial[0] * u[1] - radial[1] * u[0],
  ];
  return { u, v };
}

export function GncCopilotPanel({ world, snapshot, onInsertPatch }: GncCopilotPanelProps) {
  const [propellant, setPropellant] = useState(180);
  const [thermal, setThermal] = useState(42);
  const [link, setLink] = useState(8.5);
  const [battery, setBattery] = useState(0.82);
  const [copilot, setCopilot] = useState<CopilotView | null>(null);
  const [pending, setPending] = useState(false);
  const [sigmaVel, setSigmaVel] = useState(0.0008);
  const [mc, setMc] = useState<McView | null>(null);

  useEffect(() => () => clearMonteCarloOverlay(), []);

  const analyze = async () => {
    const input = {
      propellantKg: propellant,
      dryMassKg: 1200,
      ispSeconds: 310,
      requiredDeltaVMs: 250,
      thermalMarginC: thermal,
      linkMarginDb: link,
      batterySoc: battery,
      clockSeconds: snapshot.clock,
    };
    setCopilot({ ...analyzeMargins(input), source: 'LOCAL' });
    setPending(true);
    const remote = await copilotViaPython(input);
    if (remote) setCopilot({ ...remote, source: 'PY EDGE' });
    setPending(false);
  };

  const dispatchMonteCarlo = async () => {
    const state = stateAt(world, world.selectedId, world.clock);
    if (!state) return;
    const input = {
      r: state.r,
      v: state.v,
      sigmaPosKm: 4,
      sigmaVelKmS: sigmaVel,
      samples: 500,
      dt: 600,
      seed: 42,
    };
    const local = runMonteCarlo({
      r: input.r,
      v: input.v,
      sigmaPosKm: input.sigmaPosKm,
      sigmaVelKmS: input.sigmaVelKmS,
      samples: input.samples,
      dt: input.dt,
      seed: input.seed,
    });
    const localBasis = tangentBasis(local.mean);
    setMonteCarloOverlay({ center: local.mean, u: localBasis.u, v: localBasis.v, semiMajorKm: local.ellipse.semiMajor3SigmaKm, semiMinorKm: local.ellipse.semiMinor3SigmaKm });
    setMc({
      semiMajor: local.ellipse.semiMajor3SigmaKm,
      semiMinor: local.ellipse.semiMinor3SigmaKm,
      angle: local.ellipse.angleDeg,
      contained: local.containedFraction,
      samples: local.samples,
      mean: local.mean,
      source: 'TS FALLBACK',
      elapsedUs: 0,
    });
    const remote = await monteCarloViaGo(input);
    if (remote) {
      const remoteBasis = tangentBasis(remote.mean);
      setMonteCarloOverlay({ center: remote.mean, u: remoteBasis.u, v: remoteBasis.v, semiMajorKm: remote.semiMajor3SigmaKm, semiMinorKm: remote.semiMinor3SigmaKm });
      setMc({
        semiMajor: remote.semiMajor3SigmaKm,
        semiMinor: remote.semiMinor3SigmaKm,
        angle: remote.angleDeg,
        contained: remote.containedFraction,
        samples: remote.samples,
        mean: remote.mean,
        source: 'GO EDGE',
        elapsedUs: remote.elapsedMicros,
      });
    }
  };

  const canvasRef = useCanvas(
    (ctx, w, h) => {
      if (!mc) return;
      const basis = tangentBasis(mc.mean);
      const scale = (Math.min(w, h) / 2 - 10) / Math.max(mc.semiMajor, 1e-3);
      const cx = w / 2;
      const cy = h / 2;
      ctx.strokeStyle = 'rgba(150,140,125,0.16)';
      ctx.beginPath();
      ctx.moveTo(0, cy);
      ctx.lineTo(w, cy);
      ctx.moveTo(cx, 0);
      ctx.lineTo(cx, h);
      ctx.stroke();
      ctx.save();
      ctx.translate(cx, cy);
      ctx.rotate((-mc.angle * Math.PI) / 180);
      ctx.strokeStyle = '#c98a5e';
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      ctx.ellipse(0, 0, mc.semiMajor * scale, mc.semiMinor * scale, 0, 0, Math.PI * 2);
      ctx.stroke();
      ctx.restore();
      ctx.fillStyle = 'rgba(125,168,138,0.75)';
      for (const sample of mc.samples) {
        const dx = sample[0] - mc.mean[0];
        const dy = sample[1] - mc.mean[1];
        const dz = sample[2] - mc.mean[2];
        const u = dx * basis.u[0] + dy * basis.u[1] + dz * basis.u[2];
        const v = dx * basis.v[0] + dy * basis.v[1] + dz * basis.v[2];
        ctx.fillRect(cx + u * scale - 0.7, cy - v * scale - 0.7, 1.4, 1.4);
      }
    },
    [mc],
  );

  const patchButton = (patch: CopilotPatch) => (
    <div key={patch.command} className="score-row">
      <span>{patch.rationale}</span>
      <button className="chip" onClick={() => onInsertPatch(patch.command)}>INSERT</button>
    </div>
  );

  return (
    <Panel title="GNC Co-Pilot" meta={copilot ? copilot.status : 'ADVISORY'}>
      <div className="input-grid">
        <label>PROPELLANT kg<input type="number" value={propellant} onChange={(e) => setPropellant(Number(e.target.value))} /></label>
        <label>THERMAL MARGIN °C<input type="number" value={thermal} onChange={(e) => setThermal(Number(e.target.value))} /></label>
        <label>LINK MARGIN dB<input type="number" value={link} step={0.1} onChange={(e) => setLink(Number(e.target.value))} /></label>
        <label>BATTERY SOC<input type="number" value={battery} step={0.01} min={0} max={1} onChange={(e) => setBattery(Number(e.target.value))} /></label>
      </div>
      <div className="console-actions">
        <button className="primary-btn" onClick={analyze} disabled={pending}>{pending ? 'ANALYZING…' : 'ANALYZE MARGINS'}</button>
        {copilot && <span className={`edge-source ${copilot.source === 'PY EDGE' ? 'is-go' : 'is-fallback'}`}>[{copilot.source}] {copilot.status}</span>}
      </div>
      {copilot && (
        <>
          <div className="plan-grid">
            <div><span>Δv AVAILABLE</span><b>{Number(copilot.margins.deltaVAvailableMs).toFixed(0)} m/s</b></div>
            <div><span>Δv MARGIN</span><b className={Number(copilot.margins.deltaVMarginMs) < 0 ? 'is-red' : 'is-green'}>{Number(copilot.margins.deltaVMarginMs).toFixed(0)} m/s</b></div>
            <div><span>THERMAL</span><b>{String(copilot.margins.thermalStatus)}</b></div>
            <div><span>LINK</span><b>{String(copilot.margins.linkStatus)}</b></div>
            <div><span>POWER</span><b>{String(copilot.margins.powerStatus)}</b></div>
            <div><span>PROPELLANT</span><b>{String(copilot.margins.propellantStatus)}</b></div>
          </div>
          <div className="score-list">
            {copilot.patches.length === 0 && <div className="empty-note">NO CORRECTIVE BURN REQUIRED</div>}
            {copilot.patches.map(patchButton)}
          </div>
          <div className="hint-note">{copilot.summary}</div>
        </>
      )}
      <div className="tel-section">
        <div className="tel-section-label">MONTE CARLO DISPERSION (500 TRAJECTORIES)</div>
        <div className="slider-row">
          <div className="slider-head"><span>VELOCITY σ</span><b>{sigmaVel.toFixed(5)} km/s</b></div>
          <input type="range" min={0.0001} max={0.003} step={0.0001} value={sigmaVel} onChange={(e) => setSigmaVel(Number(e.target.value))} />
        </div>
        <div className="console-actions">
          <button className="ghost-btn" onClick={dispatchMonteCarlo}>RUN DISPERSION</button>
          {mc && <span className={`edge-source ${mc.source === 'GO EDGE' ? 'is-go' : 'is-fallback'}`}>[{mc.source}]{mc.elapsedUs > 0 ? ` ${(mc.elapsedUs / 1000).toFixed(2)} ms` : ''}</span>}
        </div>
        <canvas ref={canvasRef} className="math-canvas" />
        {mc && (
          <div className="math-vars">
            <div className="math-var"><span>3σ MAJOR</span><b>{mc.semiMajor.toFixed(2)} km</b></div>
            <div className="math-var"><span>3σ MINOR</span><b>{mc.semiMinor.toFixed(2)} km</b></div>
            <div className="math-var"><span>CONTAINED</span><b>{(mc.contained * 100).toFixed(1)}%</b></div>
          </div>
        )}
      </div>
    </Panel>
  );
}
