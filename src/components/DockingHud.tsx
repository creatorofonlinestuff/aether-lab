import { useEffect, useRef, useState } from 'react';
import { cwPropagate, dockingScore, orbitalRate, type CwState } from '../sim/cw';
import { useCanvas } from '../ui/useLiveCanvas';
import { clamp } from '../sim/vec';
import { Badge } from './ui/badge';
import { Switch } from './ui/switch';
import { Tooltip, TooltipContent, TooltipTrigger } from './ui/tooltip';

interface DockingHudProps {
  onScore: (score: number, note: string) => void;
}

interface DockSnapshot {
  rangeM: number;
  closingMs: number;
  lateralM: number;
  angleDeg: number;
  rateDegS: number;
  score: number;
  passed: boolean;
  notes: string[];
  docked: boolean;
  elapsed: number;
  propellantPct: number;
  vxMs: number;
  vyMs: number;
  vzMs: number;
  relSpeedMs: number;
}

interface DockRuntime {
  rel: CwState;
  attitudeDeg: number;
  rateDegS: number;
  elapsed: number;
  docked: boolean;
  propellantPct: number;
  lastScore: number;
  lastNotes: string[];
  lastPassed: boolean;
}

const N = orbitalRate(400);
const INITIAL_REL: CwState = [0.004, -0.15, -0.002, 0, 2e-5, 0];
const PROP_TRANSLATION = 1.4;
const PROP_ROTATION = 0.7;

const freshRuntime = (): DockRuntime => ({
  rel: [...INITIAL_REL] as CwState,
  attitudeDeg: 4.5,
  rateDegS: 0.15,
  elapsed: 0,
  docked: false,
  propellantPct: 100,
  lastScore: 0,
  lastNotes: [],
  lastPassed: false,
});

function evaluate(runtime: DockRuntime) {
  const [x, y, z, vx, vy, vz] = runtime.rel;
  const range = Math.hypot(x, y, z);
  const closingMs = range > 1e-9 ? (-(x * vx + y * vy + z * vz) / range) * 1000 : 0;
  const lateralM = Math.hypot(x, z) * 1000;
  const evaluation = dockingScore({
    closingRateMs: closingMs,
    lateralM,
    angleDeg: runtime.attitudeDeg,
    angularRateDegS: runtime.rateDegS,
  });
  return { rangeM: range * 1000, closingMs, lateralM, evaluation };
}

function Gauge({ label, value, tone, detail }: { label: string; value: number; tone: 'ok' | 'warn' | 'danger'; detail: string }) {
  const pct = clamp(value, 0, 100);
  return (
    <Tooltip>
      <TooltipTrigger asChild>
        <div className="dock-gauge" role="meter" aria-valuenow={pct} aria-valuemin={0} aria-valuemax={100} aria-label={label}>
          <div className="dock-gauge-head">
            <span>{label}</span>
            <b className={`dock-gauge-value is-${tone}`}>{pct.toFixed(0)}%</b>
          </div>
          <div className="dock-gauge-track">
            <span className={`dock-gauge-fill is-${tone}`} style={{ width: `${pct}%` }} />
            <span className="dock-gauge-notch" style={{ left: '25%' }} />
          </div>
        </div>
      </TooltipTrigger>
      <TooltipContent>
        <span className="tt-title">{label}</span>
        <span className="tt-sub">{detail}</span>
      </TooltipContent>
    </Tooltip>
  );
}

export function DockingHud({ onScore }: DockingHudProps) {
  const runtime = useRef<DockRuntime>(freshRuntime());
  const scoreRef = useRef(onScore);
  scoreRef.current = onScore;
  const [damping, setDamping] = useState(true);
  const dampingRef = useRef(damping);
  dampingRef.current = damping;
  const [snapshot, setSnapshot] = useState<DockSnapshot>({
    rangeM: 150,
    closingMs: 0.02,
    lateralM: 4.5,
    angleDeg: 4.5,
    rateDegS: 0.15,
    score: 0,
    passed: false,
    notes: [],
    docked: false,
    elapsed: 0,
    propellantPct: 100,
    vxMs: 0,
    vyMs: 20,
    vzMs: 0,
    relSpeedMs: 0.02,
  });

  const publish = () => {
    const runtimeRef = runtime.current;
    const { rangeM, closingMs, lateralM, evaluation } = evaluate(runtimeRef);
    const [, , , vx, vy, vz] = runtimeRef.rel;
    setSnapshot({
      rangeM,
      closingMs,
      lateralM,
      angleDeg: runtimeRef.attitudeDeg,
      rateDegS: runtimeRef.rateDegS,
      score: evaluation.score,
      passed: evaluation.passed,
      notes: evaluation.notes,
      docked: runtimeRef.docked,
      elapsed: runtimeRef.elapsed,
      propellantPct: runtimeRef.propellantPct,
      vxMs: vx * 1000,
      vyMs: vy * 1000,
      vzMs: vz * 1000,
      relSpeedMs: Math.hypot(vx, vy, vz) * 1000,
    });
    return { rangeM, evaluation };
  };

  useEffect(() => {
    const id = window.setInterval(() => {
      const runtimeRef = runtime.current;
      if (runtimeRef.docked) return;
      const dt = 0.1;
      runtimeRef.rel = cwPropagate(runtimeRef.rel, dt, N);
      runtimeRef.rateDegS *= dampingRef.current ? 1 - 2.2 * dt : 1 - 0.35 * dt;
      runtimeRef.attitudeDeg += runtimeRef.rateDegS * dt;
      runtimeRef.elapsed += dt;
      const { rangeM, evaluation } = evaluate(runtimeRef);
      runtimeRef.lastScore = evaluation.score;
      runtimeRef.lastNotes = evaluation.notes;
      runtimeRef.lastPassed = evaluation.passed;
      if (evaluation.passed && rangeM < 5 && Math.abs(runtimeRef.rel[4]) > 0) {
        runtimeRef.docked = true;
        scoreRef.current(evaluation.score, `DOCKED IN ${runtimeRef.elapsed.toFixed(0)}s`);
      }
      publish();
    }, 100);
    return () => window.clearInterval(id);
  }, []);

  useEffect(() => {
    const onKey = (event: KeyboardEvent) => {
      const target = event.target as HTMLElement | null;
      if (target && ['INPUT', 'TEXTAREA', 'SELECT'].includes(target.tagName)) return;
      const key = event.key.toLowerCase();
      if (!'ikjlhnqe'.includes(key)) return;
      event.preventDefault();
      const runtimeRef = runtime.current;
      if (runtimeRef.propellantPct <= 0) return;
      const impulseKmS = 0.02 / 1000;
      if (key === 'i') runtimeRef.rel[4] += impulseKmS;
      if (key === 'k') runtimeRef.rel[4] -= impulseKmS;
      if (key === 'j') runtimeRef.rel[3] -= impulseKmS;
      if (key === 'l') runtimeRef.rel[3] += impulseKmS;
      if (key === 'h') runtimeRef.rel[5] += impulseKmS;
      if (key === 'n') runtimeRef.rel[5] -= impulseKmS;
      if (key === 'q') runtimeRef.rateDegS -= 0.12;
      if (key === 'e') runtimeRef.rateDegS += 0.12;
      runtimeRef.propellantPct = Math.max(
        0,
        runtimeRef.propellantPct - (key === 'q' || key === 'e' ? PROP_ROTATION : PROP_TRANSLATION),
      );
      publish();
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, []);

  const canvasRef = useCanvas(
    (ctx, w, h) => {
      const cx = w / 2;
      const cy = h / 2;
      ctx.fillStyle = 'rgba(4, 7, 11, 0.94)';
      ctx.fillRect(0, 0, w, h);

      ctx.strokeStyle = 'rgba(98, 217, 239, 0.07)';
      ctx.lineWidth = 1;
      for (let g = 0; g < 8; g++) {
        const x = (w / 7) * g;
        ctx.beginPath();
        ctx.moveTo(cx, cy);
        ctx.lineTo(x, h);
        ctx.stroke();
        const y = (h / 7) * g;
        ctx.beginPath();
        ctx.moveTo(cx, cy);
        ctx.lineTo(w, y);
        ctx.stroke();
      }

      for (let ring = 1; ring <= 3; ring++) {
        const radius = (Math.min(w, h) / 2) * (ring / 3.4);
        ctx.strokeStyle = `rgba(98, 217, 239, ${0.1 + ring * 0.03})`;
        ctx.beginPath();
        ctx.arc(cx, cy, radius, 0, Math.PI * 2);
        ctx.stroke();
        ctx.fillStyle = 'rgba(139, 160, 173, 0.55)';
        ctx.font = '7px "JetBrains Mono", monospace';
        ctx.textAlign = 'right';
        ctx.fillText(`${ring * 50} m`, cx - radius * 0.707 - 4, cy + radius * 0.707 + 2);
        ctx.textAlign = 'left';
      }

      const range = Math.max(snapshot.rangeM, 0.6);
      const focal = Math.min(w, h) * 0.9;
      const offsetX = clamp(((runtime.current.rel[2] * 1000) / range) * focal * 0.12, -w / 2 + 16, w / 2 - 16);
      const offsetY = clamp(((-runtime.current.rel[0] * 1000) / range) * focal * 0.12, -h / 2 + 16, h / 2 - 16);
      const portX = cx + offsetX;
      const portY = cy + offsetY;
      const portSize = clamp((focal * 14) / range, 16, Math.min(w, h) * 0.72);
      const aligned = Math.abs(snapshot.angleDeg) < 1 && snapshot.lateralM < 0.5;

      ctx.save();
      ctx.translate(portX, portY);
      ctx.rotate((snapshot.angleDeg * Math.PI) / 180);
      for (let ring = 4; ring >= 1; ring--) {
        const size = portSize * ring;
        ctx.strokeStyle =
          ring === 1
            ? aligned
              ? 'rgba(99, 214, 163, 0.95)'
              : 'rgba(245, 180, 83, 0.95)'
            : `rgba(98, 217, 239, ${0.06 + ring * 0.02})`;
        ctx.lineWidth = ring === 1 ? 1.6 : 1;
        ctx.strokeRect(-size / 2, -size / 2, size, size);
      }
      ctx.strokeStyle = aligned ? 'rgba(99, 214, 163, 0.9)' : 'rgba(245, 180, 83, 0.9)';
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      ctx.moveTo(-portSize / 2, 0);
      ctx.lineTo(portSize / 2, 0);
      ctx.moveTo(0, -portSize / 2);
      ctx.lineTo(0, portSize / 2);
      ctx.stroke();
      ctx.beginPath();
      ctx.arc(0, 0, portSize * 0.22, 0, Math.PI * 2);
      ctx.stroke();
      ctx.restore();

      ctx.strokeStyle = 'rgba(98, 217, 239, 0.45)';
      ctx.setLineDash([4, 5]);
      ctx.beginPath();
      ctx.moveTo(cx, 20);
      ctx.lineTo(cx, h - 20);
      ctx.moveTo(20, cy);
      ctx.lineTo(w - 20, cy);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = 'rgba(98, 217, 239, 0.8)';
      ctx.font = '7px "JetBrains Mono", monospace';
      ctx.fillText('R-BAR', cx + 5, 28);
      ctx.fillText('V-BAR', w - 52, cy - 6);

      ctx.strokeStyle = 'rgba(232, 241, 246, 0.85)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(cx - 14, cy);
      ctx.lineTo(cx - 4, cy);
      ctx.moveTo(cx + 4, cy);
      ctx.lineTo(cx + 14, cy);
      ctx.moveTo(cx, cy - 14);
      ctx.lineTo(cx, cy - 4);
      ctx.moveTo(cx, cy + 4);
      ctx.lineTo(cx, cy + 14);
      ctx.stroke();

      const vx = runtime.current.rel[3];
      const vz = runtime.current.rel[5];
      const velMag = Math.hypot(vx, vz);
      if (velMag > 1e-9) {
        const scale = Math.min(70, velMag * 400000);
        const ux = (vz / velMag) * scale;
        const uy = (-vx / velMag) * scale;
        ctx.strokeStyle = 'rgba(99, 214, 163, 0.9)';
        ctx.beginPath();
        ctx.moveTo(cx, cy);
        ctx.lineTo(cx + ux, cy + uy);
        ctx.stroke();
        ctx.fillStyle = 'rgba(99, 214, 163, 0.9)';
        ctx.beginPath();
        ctx.arc(cx + ux, cy + uy, 2.5, 0, Math.PI * 2);
        ctx.fill();
      }

      ctx.fillStyle = 'rgba(139, 160, 173, 0.7)';
      ctx.font = '8px "JetBrains Mono", monospace';
      ctx.fillText(`RNG ${snapshot.rangeM.toFixed(1)} m`, 14, h - 26);
      ctx.fillText(`CLOSE ${snapshot.closingMs.toFixed(3)} m/s`, 14, h - 14);
      ctx.fillText(`ALIGN ${snapshot.angleDeg.toFixed(2)}°`, w - 110, h - 14);
    },
    [snapshot],
  );

  const reset = () => {
    runtime.current = freshRuntime();
    publish();
  };

  const alignMargin = clamp((1 - Math.abs(snapshot.angleDeg) / 5) * 100, 0, 100);
  const closingMargin = clamp((1 - Math.max(snapshot.closingMs, 0) / 0.4) * 100, 0, 100);
  const propellantTone = snapshot.propellantPct > 40 ? 'ok' : snapshot.propellantPct > 15 ? 'warn' : 'danger';

  return (
    <div className="docking-console">
      <div className="dock-statgrid">
        <div className="dock-stat"><span>RANGE</span><b>{snapshot.rangeM >= 1000 ? `${(snapshot.rangeM / 1000).toFixed(2)} km` : `${snapshot.rangeM.toFixed(1)} m`}</b></div>
        <div className={`dock-stat ${snapshot.closingMs <= 0.1 ? 'is-ok' : 'is-warn'}`}><span>CLOSING</span><b>{snapshot.closingMs.toFixed(3)} m/s</b></div>
        <div className={`dock-stat ${snapshot.lateralM <= 0.5 ? 'is-ok' : 'is-warn'}`}><span>LATERAL</span><b>{snapshot.lateralM.toFixed(2)} m</b></div>
        <div className={`dock-stat ${Math.abs(snapshot.angleDeg) <= 1 ? 'is-ok' : 'is-warn'}`}><span>ALIGN</span><b>{snapshot.angleDeg.toFixed(2)}°</b></div>
        <div className={`dock-stat ${Math.abs(snapshot.rateDegS) <= 0.2 ? 'is-ok' : 'is-warn'}`}><span>RATE</span><b>{snapshot.rateDegS.toFixed(2)}°/s</b></div>
        <div className="dock-stat"><span>MET</span><b>{snapshot.elapsed.toFixed(0)} s</b></div>
      </div>

      <canvas ref={canvasRef} className="docking-canvas" />

      <div className="dock-relvel">
        <span className="dock-relvel-title">RELATIVE VELOCITY · LVLH</span>
        <span>V<sub>BAR</sub> <b className="num">{snapshot.vyMs.toFixed(3)}</b> m/s</span>
        <span>R<sub>BAR</sub> <b className="num">{snapshot.vxMs.toFixed(3)}</b> m/s</span>
        <span>H<sub>BAR</sub> <b className="num">{snapshot.vzMs.toFixed(3)}</b> m/s</span>
        <span>|v| <b className="num">{snapshot.relSpeedMs.toFixed(3)}</b> m/s</span>
      </div>

      <div className="dock-gauges">
        <Gauge
          label="PROPELLANT"
          value={snapshot.propellantPct}
          tone={propellantTone}
          detail="Each translation impulse costs 1.4%, each attitude impulse 0.7% of the 180 kg budget."
        />
        <Gauge
          label="ALIGN MARGIN"
          value={alignMargin}
          tone={alignMargin > 60 ? 'ok' : alignMargin > 25 ? 'warn' : 'danger'}
          detail="100% when the docking axis error is zero; the gate closes at ±1°."
        />
        <Gauge
          label="CLOSING MARGIN"
          value={closingMargin}
          tone={closingMargin > 60 ? 'ok' : closingMargin > 25 ? 'warn' : 'danger'}
          detail="Headroom against the 0.4 m/s closing-rate envelope before a hard contact."
        />
      </div>

      <div className="dock-keys">
        <span className="keycap">I</span><span className="keycap">K</span> V-BAR
        <span className="keycap">J</span><span className="keycap">L</span> R-BAR
        <span className="keycap">H</span><span className="keycap">N</span> H-BAR
        <span className="keycap">Q</span><span className="keycap">E</span> ATTITUDE
        <span className="keycap">D</span> CLOSE
        <button className="chip" onClick={reset}>RESET APPROACH</button>
        <label className="dock-damping">
          <Switch checked={damping} onCheckedChange={setDamping} aria-label="Rate damping" />
          RATE DAMPING
        </label>
      </div>

      <div className="dock-status">
        <Badge variant={snapshot.docked ? 'ok' : snapshot.passed ? 'cyan' : 'outline'}>
          {snapshot.docked ? 'DOCKED' : snapshot.passed ? 'WITHIN GATE' : 'APPROACH'}
        </Badge>
        {snapshot.notes.map((note) => <Badge key={note} variant="amber">{note}</Badge>)}
        {snapshot.propellantPct <= 0 && <Badge variant="danger">PROPELLANT BINGO</Badge>}
        <span className="dock-score">{snapshot.docked ? 'DOCKED' : snapshot.score}</span>
      </div>
    </div>
  );
}
