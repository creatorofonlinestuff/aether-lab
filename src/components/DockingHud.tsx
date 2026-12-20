import { useEffect, useRef, useState } from 'react';
import { cwPropagate, dockingScore, orbitalRate, type CwState } from '../sim/cw';
import { useCanvas } from '../ui/useLiveCanvas';
import { clamp } from '../sim/vec';

interface DockingHudProps {
  open: boolean;
  onClose: () => void;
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
}

interface DockRuntime {
  rel: CwState;
  attitudeDeg: number;
  rateDegS: number;
  elapsed: number;
  docked: boolean;
  lastScore: number;
  lastNotes: string[];
  lastPassed: boolean;
}

const N = orbitalRate(400);
const INITIAL_REL: CwState = [0.004, -0.15, -0.002, 0, 2e-5, 0];

const freshRuntime = (): DockRuntime => ({
  rel: [...INITIAL_REL] as CwState,
  attitudeDeg: 4.5,
  rateDegS: 0.15,
  elapsed: 0,
  docked: false,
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

export function DockingHud({ open, onClose, onScore }: DockingHudProps) {
  const runtime = useRef<DockRuntime>(freshRuntime());
  const scoreRef = useRef(onScore);
  scoreRef.current = onScore;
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
  });

  const publish = () => {
    const runtimeRef = runtime.current;
    const { rangeM, closingMs, lateralM, evaluation } = evaluate(runtimeRef);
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
    });
    return { rangeM, evaluation };
  };

  useEffect(() => {
    if (!open) return;
    const id = window.setInterval(() => {
      const runtimeRef = runtime.current;
      if (runtimeRef.docked) return;
      const dt = 0.1;
      runtimeRef.rel = cwPropagate(runtimeRef.rel, dt, N);
      runtimeRef.rateDegS *= 1 - 0.9 * dt;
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
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [open]);

  useEffect(() => {
    if (!open) return;
    const onKey = (event: KeyboardEvent) => {
      const target = event.target as HTMLElement | null;
      if (target && ['INPUT', 'TEXTAREA', 'SELECT'].includes(target.tagName)) return;
      const key = event.key.toLowerCase();
      if (!'ikjlhnqe'.includes(key)) return;
      event.preventDefault();
      const runtimeRef = runtime.current;
      const impulseKmS = 0.02 / 1000;
      if (key === 'i') runtimeRef.rel[4] += impulseKmS;
      if (key === 'k') runtimeRef.rel[4] -= impulseKmS;
      if (key === 'j') runtimeRef.rel[3] -= impulseKmS;
      if (key === 'l') runtimeRef.rel[3] += impulseKmS;
      if (key === 'h') runtimeRef.rel[5] += impulseKmS;
      if (key === 'n') runtimeRef.rel[5] -= impulseKmS;
      if (key === 'q') runtimeRef.rateDegS -= 0.12;
      if (key === 'e') runtimeRef.rateDegS += 0.12;
      publish();
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [open]);

  const canvasRef = useCanvas(
    (ctx, w, h) => {
      const cx = w / 2;
      const cy = h / 2;
      ctx.fillStyle = 'rgba(8, 10, 14, 0.9)';
      ctx.fillRect(0, 0, w, h);

      ctx.strokeStyle = 'rgba(120, 140, 160, 0.08)';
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
        ctx.strokeStyle = `rgba(200, 170, 130, ${0.05 + (ring === 1 ? 0.35 : 0)})`;
        ctx.lineWidth = ring === 1 ? 1.6 : 1;
        ctx.strokeRect(-size / 2, -size / 2, size, size);
      }
      ctx.strokeStyle = aligned ? 'rgba(125, 168, 138, 0.95)' : 'rgba(217, 160, 91, 0.95)';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(-portSize / 2, 0);
      ctx.lineTo(portSize / 2, 0);
      ctx.moveTo(0, -portSize / 2);
      ctx.lineTo(0, portSize / 2);
      ctx.stroke();
      ctx.strokeStyle = aligned ? 'rgba(125, 168, 138, 0.7)' : 'rgba(217, 160, 91, 0.6)';
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      ctx.arc(0, 0, portSize * 0.22, 0, Math.PI * 2);
      ctx.stroke();
      ctx.restore();

      ctx.strokeStyle = 'rgba(111, 168, 160, 0.5)';
      ctx.setLineDash([4, 5]);
      ctx.beginPath();
      ctx.moveTo(cx, 20);
      ctx.lineTo(cx, h - 20);
      ctx.moveTo(20, cy);
      ctx.lineTo(w - 20, cy);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = 'rgba(111, 168, 160, 0.8)';
      ctx.font = '7px "JetBrains Mono", monospace';
      ctx.fillText('R-BAR', cx + 5, 28);
      ctx.fillText('V-BAR', w - 52, cy - 6);

      ctx.strokeStyle = 'rgba(220, 210, 195, 0.85)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(cx - 12, cy);
      ctx.lineTo(cx - 4, cy);
      ctx.moveTo(cx + 4, cy);
      ctx.lineTo(cx + 12, cy);
      ctx.moveTo(cx, cy - 12);
      ctx.lineTo(cx, cy - 4);
      ctx.moveTo(cx, cy + 4);
      ctx.lineTo(cx, cy + 12);
      ctx.stroke();

      const vx = runtime.current.rel[3];
      const vz = runtime.current.rel[5];
      const velMag = Math.hypot(vx, vz);
      if (velMag > 1e-9) {
        const scale = Math.min(70, velMag * 400000);
        const ux = (vz / velMag) * scale;
        const uy = (-vx / velMag) * scale;
        ctx.strokeStyle = 'rgba(125, 168, 138, 0.9)';
        ctx.beginPath();
        ctx.moveTo(cx, cy);
        ctx.lineTo(cx + ux, cy + uy);
        ctx.stroke();
        ctx.fillStyle = 'rgba(125, 168, 138, 0.9)';
        ctx.beginPath();
        ctx.arc(cx + ux, cy + uy, 2.5, 0, Math.PI * 2);
        ctx.fill();
      }

      ctx.fillStyle = 'rgba(220, 210, 195, 0.55)';
      ctx.font = '8px "JetBrains Mono", monospace';
      ctx.fillText(`RNG ${snapshot.rangeM.toFixed(1)} m`, 14, h - 26);
      ctx.fillText(`CLOSE ${snapshot.closingMs.toFixed(3)} m/s`, 14, h - 14);
      ctx.fillText(`ALIGN ${snapshot.angleDeg.toFixed(2)}°`, w - 110, h - 14);
    },
    [snapshot],
  );

  if (!open) return null;

  const reset = () => {
    runtime.current = freshRuntime();
    publish();
  };

  return (
    <div className="docking-overlay">
      <button className="docking-close" onClick={onClose}>CLOSE [D]</button>
      <canvas ref={canvasRef} className="docking-canvas" />
      <div className="docking-hud">
        <span className="docking-stat">RANGE <b>{snapshot.rangeM >= 1000 ? `${(snapshot.rangeM / 1000).toFixed(2)} km` : `${snapshot.rangeM.toFixed(1)} m`}</b></span>
        <span className={`docking-stat ${snapshot.closingMs <= 0.1 ? 'is-ok' : 'is-warn'}`}>CLOSING <b>{snapshot.closingMs.toFixed(3)} m/s</b></span>
        <span className={`docking-stat ${snapshot.lateralM <= 0.5 ? 'is-ok' : 'is-warn'}`}>LATERAL <b>{snapshot.lateralM.toFixed(2)} m</b></span>
        <span className={`docking-stat ${Math.abs(snapshot.angleDeg) <= 1 ? 'is-ok' : 'is-warn'}`}>ALIGN <b>{snapshot.angleDeg.toFixed(2)}°</b></span>
        <span className={`docking-stat ${Math.abs(snapshot.rateDegS) <= 0.2 ? 'is-ok' : 'is-warn'}`}>RATE <b>{snapshot.rateDegS.toFixed(2)}°/s</b></span>
        <span className="docking-stat">T+ <b>{snapshot.elapsed.toFixed(0)}s</b></span>
        <span className="docking-score">{snapshot.docked ? 'DOCKED' : snapshot.score}</span>
      </div>
      <div className="docking-keys">
        <span className="keycap">I</span><span className="keycap">K</span> V-BAR ±
        <span className="keycap">J</span><span className="keycap">L</span> R-BAR ±
        <span className="keycap">H</span><span className="keycap">N</span> H-BAR ±
        <span className="keycap">Q</span><span className="keycap">E</span> ATTITUDE
        <span className="keycap">D</span> CLOSE
        <button className="chip" onClick={reset}>RESET APPROACH</button>
        {snapshot.notes.length > 0 && <span className="edge-source">[{snapshot.notes.join(' · ')}]</span>}
        {snapshot.passed && !snapshot.docked && <span className="edge-source is-go">[WITHIN DOCKING GATE]</span>}
      </div>
    </div>
  );
}
