import { useEffect, useMemo, useState } from 'react';
import {
  DEFAULT_ENTRY,
  computeEntryCorridor,
  simulateEntry,
  type EntryGuidance,
  type EntryInput,
} from '../sim/entry';
import { useCanvas } from '../ui/useLiveCanvas';
import { drawText, plotSeries } from '../ui/canvas';
import { Panel } from './Panel';

const Slider = ({ label, value, min, max, step, unit, onChange }: { label: string; value: number; min: number; max: number; step: number; unit: string; onChange: (value: number) => void }) => (
  <div className="slider-row">
    <div className="slider-head">
      <span>{label}</span>
      <b>{value.toFixed(step < 0.1 ? 2 : step < 1 ? 1 : 0)} {unit}</b>
    </div>
    <input type="range" min={min} max={max} step={step} value={value} onChange={(e) => onChange(Number(e.target.value))} />
  </div>
);

export function EntryPanel() {
  const [input, setInput] = useState<EntryInput>(DEFAULT_ENTRY);
  const [applied, setApplied] = useState<EntryInput>(DEFAULT_ENTRY);

  useEffect(() => {
    const id = window.setTimeout(() => setApplied(input), 200);
    return () => window.clearTimeout(id);
  }, [input]);

  const result = useMemo(() => simulateEntry(applied), [applied]);
  const corridor = useMemo(() => computeEntryCorridor(applied, 40), [applied]);

  const patch = (values: Partial<EntryInput>) => setInput((prev) => ({ ...prev, ...values }));

  const loadsRef = useCanvas(
    (ctx, w, h) => {
      const maxHeat = Math.max(applied.heatLimitMW, ...result.samples.map((s) => s.heatFluxMW));
      const maxG = Math.max(applied.gLimit, ...result.samples.map((s) => s.gLoad));
      const span = Math.max(maxHeat, maxG, 1);
      plotSeries(
        ctx,
        w,
        h,
        [
          { data: result.samples.map((s) => s.heatFluxMW), color: '#c25b52', width: 1.3 },
          { data: result.samples.map((s) => s.gLoad), color: '#7da88a', width: 1.3 },
        ],
        { min: 0, max: span },
      );
      const pad = 7;
      const yOf = (value: number) => h - pad - (value / span) * (h - pad * 2);
      ctx.setLineDash([3, 4]);
      ctx.strokeStyle = 'rgba(194, 91, 82, 0.7)';
      ctx.beginPath();
      ctx.moveTo(pad, yOf(applied.heatLimitMW));
      ctx.lineTo(w - pad, yOf(applied.heatLimitMW));
      ctx.stroke();
      ctx.strokeStyle = 'rgba(125, 168, 138, 0.7)';
      ctx.beginPath();
      ctx.moveTo(pad, yOf(applied.gLimit));
      ctx.lineTo(w - pad, yOf(applied.gLimit));
      ctx.stroke();
      ctx.setLineDash([]);
      drawText(ctx, 'HEAT MW/m²', 8, 11, '#c25b52');
      drawText(ctx, 'G-LOAD', w - 56, 11, '#7da88a');
    },
    [result, applied.heatLimitMW, applied.gLimit],
  );

  const corridorRef = useCanvas(
    (ctx, w, h) => {
      const x0 = -14;
      const x1 = -0.4;
      const px = (deg: number) => 8 + ((deg - x0) / (x1 - x0)) * (w - 16);
      ctx.strokeStyle = 'rgba(150, 140, 125, 0.35)';
      ctx.beginPath();
      ctx.moveTo(8, h / 2);
      ctx.lineTo(w - 8, h / 2);
      ctx.stroke();
      if (corridor) {
        ctx.fillStyle = 'rgba(125, 168, 138, 0.35)';
        ctx.fillRect(px(corridor.steepDeg), h / 2 - 7, px(corridor.shallowDeg) - px(corridor.steepDeg), 14);
        drawText(ctx, 'CORRIDOR', px(corridor.steepDeg) + 4, h / 2 - 11, '#7da88a');
      }
      const marker = px(applied.entryAngleDeg);
      ctx.strokeStyle = '#ffb454';
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      ctx.moveTo(marker, 6);
      ctx.lineTo(marker, h - 6);
      ctx.stroke();
      drawText(ctx, `${applied.entryAngleDeg.toFixed(1)}°`, marker + 4, h - 8, '#ffb454');
      drawText(ctx, '-14°', 8, h - 5, 'rgba(220,210,195,0.45)');
      drawText(ctx, 'STEEP', 8, 11, 'rgba(220,210,195,0.45)');
      drawText(ctx, 'SHALLOW', w - 45, 11, 'rgba(220,210,195,0.45)');
    },
    [corridor, applied.entryAngleDeg],
  );

  const heatOk = result.peakHeatMW <= applied.heatLimitMW;
  const gOk = result.peakG <= applied.gLimit;

  return (
    <Panel title="Entry & Aerobraking" meta={result.outcome}>
      <div className="input-grid">
        <label>
          GUIDANCE
          <select value={input.guidance} onChange={(e) => patch({ guidance: e.target.value as EntryGuidance })}>
            <option value="manual">MANUAL BANK</option>
            <option value="heat">HEAT-RATE HOLD</option>
            <option value="gload">G-LOAD HOLD</option>
          </select>
        </label>
        <label>
          ENTRY STATE
          <span className="edge-source">{result.outcome} · {result.durationS.toFixed(0)} s</span>
        </label>
      </div>
      <Slider label="ENTRY VELOCITY" value={input.entryVelocityKmS} min={7} max={12} step={0.1} unit="km/s" onChange={(v) => patch({ entryVelocityKmS: v })} />
      <Slider label="FLIGHT-PATH ANGLE" value={input.entryAngleDeg} min={-12} max={-0.5} step={0.1} unit="°" onChange={(v) => patch({ entryAngleDeg: v })} />
      <Slider label="LIFT / DRAG" value={input.liftToDrag} min={0} max={0.8} step={0.02} unit="L/D" onChange={(v) => patch({ liftToDrag: v })} />
      <Slider label="BANK ANGLE" value={input.bankAngleDeg} min={0} max={89} step={1} unit="°" onChange={(v) => patch({ bankAngleDeg: v })} />
      <Slider label="BALLISTIC COEFFICIENT" value={input.ballisticCoeffKgM2} min={40} max={400} step={10} unit="kg/m²" onChange={(v) => patch({ ballisticCoeffKgM2: v })} />
      <Slider label="NOSE RADIUS" value={input.noseRadiusM} min={0.2} max={1.5} step={0.05} unit="m" onChange={(v) => patch({ noseRadiusM: v })} />
      <Slider label="HEAT LIMIT" value={input.heatLimitMW} min={2} max={40} step={1} unit="MW/m²" onChange={(v) => patch({ heatLimitMW: v })} />
      <Slider label="G LIMIT" value={input.gLimit} min={2} max={20} step={1} unit="g" onChange={(v) => patch({ gLimit: v })} />

      <canvas ref={loadsRef} className="math-canvas" />
      <canvas ref={corridorRef} className="math-canvas" style={{ height: 64, marginTop: 8 }} />

      <div className="plan-grid">
        <div><span>OUTCOME</span><b className={result.captured ? 'is-green' : 'is-red'}>{result.outcome}</b></div>
        <div><span>PEAK G</span><b className={gOk ? 'is-green' : 'is-red'}>{result.peakG.toFixed(2)} / {applied.gLimit}</b></div>
        <div><span>PEAK HEAT</span><b className={heatOk ? 'is-green' : 'is-red'}>{result.peakHeatMW.toFixed(2)} / {applied.heatLimitMW}</b></div>
        <div><span>HEAT LOAD</span><b>{result.heatLoadMJ.toFixed(0)} MJ</b></div>
        <div><span>FINAL V</span><b>{result.finalVelocityKmS.toFixed(2)} km/s</b></div>
        <div><span>CORRIDOR</span><b>{corridor ? `${corridor.steepDeg.toFixed(1)}° … ${corridor.shallowDeg.toFixed(1)}°` : 'NO CAPTURE'}</b></div>
      </div>
      <div className="hint-note">
        SUTTON-GRAVES q̇ = k √(ρ/Rn) v³ · CHAPMAN CORRIDOR SCAN · BANK MODULATION ROTATES THE LIFT VECTOR TO HOLD LOADS
      </div>
    </Panel>
  );
}
