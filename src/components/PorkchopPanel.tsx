import { useMemo, useState, type MouseEvent } from 'react';
import {
  biEllipticBudget,
  buildBurnSequence,
  computePorkchop,
  contourSegments,
  hohmannBudget,
  porkchopGeometry,
  targetInnerRadius,
  targetMu,
  targetOuterRadius,
  transferArc,
  type PorkchopCell,
  type PorkchopTarget,
} from '../sim/porkchop';
import { solveLambert } from '../sim/lambert';
import { useCanvas } from '../ui/useLiveCanvas';
import { Panel } from './Panel';

interface PorkchopPanelProps {
  onInsertPatch: (command: string) => void;
}

const CONFIG: Record<PorkchopTarget, { dep: [number, number]; arr: [number, number]; maxTof: number; budget: number }> = {
  mars: { dep: [0, 260], arr: [120, 460], maxTof: 400, budget: 6.2 },
  moon: { dep: [0, 20], arr: [1, 12], maxTof: 8, budget: 7.5 },
};

const COLOR_STOPS: [number, [number, number, number]][] = [
  [0, [236, 224, 204]],
  [0.25, [201, 138, 94]],
  [0.55, [148, 52, 74]],
  [1, [40, 15, 24]],
];

const colorFor = (t: number): [number, number, number] => {
  const clamped = Math.max(0, Math.min(1, t));
  for (let k = 1; k < COLOR_STOPS.length; k++) {
    const [stopB, colorB] = COLOR_STOPS[k];
    const [stopA, colorA] = COLOR_STOPS[k - 1];
    if (clamped <= stopB) {
      const f = (clamped - stopA) / Math.max(stopB - stopA, 1e-9);
      return [
        Math.round(colorA[0] + (colorB[0] - colorA[0]) * f),
        Math.round(colorA[1] + (colorB[1] - colorA[1]) * f),
        Math.round(colorA[2] + (colorB[2] - colorA[2]) * f),
      ];
    }
  }
  return COLOR_STOPS[COLOR_STOPS.length - 1][1];
};

const PAD_LEFT = 36;
const PAD_TOP = 14;
const PAD_RIGHT = 12;
const PAD_BOTTOM = 26;

export function PorkchopPanel({ onInsertPatch }: PorkchopPanelProps) {
  const [target, setTarget] = useState<PorkchopTarget>('mars');
  const [steps, setSteps] = useState(40);
  const [hover, setHover] = useState<{ row: number; col: number } | null>(null);
  const [pinned, setPinned] = useState<{ row: number; col: number } | null>(null);

  const config = CONFIG[target];
  const result = useMemo(
    () =>
      computePorkchop({
        target,
        departureStartDay: config.dep[0],
        departureEndDay: config.dep[1],
        arrivalStartDay: config.arr[0],
        arrivalEndDay: config.arr[1],
        steps,
        maxTofDays: config.maxTof,
      }),
    [target, steps, config.dep, config.arr, config.maxTof],
  );

  const bestIndex = useMemo(() => {
    if (!result.best) return null;
    const row = result.arrivalDays.findIndex((d) => Math.abs(d - result.best!.arrivalDay) < 1e-9);
    const col = result.departureDays.findIndex((d) => Math.abs(d - result.best!.departureDay) < 1e-9);
    return row >= 0 && col >= 0 ? { row, col } : null;
  }, [result]);

  const active = pinned ?? hover ?? bestIndex;
  const selected: PorkchopCell | null = active ? result.cells[active.row]?.[active.col] ?? null : result.best;

  const heatRef = useCanvas(
    (ctx, w, h) => {
      const plotW = w - PAD_LEFT - PAD_RIGHT;
      const plotH = h - PAD_TOP - PAD_BOTTOM;
      const cols = result.departureDays.length;
      const rows = result.arrivalDays.length;
      const range = Math.max(result.maxTotalKmS - result.minTotalKmS, 1e-9);
      const off = document.createElement('canvas');
      off.width = cols;
      off.height = rows;
      const octx = off.getContext('2d');
      if (!octx) return;
      const image = octx.createImageData(cols, rows);
      for (let row = 0; row < rows; row++) {
        for (let col = 0; col < cols; col++) {
          const cell = result.cells[row][col];
          const idx = (row * cols + col) * 4;
          if (!cell.valid) {
            image.data[idx] = 9;
            image.data[idx + 1] = 8;
            image.data[idx + 2] = 7;
          } else {
            const [r, g, b] = colorFor((cell.totalKmS - result.minTotalKmS) / range);
            image.data[idx] = r;
            image.data[idx + 1] = g;
            image.data[idx + 2] = b;
          }
          image.data[idx + 3] = 255;
        }
      }
      octx.putImageData(image, 0, 0);
      ctx.imageSmoothingEnabled = true;
      ctx.drawImage(off, PAD_LEFT, PAD_TOP, plotW, plotH);

      const grid = result.cells.map((row) =>
        row.map((cell) => (cell.valid ? cell.totalKmS : NaN)),
      );
      const levels = [0.08, 0.18, 0.32, 0.5].map((f) => result.minTotalKmS + range * f);
      ctx.strokeStyle = 'rgba(250, 243, 232, 0.28)';
      ctx.lineWidth = 0.8;
      for (const level of levels) {
        for (const seg of contourSegments(grid, level)) {
          const x1 = PAD_LEFT + (seg.x1 / (cols - 1)) * plotW;
          const y1 = PAD_TOP + (seg.y1 / (rows - 1)) * plotH;
          const x2 = PAD_LEFT + (seg.x2 / (cols - 1)) * plotW;
          const y2 = PAD_TOP + (seg.y2 / (rows - 1)) * plotH;
          ctx.beginPath();
          ctx.moveTo(x1, y1);
          ctx.lineTo(x2, y2);
          ctx.stroke();
        }
      }

      ctx.strokeStyle = 'rgba(150, 140, 125, 0.35)';
      ctx.strokeRect(PAD_LEFT, PAD_TOP, plotW, plotH);

      ctx.fillStyle = 'rgba(236, 228, 216, 0.82)';
      ctx.font = '8.5px "JetBrains Mono", monospace';
      ctx.fillText(`${result.departureDays[0].toFixed(0)}d`, PAD_LEFT, h - 14);
      ctx.fillText(`${result.departureDays[cols - 1].toFixed(0)}d`, PAD_LEFT + plotW - 20, h - 14);
      ctx.fillStyle = 'rgba(236, 228, 216, 0.55)';
      ctx.fillText('DEPARTURE', PAD_LEFT + plotW / 2 - 26, h - 14);
      ctx.save();
      ctx.translate(10, PAD_TOP + plotH / 2 + 26);
      ctx.rotate(-Math.PI / 2);
      ctx.fillText('ARRIVAL', 0, 0);
      ctx.restore();
      ctx.fillStyle = 'rgba(236, 228, 216, 0.82)';
      ctx.fillText(`${result.arrivalDays[rows - 1].toFixed(0)}d`, 3, PAD_TOP + 8);
      ctx.fillText(`${result.arrivalDays[0].toFixed(0)}d`, 3, PAD_TOP + plotH);

      const mark = (index: { row: number; col: number }, color: string, label?: string) => {
        const x = PAD_LEFT + (index.col / (cols - 1)) * plotW;
        const y = PAD_TOP + (index.row / (rows - 1)) * plotH;
        ctx.strokeStyle = color;
        ctx.lineWidth = 1.2;
        ctx.beginPath();
        ctx.arc(x, y, 5, 0, Math.PI * 2);
        ctx.stroke();
        ctx.beginPath();
        ctx.moveTo(x - 8, y);
        ctx.lineTo(x - 3, y);
        ctx.moveTo(x + 3, y);
        ctx.lineTo(x + 8, y);
        ctx.moveTo(x, y - 8);
        ctx.lineTo(x, y - 3);
        ctx.moveTo(x, y + 3);
        ctx.lineTo(x, y + 8);
        ctx.stroke();
        if (label) {
          ctx.fillStyle = color;
          ctx.font = '8.5px "JetBrains Mono", monospace';
          ctx.fillText(label, x + 8, y - 6);
        }
      };
      if (bestIndex) mark(bestIndex, '#7da88a', 'MIN');
      if (active && bestIndex && (active.row !== bestIndex.row || active.col !== bestIndex.col)) mark(active, '#ffb454');
    },
    [result, hover, pinned, bestIndex],
  );

  const schematicRef = useCanvas(
    (ctx, w, h) => {
      if (!selected) return;
      const geo = porkchopGeometry(target, selected.departureDay, selected.arrivalDay);
      const solution = solveLambert(geo.r1, geo.r2, selected.tofDays * 86400, geo.mu);
      const arc = solution ? transferArc(geo.r1, solution.v1, selected.tofDays * 86400, 60, geo.mu) : [];
      const outer = Math.max(...geo.r2.map(Math.abs), ...geo.r1.map(Math.abs));
      const scale = (Math.min(w, h) / 2 - 12) / Math.max(outer, 1);
      const cx = w / 2;
      const cy = h / 2;
      ctx.strokeStyle = 'rgba(150, 140, 125, 0.25)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.arc(cx, cy, targetOuterRadius(target) * scale, 0, Math.PI * 2);
      ctx.stroke();
      ctx.beginPath();
      ctx.arc(cx, cy, Math.max(targetInnerRadius(target) * scale, 2), 0, Math.PI * 2);
      ctx.stroke();
      if (arc.length > 1) {
        ctx.strokeStyle = '#c98a5e';
        ctx.lineWidth = 1.4;
        ctx.beginPath();
        arc.forEach((p, index) => {
          const x = cx + p[0] * scale;
          const y = cy - p[1] * scale;
          if (index === 0) ctx.moveTo(x, y);
          else ctx.lineTo(x, y);
        });
        ctx.stroke();
      }
      const drawBody = (p: [number, number, number], color: string, label: string) => {
        const bx = cx + p[0] * scale;
        const by = cy - p[1] * scale;
        ctx.fillStyle = color;
        ctx.beginPath();
        ctx.arc(bx, by, 2.4, 0, Math.PI * 2);
        ctx.fill();
        ctx.font = '8px "JetBrains Mono", monospace';
        const width = ctx.measureText(label).width;
        ctx.fillStyle = 'rgba(13, 11, 9, 0.78)';
        ctx.fillRect(bx + 4, by - 12, width + 5, 10);
        ctx.fillStyle = 'rgba(236, 228, 216, 0.82)';
        ctx.fillText(label, bx + 6, by - 4);
      };
      drawBody(geo.r1, '#6fa8a0', geo.body1Name);
      drawBody(geo.r2, '#d9a05b', geo.body2Name);
      ctx.fillStyle = target === 'mars' ? '#e8c07a' : '#5f8fbf';
      ctx.beginPath();
      ctx.arc(cx, cy, target === 'mars' ? 4 : 3, 0, Math.PI * 2);
      ctx.fill();
      ctx.font = '8px "JetBrains Mono", monospace';
      const centerWidth = ctx.measureText(geo.centerName).width;
      ctx.fillStyle = 'rgba(13, 11, 9, 0.78)';
      ctx.fillRect(cx + 5, cy + 4, centerWidth + 5, 10);
      ctx.fillStyle = 'rgba(236, 228, 216, 0.68)';
      ctx.fillText(geo.centerName, cx + 7, cy + 12);
    },
    [selected?.departureDay, selected?.arrivalDay, target],
  );

  const onHeatMove = (event: MouseEvent<HTMLCanvasElement>) => {
    const rect = event.currentTarget.getBoundingClientRect();
    const x = event.clientX - rect.left;
    const y = event.clientY - rect.top;
    const plotW = rect.width - PAD_LEFT - PAD_RIGHT;
    const plotH = rect.height - PAD_TOP - PAD_BOTTOM;
    const col = Math.round(((x - PAD_LEFT) / plotW) * (result.departureDays.length - 1));
    const row = Math.round(((y - PAD_TOP) / plotH) * (result.arrivalDays.length - 1));
    if (col < 0 || row < 0 || col >= result.departureDays.length || row >= result.arrivalDays.length) {
      setHover(null);
    } else {
      setHover({ row, col });
    }
  };

  const hohmann = hohmannBudget(targetMu(target), targetInnerRadius(target), targetOuterRadius(target));
  const biElliptic = biEllipticBudget(targetMu(target), targetInnerRadius(target), targetOuterRadius(target), targetOuterRadius(target) * 3);
  const sequence = selected ? buildBurnSequence(selected, target) : [];

  return (
    <Panel title="Porkchop Plotter" meta={`${result.validCount} SOLUTIONS`}>
      <div className="porkchop-controls">
        <select className="beacon-select" value={target} onChange={(e) => { setTarget(e.target.value as PorkchopTarget); setPinned(null); setHover(null); }}>
          <option value="mars">EARTH → MARS</option>
          <option value="moon">LEO → MOON</option>
        </select>
        <select className="beacon-select" value={steps} onChange={(e) => setSteps(Number(e.target.value))}>
          <option value={24}>GRID 24²</option>
          <option value={32}>GRID 32²</option>
          <option value={40}>GRID 40²</option>
          <option value={48}>GRID 48²</option>
        </select>
        <span className="edge-source">BUDGET {config.budget.toFixed(1)} km/s</span>
      </div>
      <canvas
        ref={heatRef}
        className="porkchop-canvas"
        onMouseMove={onHeatMove}
        onMouseLeave={() => setHover(null)}
        onClick={() => setPinned(hover ? { ...hover } : null)}
      />
      {selected && (
        <>
          <div className="plan-grid">
            <div><span>TOTAL Δv</span><b>{selected.totalKmS.toFixed(3)} km/s</b></div>
            <div><span>DEPARTURE</span><b>{selected.dv1KmS.toFixed(3)} km/s</b></div>
            <div><span>ARRIVAL</span><b>{selected.dv2KmS.toFixed(3)} km/s</b></div>
            <div><span>TOF</span><b>{selected.tofDays.toFixed(1)} d</b></div>
            <div><span>C3</span><b>{selected.c3KmS2.toFixed(2)} km²/s²</b></div>
            <div><span>MARGIN</span><b className={config.budget - selected.totalKmS >= 0 ? 'is-green' : 'is-red'}>{(config.budget - selected.totalKmS).toFixed(3)} km/s</b></div>
            <div><span>DEP DAY</span><b>{selected.departureDay.toFixed(1)}</b></div>
            <div><span>ARR DAY</span><b>{selected.arrivalDay.toFixed(1)}</b></div>
            <div><span>HOHMANN</span><b>{hohmann.total.toFixed(3)} km/s</b></div>
            <div><span>BI-ELLIPTIC</span><b>{biElliptic.total.toFixed(3)} km/s</b></div>
            <div><span>WINDOW</span><b>{pinned ? 'PINNED' : hover ? 'HOVER' : 'OPTIMAL'}</b></div>
            <div><span>CELL</span><b>{selected.valid ? 'VALID' : 'NO SOLN'}</b></div>
          </div>
          <canvas ref={schematicRef} className="porkchop-schematic" />
          <div className="tel-section">
            <div className="tel-section-label">MULTI-BURN SEQUENCE</div>
            {sequence.map((step) => (
              <div key={step.label} className="score-row">
                <span>{step.label} · {step.deltaVMs} m/s</span>
                <span className="edge-at">{step.command.replace(/^AT /, '')}</span>
              </div>
            ))}
            <div className="console-actions">
              <button className="ghost-btn" onClick={() => onInsertPatch(sequence.map((step) => step.command).join('\n'))}>
                ARM SEQUENCE
              </button>
            </div>
          </div>

          <div className="console-actions">
            <button className="primary-btn" onClick={() => onInsertPatch(`AT T+00:01:00 BURN PROGRADE ${(selected.dv1KmS * 1000).toFixed(1)} m/s;`)}>
              SEND Δv TO FLIGHT COMPUTER
            </button>
            <button className="ghost-btn" onClick={() => setPinned(null)}>CLEAR PIN</button>
          </div>
          <div className="hint-note">
            HOVER TO INSPECT · CLICK TO PIN A WINDOW · CONTOUR LINES = EQUAL Δv · HOHMANN / BI-ELLIPTIC BASELINES USE THE SAME RADII
          </div>
        </>
      )}
    </Panel>
  );
}
