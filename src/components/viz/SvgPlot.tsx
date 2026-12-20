import { useMemo, useState, type PointerEvent } from 'react';
import { useElementSize } from '../../ui/useElementSize';

export interface PlotSeries {
  data: number[];
  color: string;
  label: string;
  width?: number;
  dashed?: boolean;
}

interface SvgPlotProps {
  series: PlotSeries[];
  height?: number;
  logScale?: boolean;
  min?: number;
  max?: number;
  cursor?: number;
  yLabel?: string;
  xLabel?: string;
  format?: (value: number) => string;
}

const PAD = { left: 40, right: 10, top: 10, bottom: 16 };

function defaultFormat(value: number, logScale: boolean): string {
  if (!Number.isFinite(value)) return '--';
  if (logScale || Math.abs(value) >= 1e4 || (Math.abs(value) < 1e-3 && value !== 0)) {
    return value.toExponential(1);
  }
  return Math.abs(value) >= 100 ? value.toFixed(0) : Math.abs(value) >= 1 ? value.toFixed(2) : value.toFixed(3);
}

export function SvgPlot({
  series,
  height = 96,
  logScale = false,
  min,
  max,
  cursor,
  yLabel,
  xLabel,
  format,
}: SvgPlotProps) {
  const [containerRef, size] = useElementSize<HTMLDivElement>();
  const [hover, setHover] = useState<number | null>(null);
  const width = size.width;
  const plotW = Math.max(width - PAD.left - PAD.right, 1);
  const plotH = Math.max(height - PAD.top - PAD.bottom, 1);
  const toPlot = (value: number) => (logScale ? Math.log10(Math.max(value, 1e-14)) : value);
  const fmt = format ?? ((value: number) => defaultFormat(value, logScale));

  const bounds = useMemo(() => {
    let lo = min !== undefined ? toPlot(min) : Infinity;
    let hi = max !== undefined ? toPlot(max) : -Infinity;
    for (const s of series) {
      for (const value of s.data) {
        if (!Number.isFinite(value)) continue;
        const p = toPlot(value);
        if (min === undefined) lo = Math.min(lo, p);
        if (max === undefined) hi = Math.max(hi, p);
      }
    }
    if (!Number.isFinite(lo) || !Number.isFinite(hi)) return { lo: 0, hi: 1 };
    if (hi - lo < 1e-9) hi = lo + 1;
    return { lo, hi };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [series, min, max, logScale]);

  const maxLen = Math.max(1, ...series.map((s) => s.data.length));
  const xOf = (index: number) => PAD.left + (index / Math.max(1, maxLen - 1)) * plotW;
  const yOf = (value: number) => PAD.top + plotH - ((toPlot(value) - bounds.lo) / (bounds.hi - bounds.lo)) * plotH;

  const yTicks = [0, 0.5, 1].map((f) => {
    const p = bounds.lo + (bounds.hi - bounds.lo) * f;
    return { p, value: logScale ? 10 ** p : p };
  });

  const onMove = (event: PointerEvent<SVGSVGElement>) => {
    const rect = event.currentTarget.getBoundingClientRect();
    const x = event.clientX - rect.left;
    const index = Math.round(((x - PAD.left) / plotW) * (maxLen - 1));
    setHover(index >= 0 && index < maxLen ? index : null);
  };

  const active = hover ?? cursor ?? null;
  const tipIndex = active !== null ? Math.min(active, maxLen - 1) : null;
  const tipX = tipIndex !== null ? xOf(tipIndex) : 0;

  return (
    <div ref={containerRef} className="viz" style={{ height }}>
      {width > 20 && (
        <svg
          width={width}
          height={height}
          className="viz-svg"
          onPointerMove={onMove}
          onPointerLeave={() => setHover(null)}
          role="img"
          aria-label={yLabel ?? 'telemetry plot'}
        >
          {yTicks.map((tick) => (
            <g key={tick.p}>
              <line
                x1={PAD.left}
                x2={width - PAD.right}
                y1={yOf(tick.value)}
                y2={yOf(tick.value)}
                className="viz-grid"
                shapeRendering="crispEdges"
              />
              <text x={PAD.left - 5} y={yOf(tick.value) + 2.5} textAnchor="end" className="viz-tick">
                {fmt(tick.value)}
              </text>
            </g>
          ))}
          {[0, 0.5, 1].map((f) => {
            const index = Math.round(f * (maxLen - 1));
            return (
              <text key={f} x={xOf(index)} y={height - 4} textAnchor="middle" className="viz-tick">
                {index}
              </text>
            );
          })}
          <line x1={PAD.left} x2={PAD.left} y1={PAD.top} y2={height - PAD.bottom} className="viz-axis" shapeRendering="crispEdges" />
          <line
            x1={PAD.left}
            x2={width - PAD.right}
            y1={height - PAD.bottom}
            y2={height - PAD.bottom}
            className="viz-axis"
            shapeRendering="crispEdges"
          />
          {series.map((s) => {
            const points = s.data
              .map((value, index) => (Number.isFinite(value) ? `${xOf(index).toFixed(1)},${yOf(value).toFixed(1)}` : null))
              .filter((p): p is string => p !== null)
              .join(' ');
            return (
              <polyline
                key={s.label}
                points={points}
                fill="none"
                stroke={s.color}
                strokeWidth={s.width ?? 1.4}
                strokeDasharray={s.dashed ? '3 3' : undefined}
                strokeLinejoin="round"
                strokeLinecap="round"
              />
            );
          })}
          {tipIndex !== null && (
            <line
              x1={tipX}
              x2={tipX}
              y1={PAD.top}
              y2={height - PAD.bottom}
              className="viz-cursor"
              shapeRendering="crispEdges"
            />
          )}
          {tipIndex !== null &&
            series.map((s) => {
              const value = s.data[Math.min(tipIndex, s.data.length - 1)];
              if (!Number.isFinite(value)) return null;
              return <circle key={s.label} cx={xOf(Math.min(tipIndex, s.data.length - 1))} cy={yOf(value)} r={2.2} fill={s.color} />;
            })}
          {yLabel && <text x={PAD.left} y={9} className="viz-label">{yLabel}</text>}
          {xLabel && <text x={width - PAD.right} y={9} textAnchor="end" className="viz-label">{xLabel}</text>}
        </svg>
      )}
      {tipIndex !== null && hover !== null && (
        <div className="viz-tip" style={{ left: Math.min(Math.max(tipX + 8, 8), Math.max(width - 132, 8)) }}>
          <span className="viz-tip-index">SAMPLE {tipIndex}</span>
          {series.map((s) => {
            const value = s.data[Math.min(tipIndex, s.data.length - 1)];
            return (
              <span key={s.label} className="viz-tip-row">
                <i style={{ background: s.color }} />
                {s.label}
                <b>{fmt(value)}</b>
              </span>
            );
          })}
        </div>
      )}
    </div>
  );
}

export interface XYSeries {
  points: [number, number][];
  color: string;
  label: string;
  width?: number;
  dashed?: boolean;
  dots?: boolean;
}

interface SvgXYPlotProps {
  series: XYSeries[];
  height?: number;
  marker?: { point: [number, number]; color: string; label: string };
  rings?: { radius: number; color?: string; label?: string }[];
  equalAspect?: boolean;
  xLabel?: string;
  yLabel?: string;
  format?: (value: number) => string;
}

function niceStep(span: number): number {
  const raw = span / 3;
  const power = 10 ** Math.floor(Math.log10(Math.max(raw, 1e-12)));
  const fraction = raw / power;
  const step = fraction >= 5 ? 5 : fraction >= 2 ? 2 : 1;
  return step * power;
}

export function SvgXYPlot({
  series,
  height = 140,
  marker,
  rings,
  equalAspect = true,
  xLabel,
  yLabel,
  format,
}: SvgXYPlotProps) {
  const [containerRef, size] = useElementSize<HTMLDivElement>();
  const [hover, setHover] = useState<{ series: string; point: [number, number]; x: number; y: number } | null>(null);
  const width = size.width;
  const pad = { left: 30, right: 10, top: 10, bottom: 18 };
  const plotW = Math.max(width - pad.left - pad.right, 1);
  const plotH = Math.max(height - pad.top - pad.bottom, 1);

  const bounds = useMemo(() => {
    let xMin = Infinity;
    let xMax = -Infinity;
    let yMin = Infinity;
    let yMax = -Infinity;
    for (const s of series) {
      for (const [x, y] of s.points) {
        xMin = Math.min(xMin, x);
        xMax = Math.max(xMax, x);
        yMin = Math.min(yMin, y);
        yMax = Math.max(yMax, y);
      }
    }
    if (marker) {
      xMin = Math.min(xMin, marker.point[0]);
      xMax = Math.max(xMax, marker.point[0]);
      yMin = Math.min(yMin, marker.point[1]);
      yMax = Math.max(yMax, marker.point[1]);
    }
    if (rings) {
      for (const ring of rings) {
        xMin = Math.min(xMin, -ring.radius);
        xMax = Math.max(xMax, ring.radius);
        yMin = Math.min(yMin, -ring.radius);
        yMax = Math.max(yMax, ring.radius);
      }
    }
    if (!Number.isFinite(xMin) || !Number.isFinite(yMin)) return { xMin: -1, xMax: 1, yMin: -1, yMax: 1 };
    const xSpan = Math.max(xMax - xMin, 1e-9);
    const ySpan = Math.max(yMax - yMin, 1e-9);
    const padX = xSpan * 0.08;
    const padY = ySpan * 0.08;
    return { xMin: xMin - padX, xMax: xMax + padX, yMin: yMin - padY, yMax: yMax + padY };
  }, [series, marker, rings]);

  const spanX = bounds.xMax - bounds.xMin;
  const spanY = bounds.yMax - bounds.yMin;
  const scaleX = plotW / spanX;
  const scaleY = plotH / spanY;
  const scale = equalAspect ? Math.min(scaleX, scaleY) : null;
  const finalScaleX = scale ?? scaleX;
  const finalScaleY = scale ?? scaleY;
  const centerX = (bounds.xMin + bounds.xMax) / 2;
  const centerY = (bounds.yMin + bounds.yMax) / 2;

  const xOf = (x: number) =>
    equalAspect ? pad.left + plotW / 2 + (x - centerX) * finalScaleX : pad.left + ((x - bounds.xMin) / spanX) * plotW;
  const yOf = (y: number) =>
    equalAspect ? pad.top + plotH / 2 - (y - centerY) * finalScaleY : pad.top + plotH - ((y - bounds.yMin) / spanY) * plotH;

  const originX = xOf(0);
  const originY = yOf(0);
  const xStep = niceStep(spanX);
  const yStep = niceStep(spanY);
  const xTicks: number[] = [];
  const yTicks: number[] = [];
  for (let x = Math.ceil(bounds.xMin / xStep) * xStep, guard = 0; x <= bounds.xMax && guard < 40; x += xStep, guard++) xTicks.push(x);
  for (let y = Math.ceil(bounds.yMin / yStep) * yStep, guard = 0; y <= bounds.yMax && guard < 40; y += yStep, guard++) yTicks.push(y);
  const fmt = format ?? ((value: number) =>
    Math.abs(value) >= 1000
      ? `${(value / 1000).toFixed(Number.isInteger(value / 1000) ? 0 : 1)}k`
      : Math.abs(value) >= 100
        ? value.toFixed(0)
        : Math.abs(value) >= 1
          ? value.toFixed(1)
          : value.toFixed(2));

  const onMove = (event: PointerEvent<SVGSVGElement>) => {
    const rect = event.currentTarget.getBoundingClientRect();
    const px = event.clientX - rect.left;
    const py = event.clientY - rect.top;
    let best: { series: string; point: [number, number]; dist: number } | null = null;
    for (const s of series) {
      for (const point of s.points) {
        const dx = xOf(point[0]) - px;
        const dy = yOf(point[1]) - py;
        const dist = Math.hypot(dx, dy);
        if (!best || dist < best.dist) best = { series: s.label, point, dist };
      }
    }
    if (best && best.dist < 18) setHover({ series: best.series, point: best.point, x: px, y: py });
    else setHover(null);
  };

  return (
    <div ref={containerRef} className="viz" style={{ height }}>
      {width > 20 && (
        <svg width={width} height={height} className="viz-svg" onPointerMove={onMove} onPointerLeave={() => setHover(null)}>
          {xTicks.map((x) => (
            <line key={`gx${x}`} x1={xOf(x)} x2={xOf(x)} y1={pad.top} y2={height - pad.bottom} className="viz-grid" shapeRendering="crispEdges" />
          ))}
          {yTicks.map((y) => (
            <line key={`gy${y}`} x1={pad.left} x2={width - pad.right} y1={yOf(y)} y2={yOf(y)} className="viz-grid" shapeRendering="crispEdges" />
          ))}
          {xTicks.map((x) => (
            <text key={`tx${x}`} x={xOf(x)} y={height - 5} textAnchor="middle" className="viz-tick">{fmt(x)}</text>
          ))}
          {yTicks.map((y) => (
            <text key={`ty${y}`} x={pad.left - 4} y={yOf(y) + 2.5} textAnchor="end" className="viz-tick">{fmt(y)}</text>
          ))}
          <line x1={originX} x2={originX} y1={pad.top} y2={height - pad.bottom} className="viz-axis" shapeRendering="crispEdges" />
          <line x1={pad.left} x2={width - pad.right} y1={originY} y2={originY} className="viz-axis" shapeRendering="crispEdges" />
          {rings?.map((ring) => (
            <g key={ring.radius}>
              <circle cx={xOf(0)} cy={yOf(0)} r={ring.radius * finalScaleX} fill="none" stroke={ring.color ?? 'rgba(98,217,239,0.35)'} strokeWidth={1} />
              {ring.label && (
                <text x={xOf(0) + ring.radius * finalScaleX + 3} y={yOf(0) - 3} className="viz-label">{ring.label}</text>
              )}
            </g>
          ))}
          {series.map((s) => {
            const points = s.points.map(([x, y]) => `${xOf(x).toFixed(1)},${yOf(y).toFixed(1)}`).join(' ');
            return (
              <g key={s.label}>
                {s.points.length > 1 && (
                  <polyline
                    points={points}
                    fill="none"
                    stroke={s.color}
                    strokeWidth={s.width ?? 1.4}
                    strokeDasharray={s.dashed ? '3 3' : undefined}
                    strokeLinejoin="round"
                  />
                )}
                {s.dots &&
                  s.points.map(([x, y], index) => (
                    <circle key={index} cx={xOf(x)} cy={yOf(y)} r={2.4} fill={s.color} />
                  ))}
              </g>
            );
          })}
          {marker && (
            <g>
              <circle cx={xOf(marker.point[0])} cy={yOf(marker.point[1])} r={3.2} fill={marker.color} />
              <circle cx={xOf(marker.point[0])} cy={yOf(marker.point[1])} r={6} fill="none" stroke={marker.color} strokeOpacity={0.4} />
              <text x={xOf(marker.point[0]) + 8} y={yOf(marker.point[1]) - 5} className="viz-label" fill={marker.color}>{marker.label}</text>
            </g>
          )}
          {xLabel && <text x={width - pad.right} y={9} textAnchor="end" className="viz-label">{xLabel}</text>}
          {yLabel && <text x={pad.left} y={9} className="viz-label">{yLabel}</text>}
        </svg>
      )}
      {hover && (
        <div className="viz-tip" style={{ left: Math.min(hover.x + 8, Math.max(width - 132, 8)), top: Math.max(hover.y - 44, 4) }}>
          <span className="viz-tip-index">{hover.series}</span>
          <span className="viz-tip-row">x <b>{fmt(hover.point[0])}</b></span>
          <span className="viz-tip-row">y <b>{fmt(hover.point[1])}</b></span>
        </div>
      )}
    </div>
  );
}
