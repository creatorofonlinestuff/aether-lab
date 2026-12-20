export interface Series {
  data: number[];
  color: string;
  width?: number;
  dash?: number[];
}

export interface PlotOptions {
  logScale?: boolean;
  min?: number;
  max?: number;
  padding?: number;
  grid?: boolean;
}

const toPlot = (value: number, logScale: boolean): number => (logScale ? Math.log10(Math.max(value, 1e-14)) : value);

/** Draws one or more value series into a canvas with optional log scaling. */
export function plotSeries(
  ctx: CanvasRenderingContext2D,
  width: number,
  height: number,
  series: Series[],
  options: PlotOptions = {},
): { min: number; max: number } {
  const pad = options.padding ?? 7;
  const logScale = options.logScale ?? false;
  let min = options.min ?? Infinity;
  let max = options.max ?? -Infinity;
  if (options.min === undefined || options.max === undefined) {
    for (const s of series) {
      for (const value of s.data) {
        const p = toPlot(value, logScale);
        if (!Number.isFinite(p)) continue;
        if (options.min === undefined) min = Math.min(min, p);
        if (options.max === undefined) max = Math.max(max, p);
      }
    }
  }
  if (!Number.isFinite(min) || !Number.isFinite(max)) {
    min = 0;
    max = 1;
  }
  if (max - min < 1e-9) max = min + 1;
  const xOf = (index: number, length: number) => pad + (index / Math.max(1, length - 1)) * (width - pad * 2);
  const yOf = (value: number) => height - pad - ((toPlot(value, logScale) - min) / (max - min)) * (height - pad * 2);

  if (options.grid !== false) {
    ctx.strokeStyle = 'rgba(150, 140, 125, 0.14)';
    ctx.lineWidth = 1;
    for (let g = 0; g <= 3; g++) {
      const y = pad + ((height - pad * 2) * g) / 3;
      ctx.beginPath();
      ctx.moveTo(pad, y);
      ctx.lineTo(width - pad, y);
      ctx.stroke();
    }
  }

  for (const s of series) {
    if (s.data.length < 2) continue;
    ctx.strokeStyle = s.color;
    ctx.lineWidth = s.width ?? 1.3;
    ctx.setLineDash(s.dash ?? []);
    ctx.beginPath();
    s.data.forEach((value, index) => {
      const x = xOf(index, s.data.length);
      const y = yOf(value);
      if (index === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();
    ctx.setLineDash([]);
  }
  return { min, max };
}

export function drawDot(ctx: CanvasRenderingContext2D, x: number, y: number, radius: number, color: string): void {
  ctx.fillStyle = color;
  ctx.beginPath();
  ctx.arc(x, y, radius, 0, Math.PI * 2);
  ctx.fill();
}

export function drawArrow(
  ctx: CanvasRenderingContext2D,
  x1: number,
  y1: number,
  x2: number,
  y2: number,
  color: string,
  width = 1,
): void {
  const angle = Math.atan2(y2 - y1, x2 - x1);
  const head = 5;
  ctx.strokeStyle = color;
  ctx.fillStyle = color;
  ctx.lineWidth = width;
  ctx.beginPath();
  ctx.moveTo(x1, y1);
  ctx.lineTo(x2, y2);
  ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(x2, y2);
  ctx.lineTo(x2 - head * Math.cos(angle - 0.4), y2 - head * Math.sin(angle - 0.4));
  ctx.lineTo(x2 - head * Math.cos(angle + 0.4), y2 - head * Math.sin(angle + 0.4));
  ctx.closePath();
  ctx.fill();
}

export function drawText(
  ctx: CanvasRenderingContext2D,
  text: string,
  x: number,
  y: number,
  color = 'rgba(220,210,195,0.7)',
  size = 8,
): void {
  ctx.fillStyle = color;
  ctx.font = `${size}px "JetBrains Mono", monospace`;
  ctx.fillText(text, x, y);
}
