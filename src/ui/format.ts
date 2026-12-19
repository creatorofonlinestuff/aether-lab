export const fmt = (x: number, digits = 0): string =>
  x.toLocaleString('en-US', { maximumFractionDigits: digits, minimumFractionDigits: digits });

export const fmtLat = (x: number): string => `${Math.abs(x).toFixed(2)}°${x >= 0 ? 'N' : 'S'}`;

export const fmtLon = (x: number): string => `${Math.abs(x).toFixed(2)}°${x >= 0 ? 'E' : 'W'}`;

export const fmtKm = (x: number, digits = 0): string => `${fmt(x, digits)} km`;

export const fmtDuration = (seconds: number): string => {
  const h = Math.floor(seconds / 3600);
  const m = Math.floor((seconds % 3600) / 60);
  return `${h}h ${String(m).padStart(2, '0')}m`;
};

export const fmtTime = (seconds: number): string => {
  const s = Math.max(0, Math.floor(seconds));
  const h = Math.floor(s / 3600);
  const m = Math.floor((s % 3600) / 60);
  const sec = s % 60;
  return `${String(h).padStart(2, '0')}:${String(m).padStart(2, '0')}:${String(sec).padStart(2, '0')}`;
};

export const pad2 = (n: number): string => String(n).padStart(2, '0');

export const fmtDeg = (x: number, digits = 3): string => {
  const v = ((x % 360) + 360) % 360;
  const rounded = Number(v.toFixed(digits));
  return `${(rounded >= 360 ? 0 : v).toFixed(digits)}°`;
};
