import type { Vec3 } from '../sim/vec';

export interface MonteCarloOverlay {
  version: number;
  center: Vec3 | null;
  u: Vec3;
  v: Vec3;
  semiMajorKm: number;
  semiMinorKm: number;
  magnification: number;
}

export const MC_OVERLAY_MAGNIFICATION = 120;

export const mcOverlay: MonteCarloOverlay = {
  version: 0,
  center: null,
  u: [1, 0, 0],
  v: [0, 1, 0],
  semiMajorKm: 0,
  semiMinorKm: 0,
  magnification: MC_OVERLAY_MAGNIFICATION,
};

export function setMonteCarloOverlay(data: {
  center: Vec3;
  u: Vec3;
  v: Vec3;
  semiMajorKm: number;
  semiMinorKm: number;
}): void {
  mcOverlay.center = data.center;
  mcOverlay.u = data.u;
  mcOverlay.v = data.v;
  mcOverlay.semiMajorKm = data.semiMajorKm;
  mcOverlay.semiMinorKm = data.semiMinorKm;
  mcOverlay.version++;
}

export function clearMonteCarloOverlay(): void {
  mcOverlay.center = null;
  mcOverlay.version++;
}

/** 3σ ellipse points in ECI km, magnified for visibility at globe scale. */
export function ellipsePointsKm(overlay: MonteCarloOverlay, segments = 96): Vec3[] {
  if (!overlay.center) return [];
  const a = overlay.semiMajorKm * overlay.magnification;
  const b = overlay.semiMinorKm * overlay.magnification;
  const points: Vec3[] = [];
  for (let k = 0; k <= segments; k++) {
    const angle = (k / segments) * Math.PI * 2;
    const du = Math.cos(angle) * a;
    const dv = Math.sin(angle) * b;
    points.push([
      overlay.center[0] + overlay.u[0] * du + overlay.v[0] * dv,
      overlay.center[1] + overlay.u[1] * du + overlay.v[1] * dv,
      overlay.center[2] + overlay.u[2] * du + overlay.v[2] * dv,
    ]);
  }
  return points;
}
