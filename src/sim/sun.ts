import type { Vec3 } from './vec';

/** Sun direction in ECI (z = north) as a slow function of mission time. */
export function sunDirectionAt(clockSeconds: number): Vec3 {
  const yearAngle = 0.6 + clockSeconds * ((Math.PI * 2) / (365.25 * 86400));
  const declination = 0.32;
  const x = Math.cos(yearAngle) * Math.cos(declination);
  const y = Math.sin(yearAngle) * Math.cos(declination);
  const z = Math.sin(declination);
  const n = Math.hypot(x, y, z);
  return [x / n, y / n, z / n];
}
