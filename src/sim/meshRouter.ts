import { C_LIGHT_KM_S, R_EARTH } from './constants';
import { dot, norm, sub, type Vec3 } from './vec';

export interface MeshSatellite {
  id: string;
  pos: Vec3;
}

export interface MeshEndpoint {
  id: string;
  pos: Vec3;
}

export interface MeshOptions {
  maxRangeKm: number;
  earthRadiusKm?: number;
}

export interface RouteLeg {
  from: string;
  to: string;
  distanceKm: number;
  latencyMs: number;
}

export interface RouteResult {
  from: string;
  to: string;
  reachable: boolean;
  path: string[];
  totalKm: number;
  latencyMs: number;
  legs: RouteLeg[];
}

export const lightTimeMs = (distanceKm: number): number => (distanceKm / C_LIGHT_KM_S) * 1000;

/**
 * Ray-sphere intersection for the segment p->q. Returns true when the Earth
 * blocks the line of sight (the segment passes through the sphere).
 */
export function segmentOccludedBySphere(p: Vec3, q: Vec3, radiusKm = R_EARTH): boolean {
  const d = sub(q, p);
  const a = dot(d, d);
  if (a < 1e-12) return false;
  const b = 2 * dot(p, d);
  const c = dot(p, p) - radiusKm * radiusKm;
  const discriminant = b * b - 4 * a * c;
  if (discriminant <= 0) return false;
  const sqrtDisc = Math.sqrt(discriminant);
  const t1 = (-b - sqrtDisc) / (2 * a);
  const t2 = (-b + sqrtDisc) / (2 * a);
  const tEnter = Math.max(0, Math.min(t1, t2));
  const tExit = Math.min(1, Math.max(t1, t2));
  if (tExit - tEnter > 0.02) return true;
  const mid = [p[0] + d[0] / 2, p[1] + d[1] / 2, p[2] + d[2] / 2] as Vec3;
  return dot(mid, mid) < radiusKm * radiusKm;
}

export function hasLineOfSight(a: Vec3, b: Vec3, earthRadiusKm = R_EARTH): boolean {
  return !segmentOccludedBySphere(a, b, earthRadiusKm * 0.9995);
}

/** Ground-to-satellite visibility also requires positive elevation. */
export function groundHasLineOfSight(ground: Vec3, sat: Vec3, earthRadiusKm = R_EARTH): boolean {
  if (dot(sub(sat, ground), ground) <= 0) return false;
  return hasLineOfSight(ground, sat, earthRadiusKm);
}

/**
 * Dijkstra over the laser mesh. Nodes: endpoints + satellites. Edges exist when
 * within range and unoccluded by the Earth; weight = light-time (d / c).
 */
export function routeBetween(
  from: MeshEndpoint,
  to: MeshEndpoint,
  satellites: MeshSatellite[],
  options: MeshOptions,
): RouteResult {
  const earthRadius = options.earthRadiusKm ?? R_EARTH;
  const nodes: { id: string; pos: Vec3; ground: boolean }[] = [
    { id: from.id, pos: from.pos, ground: true },
    ...satellites.map((s) => ({ id: s.id, pos: s.pos, ground: false })),
    { id: to.id, pos: to.pos, ground: true },
  ];
  const n = nodes.length;
  const dist = new Float64Array(n).fill(Infinity);
  const prev = new Int32Array(n).fill(-1);
  const visited = new Uint8Array(n);
  dist[0] = 0;

  const edgeAllowed = (i: number, j: number): number => {
    const a = nodes[i];
    const b = nodes[j];
    const d = norm(sub(b.pos, a.pos));
    if (d > options.maxRangeKm || d < 1e-6) return -1;
    if (a.ground || b.ground) {
      const ground = a.ground ? a.pos : b.pos;
      const sat = a.ground ? b.pos : a.pos;
      if (!groundHasLineOfSight(ground, sat, earthRadius)) return -1;
    } else if (!hasLineOfSight(a.pos, b.pos, earthRadius)) {
      return -1;
    }
    return d;
  };

  for (let iter = 0; iter < n; iter++) {
    let u = -1;
    let best = Infinity;
    for (let k = 0; k < n; k++) {
      if (!visited[k] && dist[k] < best) {
        best = dist[k];
        u = k;
      }
    }
    if (u === -1) break;
    visited[u] = 1;
    if (u === n - 1) break;
    for (let v = 0; v < n; v++) {
      if (visited[v]) continue;
      const d = edgeAllowed(u, v);
      if (d < 0) continue;
      const candidate = dist[u] + d;
      if (candidate < dist[v]) {
        dist[v] = candidate;
        prev[v] = u;
      }
    }
  }

  const reachable = isFinite(dist[n - 1]);
  const pathIndices: number[] = [];
  if (reachable) {
    let cur = n - 1;
    while (cur !== -1) {
      pathIndices.unshift(cur);
      cur = prev[cur];
    }
  }
  const legs: RouteLeg[] = [];
  for (let k = 1; k < pathIndices.length; k++) {
    const a = nodes[pathIndices[k - 1]];
    const b = nodes[pathIndices[k]];
    const distanceKm = norm(sub(b.pos, a.pos));
    legs.push({ from: a.id, to: b.id, distanceKm, latencyMs: lightTimeMs(distanceKm) });
  }
  const totalKm = reachable ? dist[n - 1] : 0;
  return {
    from: from.id,
    to: to.id,
    reachable,
    path: pathIndices.map((idx) => nodes[idx].id),
    totalKm,
    latencyMs: lightTimeMs(totalKm),
    legs,
  };
}
