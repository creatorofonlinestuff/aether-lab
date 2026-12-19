import type { MeshEndpoint, MeshSatellite, RouteResult } from '../sim/meshRouter';
import type { LaunchRequest, LaunchResponse } from '../sim/launchOptimizer';

const DEFAULT_TIMEOUT_MS = 1200;

async function postJson<T>(url: string, body: unknown, timeoutMs = DEFAULT_TIMEOUT_MS): Promise<T> {
  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), timeoutMs);
  try {
    const response = await fetch(url, {
      method: 'POST',
      headers: { 'content-type': 'application/json' },
      body: JSON.stringify(body),
      signal: controller.signal,
    });
    if (!response.ok) throw new Error(`HTTP ${response.status}`);
    return (await response.json()) as T;
  } finally {
    clearTimeout(timer);
  }
}

const isFiniteNumber = (x: unknown): x is number => typeof x === 'number' && Number.isFinite(x);

function validateRoute(data: unknown): RouteResult | null {
  if (!data || typeof data !== 'object') return null;
  const d = data as Record<string, unknown>;
  if (!Array.isArray(d.path) || !d.path.every((p) => typeof p === 'string')) return null;
  if (!isFiniteNumber(d.totalKm) || !isFiniteNumber(d.latencyMs)) return null;
  if (!Array.isArray(d.legs)) return null;
  const legs = d.legs.filter(
    (l): l is { from: string; to: string; distanceKm: number; latencyMs: number } =>
      !!l && typeof l === 'object' && typeof (l as Record<string, unknown>).from === 'string' &&
      typeof (l as Record<string, unknown>).to === 'string' &&
      isFiniteNumber((l as Record<string, unknown>).distanceKm) &&
      isFiniteNumber((l as Record<string, unknown>).latencyMs),
  );
  if (legs.length !== d.legs.length) return null;
  return {
    from: typeof d.from === 'string' ? d.from : '',
    to: typeof d.to === 'string' ? d.to : '',
    reachable: d.reachable === true,
    path: d.path,
    totalKm: d.totalKm,
    latencyMs: d.latencyMs,
    legs,
  };
}

export async function routeViaGoMesh(
  from: MeshEndpoint,
  to: MeshEndpoint,
  satellites: MeshSatellite[],
  maxRangeKm: number,
): Promise<RouteResult | null> {
  try {
    const data = await postJson<unknown>('/api/go/mesh-router', { from, to, satellites, maxRangeKm });
    return validateRoute(data);
  } catch {
    return null;
  }
}

export async function optimizeViaPython(req: LaunchRequest): Promise<LaunchResponse | null> {
  try {
    const data = await postJson<Record<string, unknown>>('/api/py/launch_optimizer', req);
    if (!isFiniteNumber(data.totalDeltaVKmS) || !isFiniteNumber(data.azimuthDeg as number) && data.azimuthDeg !== null) {
      return null;
    }
    return data as unknown as LaunchResponse;
  } catch {
    return null;
  }
}
