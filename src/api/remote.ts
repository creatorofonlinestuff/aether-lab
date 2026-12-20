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
    const data = await postJson<unknown>('/api/go/mesh-router', { from, to, satellites, maxRangeKm }, 8000);
    return validateRoute(data);
  } catch {
    return null;
  }
}

export async function optimizeViaPython(req: LaunchRequest): Promise<LaunchResponse | null> {
  try {
    const data = await postJson<Record<string, unknown>>('/api/py/launch_optimizer', req, 8000);
    if (!isFiniteNumber(data.totalDeltaVKmS) || !isFiniteNumber(data.azimuthDeg as number) && data.azimuthDeg !== null) {
      return null;
    }
    return data as unknown as LaunchResponse;
  } catch {
    return null;
  }
}

export interface PhaseResponse {
  points: { x1: number; x2: number }[];
  switchingCurve: { x1: number; x2: number }[];
  controls: number[];
  switches: number;
  finalTime: number;
  finalError: number;
  timeToGo: number;
}

export async function optimalControlViaGo(x1: number, x2: number, dt = 0.002): Promise<PhaseResponse | null> {
  try {
    const data = await postJson<PhaseResponse>('/api/optimal-control', { x1, x2, dt }, 8000);
    if (!Array.isArray(data.points) || !Array.isArray(data.switchingCurve) || !isFiniteNumber(data.finalTime)) return null;
    return data;
  } catch {
    return null;
  }
}

export interface MonteCarloResponse {
  mean: [number, number, number];
  stdDevKm: [number, number, number];
  semiMajor3SigmaKm: number;
  semiMinor3SigmaKm: number;
  angleDeg: number;
  containedFraction: number;
  samples: [number, number, number][];
  elapsedMicros: number;
}

export async function monteCarloViaGo(input: {
  r: [number, number, number];
  v: [number, number, number];
  sigmaPosKm: number;
  sigmaVelKmS: number;
  samples: number;
  dt: number;
  seed: number;
}): Promise<MonteCarloResponse | null> {
  try {
    const data = await postJson<MonteCarloResponse>('/api/monte-carlo', input, 8000);
    if (!isFiniteNumber(data.semiMajor3SigmaKm) || !Array.isArray(data.samples)) return null;
    return data;
  } catch {
    return null;
  }
}

export interface KalmanResponse {
  estimate: number[];
  covarianceTrace: number;
  positionSigmaKm: number;
  traceHistory: number[];
  updates: number;
}

export async function kalmanViaPython(payload: {
  state: number[];
  measurements: { ground: [number, number, number]; rangeKm: number; rangeRateKmS: number; dt: number }[];
}): Promise<KalmanResponse | null> {
  try {
    const data = await postJson<KalmanResponse>('/api/py/kalman_orbit', payload, 8000);
    if (!Array.isArray(data.estimate) || !isFiniteNumber(data.positionSigmaKm)) return null;
    return data;
  } catch {
    return null;
  }
}

export interface CopilotPatch {
  command: string;
  rationale: string;
}

export interface CopilotResponse {
  status: string;
  margins: Record<string, number | string>;
  patches: CopilotPatch[];
  summary: string;
}

export async function copilotViaPython(payload: Record<string, number>): Promise<CopilotResponse | null> {
  try {
    const data = await postJson<CopilotResponse>('/api/py/gnc_copilot', payload, 8000);
    if (!Array.isArray(data.patches) || typeof data.status !== 'string') return null;
    return data;
  } catch {
    return null;
  }
}
