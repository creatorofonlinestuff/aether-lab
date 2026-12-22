import { parseTle, orbitToTle, validateTlePair, type ParsedTle } from '../export/tle';

/**
 * CelesTrak GP (General Perturbations) TLE feed with a deterministic cached
 * fallback. The live request is best-effort: CelesTrak may be unreachable,
 * rate-limited or blocked by CORS, in which case the app keeps working with a
 * cached mean-element snapshot generated from representative orbits.
 */
export interface TleFeedResult {
  group: string;
  sats: ParsedTle[];
  source: 'live' | 'cached';
  fetchedAt: number;
  error?: string;
}

export const CELESTRAK_GROUPS = ['stations', 'gps-ops', 'starlink', 'oneweb', 'active'] as const;
export type CelestrakGroup = (typeof CELESTRAK_GROUPS)[number];

const CELESTRAK_ENDPOINT = 'https://celestrak.org/NORAD/elements/gp.php';

interface CacheSpec {
  a: number;
  e: number;
  i: number;
  count: number;
  name: string;
}

const CACHE_SPECS: Record<CelestrakGroup, CacheSpec> = {
  stations: { a: 6778, e: 0.0004, i: 51.6, count: 6, name: 'CACHED-ISS' },
  'gps-ops': { a: 26560, e: 0.01, i: 55, count: 12, name: 'CACHED-GPS' },
  starlink: { a: 6921, e: 0.0002, i: 53, count: 24, name: 'CACHED-STARLINK' },
  oneweb: { a: 7587, e: 0.001, i: 87.9, count: 12, name: 'CACHED-ONEWEB' },
  active: { a: 7000, e: 0.001, i: 98, count: 18, name: 'CACHED-ACTIVE' },
};

/** Deterministic offline snapshot as TLE text (clearly labelled CACHED-*). */
export function cachedTleText(group: CelestrakGroup): string {
  const spec = CACHE_SPECS[group];
  const lines: string[] = [];
  for (let index = 0; index < spec.count; index++) {
    const orbit = {
      a: spec.a,
      e: spec.e,
      i: spec.i,
      raan: (index * 360) / spec.count,
      argp: (index * 47) % 360,
      M: (index * 113) % 360,
      epoch: 0,
    };
    const [name, line1, line2] = orbitToTle(`${spec.name}-${index + 1}`, orbit, {
      noradId: 91000 + index,
      elementNumber: index + 1,
    });
    lines.push(name, line1, line2);
  }
  return lines.join('\n');
}

export async function fetchCelestrakGroup(group: CelestrakGroup, timeoutMs = 6000): Promise<TleFeedResult> {
  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), timeoutMs);
  try {
    const response = await fetch(`${CELESTRAK_ENDPOINT}?GROUP=${encodeURIComponent(group)}&FORMAT=tle`, {
      signal: controller.signal,
      headers: { Accept: 'text/plain' },
    });
    if (!response.ok) throw new Error(`CelesTrak HTTP ${response.status}`);
    const text = await response.text();
    const sats = parseTle(text).filter((sat) => validateTlePair(sat.line1, sat.line2).valid);
    if (sats.length === 0) throw new Error('CelesTrak returned no parsable TLEs');
    return { group, sats, source: 'live', fetchedAt: Date.now() };
  } catch (error) {
    return {
      group,
      sats: parseTle(cachedTleText(group)),
      source: 'cached',
      fetchedAt: Date.now(),
      error: error instanceof Error ? error.message : String(error),
    };
  } finally {
    clearTimeout(timer);
  }
}
