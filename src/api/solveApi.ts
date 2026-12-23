import descentHandler from './descentSolve';
import { screenConjunctions, type ConjunctionObject } from '../sim/conjunction';

/**
 * POST /api/solve
 *
 * Unified serverless solver endpoint:
 * - `{ kind: 'descent', body?, site?, ... }` delegates to the 6-DOF powered
 *   descent handler (`/api/descent/solve`).
 * - `{ kind: 'conjunction', objects: [{ line1, line2, covarianceKm? }], horizonS?,
 *   thresholdKm?, hardBodyKm?, positionSigmaKm? }` runs SGP4/SDP4 conjunction
 *   screening with B-plane collision probability.
 *
 * Every response carries `X-Solver-Runtime` and `X-Solve-Ms` diagnostic
 * headers. This module is bundled to `api/solve.js` by
 * `scripts/build-edge-solve.mjs`.
 */
interface ApiRequest {
  method?: string;
  body?: unknown;
}

interface ApiResponse {
  status(code: number): ApiResponse;
  json(body: unknown): void;
  setHeader(name: string, value: string): void;
}

const isRecord = (value: unknown): value is Record<string, unknown> =>
  typeof value === 'object' && value !== null && !Array.isArray(value);

const bounded = (
  body: Record<string, unknown>,
  field: string,
  lo: number,
  hi: number,
  fallback: number,
  diagnostics: Array<{ code: string; field: string; message: string }>,
): number => {
  const value = body[field];
  if (value === undefined) return fallback;
  if (typeof value !== 'number' || !Number.isFinite(value)) {
    diagnostics.push({ code: `SOLVE-${field.toUpperCase()}-TYPE`, field, message: `${field} must be a finite number` });
    return fallback;
  }
  if (value < lo || value > hi) {
    diagnostics.push({ code: `SOLVE-${field.toUpperCase()}-RANGE`, field, message: `${field} must be in [${lo}, ${hi}]` });
    return fallback;
  }
  return value;
};

export default function handler(request: ApiRequest, response: ApiResponse): void {
  const started = typeof performance !== 'undefined' ? performance.now() : Date.now();
  response.setHeader('Cache-Control', 'no-store');
  response.setHeader('X-Solver-Runtime', 'typescript');
  if (request.method !== 'POST') {
    response.status(405).json({ error: 'method not allowed; use POST' });
    return;
  }
  const body = isRecord(request.body) ? request.body : {};
  const kind = typeof body.kind === 'string' ? body.kind : 'descent';

  if (kind === 'descent') {
    // Delegate to the 6-DOF handler, timing the response it writes.
    const wrapped: ApiResponse = {
      status(code: number) {
        response.status(code);
        return wrapped;
      },
      json(payload: unknown) {
        response.setHeader('X-Solve-Ms', (performance.now() - started).toFixed(1));
        response.json(payload);
      },
      setHeader(name: string, value: string) {
        response.setHeader(name, value);
      },
    };
    descentHandler(request, wrapped);
    return;
  }

  if (kind !== 'conjunction') {
    response.status(400).json({ error: `unsupported kind "${kind}"`, diagnostics: [{ code: 'SOLVE-KIND-UNKNOWN', field: 'kind', message: 'kind must be "descent" or "conjunction"' }] });
    return;
  }

  const diagnostics: Array<{ code: string; field: string; message: string }> = [];
  const rawObjects = Array.isArray(body.objects) ? body.objects : [];
  if (rawObjects.length < 2 || rawObjects.length > 64) {
    diagnostics.push({ code: 'SOLVE-OBJECTS-RANGE', field: 'objects', message: 'objects must contain 2 to 64 entries' });
  }
  const objects: ConjunctionObject[] = [];
  rawObjects.slice(0, 64).forEach((entry, index) => {
    if (!isRecord(entry)) {
      diagnostics.push({ code: 'SOLVE-OBJECT-TYPE', field: `objects[${index}]`, message: 'object must be a record' });
      return;
    }
    const line1 = typeof entry.line1 === 'string' ? entry.line1 : '';
    const line2 = typeof entry.line2 === 'string' ? entry.line2 : '';
    if (line1.length < 63 || !line1.startsWith('1 ') || line2.length < 63 || !line2.startsWith('2 ')) {
      diagnostics.push({ code: 'SOLVE-TLE-INVALID', field: `objects[${index}]`, message: 'line1/line2 must be TLE strings' });
      return;
    }
    let covarianceKm: [number, number, number] | undefined;
    if (entry.covarianceKm !== undefined) {
      const values = entry.covarianceKm;
      if (!Array.isArray(values) || values.length !== 3 || values.some((value) => typeof value !== 'number' || !Number.isFinite(value) || value <= 0)) {
        diagnostics.push({ code: 'SOLVE-COVARIANCE-INVALID', field: `objects[${index}].covarianceKm`, message: 'covarianceKm must be three positive numbers' });
      } else {
        covarianceKm = [values[0], values[1], values[2]] as [number, number, number];
      }
    }
    objects.push({
      id: typeof entry.id === 'string' ? entry.id : `OBJ-${index}`,
      name: typeof entry.name === 'string' ? entry.name : `OBJECT ${index}`,
      line1,
      line2,
      covarianceKm,
    });
  });
  if (diagnostics.length > 0) {
    response.status(400).json({ error: 'invalid conjunction request', diagnostics });
    return;
  }
  try {
    const events = screenConjunctions(objects, {
      horizonS: bounded(body, 'horizonS', 600, 172800, 5400, diagnostics),
      thresholdKm: bounded(body, 'thresholdKm', 0.1, 100, 5, diagnostics),
      hardBodyKm: bounded(body, 'hardBodyKm', 0.001, 1, 0.01, diagnostics),
      positionSigmaKm: bounded(body, 'positionSigmaKm', 0.01, 100, 0.5, diagnostics),
      samples: Math.round(bounded(body, 'samples', 16, 600, 180, diagnostics)),
    });
    if (diagnostics.length > 0) {
      response.status(400).json({ error: 'invalid conjunction request', diagnostics });
      return;
    }
    response.setHeader('X-Solve-Ms', (performance.now() - started).toFixed(1));
    response.status(200).json({
      kind: 'conjunction',
      runtime: 'typescript',
      objects: objects.length,
      count: events.length,
      events: events.slice(0, 32).map((event) => ({
        primaryId: event.primaryId,
        secondaryId: event.secondaryId,
        primaryName: event.primaryName,
        secondaryName: event.secondaryName,
        tcaS: event.tcaS,
        missKm: event.missKm,
        relativeVelocityKmS: event.relativeVelocityKmS,
        probability: event.probability,
        hardBodyKm: event.hardBodyKm,
        bPlane: {
          xiKm: event.bPlane.xiKm,
          zetaKm: event.bPlane.zetaKm,
          majorSigmaKm: event.bPlane.majorSigmaKm,
          minorSigmaKm: event.bPlane.minorSigmaKm,
          angleRad: event.bPlane.angleRad,
        },
        sgp4: event.sgp4,
      })),
    });
  } catch (error) {
    response.status(500).json({ error: error instanceof Error ? error.message : 'conjunction solve failed' });
  }
}
