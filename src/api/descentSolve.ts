import { solvePoweredDescent6Dof, type Descent6DofConfig } from '../sim/poweredDescent6dof';
import { findBody } from '../sim/descentPlanets';

/**
 * POST /api/descent/solve
 *
 * Runs the full 6-DOF SCvx powered-descent solver on the serverless runtime and
 * returns the benchmark metrics used by the EDGE API engine switcher. The
 * Python and Go descent modules remain parity kernels, so the edge solve runs
 * the same TypeScript solver as the browser instead of a divergent port.
 *
 * This module is bundled to `api/descent/solve.js` by
 * `scripts/build-edge-solve.mjs`; Vercel does not resolve imports into `src/`
 * from a serverless function on its own.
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

export default function handler(request: ApiRequest, response: ApiResponse): void {
  response.setHeader('Cache-Control', 'no-store');
  if (request.method !== 'POST') {
    response.status(405).json({ error: 'method not allowed; use POST' });
    return;
  }
  const body = isRecord(request.body) ? request.body : {};
  const diagnostics: Array<{ code: string; field: string; message: string }> = [];
  const bodyId = typeof body.body === 'string' ? body.body : 'moon';
  if (body.body !== undefined && typeof body.body !== 'string') {
    diagnostics.push({ code: 'DESCENT-BODY-TYPE', field: 'body', message: 'body must be a string' });
  }
  const bodyDefinition = findBody(bodyId);
  if (body.body !== undefined && bodyDefinition.id !== bodyId) {
    diagnostics.push({ code: 'DESCENT-BODY-UNKNOWN', field: 'body', message: `unknown body "${bodyId}"` });
  }
  const requestedSite = typeof body.site === 'string' ? body.site : bodyDefinition.sites[0].id;
  const site = bodyDefinition.sites.find((entry) => entry.id === requestedSite);
  if (body.site !== undefined && !site) {
    diagnostics.push({ code: 'DESCENT-SITE-UNKNOWN', field: 'site', message: `unknown site "${requestedSite}" for ${bodyDefinition.id}` });
  }
  const activeSite = site ?? bodyDefinition.sites[0];
  const bounded = (field: string, lo: number, hi: number, fallback: number, code: string): number => {
    const value = body[field];
    if (value === undefined) return fallback;
    if (typeof value !== 'number' || !Number.isFinite(value)) {
      diagnostics.push({ code: `DESCENT-${code}-TYPE`, field, message: `${field} must be a finite number` });
      return fallback;
    }
    if (value < lo || value > hi) {
      diagnostics.push({ code: `DESCENT-${code}-RANGE`, field, message: `${field} must be in [${lo}, ${hi}]` });
      return fallback;
    }
    return value;
  };
  const base = activeSite.config;
  const config: Descent6DofConfig = {
    ...base,
    nodes: Math.round(bounded('nodes', 4, 20, base.nodes ?? 10, 'NODES')),
    horizonS: bounded('horizonS', 30, 600, base.horizonS ?? 240, 'HORIZON'),
    scpIterations: Math.round(bounded('scpIterations', 1, 20, base.scpIterations ?? 10, 'SCP-ITERATIONS')),
    admmIterations: Math.round(bounded('admmIterations', 50, 1200, base.admmIterations ?? 400, 'ADMM-ITERATIONS')),
    terminalToleranceM: bounded('terminalToleranceM', 0.001, 10, base.terminalToleranceM ?? 0.05, 'TERMINAL-TOLERANCE'),
    engine: 'api',
  };
  if (diagnostics.length > 0) {
    response.status(400).json({ error: 'invalid descent request', diagnostics });
    return;
  }
  try {
    const solution = solvePoweredDescent6Dof(config);
    const terminalNode = solution.nodes[solution.nodes.length - 1];
    response.status(200).json({
      engine: 'edge-api',
      body: bodyDefinition.id,
      site: activeSite.id,
      solveTimeMs: solution.solveTimeMs,
      scpIterations: solution.scpIterations,
      terminalPolishSteps: solution.terminalPolishSteps,
      terminalMissCm: solution.terminalMissCm,
      terminalVelocityMS: solution.terminalVelocityMS,
      propellantKg: solution.propellantKg,
      maxTiltDeg: solution.maxTiltDeg,
      maxGimbalDeg: solution.maxGimbalDeg,
      minHazardClearanceM: Number.isFinite(solution.minHazardClearanceM) ? solution.minHazardClearanceM : null,
      pinpointGatePassed: solution.pinpointGatePassed,
      converged: solution.converged,
      terminalNode: {
        tS: terminalNode.tS,
        positionM: terminalNode.positionM,
        velocityMS: terminalNode.velocityMS,
        attitude: terminalNode.attitude,
        massKg: terminalNode.massKg,
      },
    });
  } catch (error) {
    response.status(500).json({ error: error instanceof Error ? error.message : 'descent solve failed' });
  }
}
