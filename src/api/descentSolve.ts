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

const bounded = (value: unknown, lo: number, hi: number, fallback: number): number => {
  if (typeof value !== 'number' || !Number.isFinite(value)) return fallback;
  return Math.min(hi, Math.max(lo, value));
};

export default function handler(request: ApiRequest, response: ApiResponse): void {
  response.setHeader('Cache-Control', 'no-store');
  if (request.method !== 'POST') {
    response.status(405).json({ error: 'method not allowed; use POST' });
    return;
  }
  const body = isRecord(request.body) ? request.body : {};
  const bodyId = typeof body.body === 'string' ? body.body : 'moon';
  const bodyDefinition = findBody(bodyId);
  const requestedSite = typeof body.site === 'string' ? body.site : bodyDefinition.sites[0].id;
  const site = bodyDefinition.sites.find((entry) => entry.id === requestedSite) ?? bodyDefinition.sites[0];
  const base = site.config;
  const config: Descent6DofConfig = {
    ...base,
    nodes: Math.round(bounded(body.nodes, 4, 20, base.nodes ?? 10)),
    horizonS: bounded(body.horizonS, 30, 600, base.horizonS ?? 240),
    scpIterations: Math.round(bounded(body.scpIterations, 1, 20, base.scpIterations ?? 10)),
    admmIterations: Math.round(bounded(body.admmIterations, 50, 1200, base.admmIterations ?? 400)),
    terminalToleranceM: bounded(body.terminalToleranceM, 0.001, 10, base.terminalToleranceM ?? 0.05),
    engine: 'api',
  };
  try {
    const solution = solvePoweredDescent6Dof(config);
    const terminalNode = solution.nodes[solution.nodes.length - 1];
    response.status(200).json({
      engine: 'edge-api',
      body: bodyDefinition.id,
      site: site.id,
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
