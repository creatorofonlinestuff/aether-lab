import { describe, expect, it } from 'vitest';
import handler from '../src/api/descentSolve';

interface Captured {
  statusCode: number;
  payload: unknown;
}

const call = (method: string, body: unknown): Captured => {
  const captured: Captured = { statusCode: 0, payload: null };
  const response = {
    status(code: number) {
      captured.statusCode = code;
      return response;
    },
    json(payload: unknown) {
      captured.payload = payload;
    },
    setHeader() {
      /* no-op in the test double */
    },
  };
  handler({ method, body }, response);
  return captured;
};

describe('POST /api/descent/solve', () => {
  it('solves a lunar preset with the full SCvx pipeline', () => {
    const result = call('POST', { body: 'moon', site: 'shackleton' });
    expect(result.statusCode).toBe(200);
    const payload = result.payload as Record<string, unknown>;
    expect(payload.body).toBe('moon');
    expect(payload.site).toBe('shackleton');
    expect(Number(payload.terminalMissCm)).toBeLessThan(5);
    expect(payload.pinpointGatePassed).toBe(true);
  }, 120000);

  it('rejects non-POST requests', () => {
    const result = call('GET', null);
    expect(result.statusCode).toBe(405);
  });

  it('clamps out-of-range overrides instead of trusting the client', () => {
    const result = call('POST', { body: 'earth', site: 'asds', nodes: 9999, horizonS: -5, admmIterations: 1e9, terminalToleranceM: -1 });
    expect(result.statusCode).toBe(200);
    const payload = result.payload as Record<string, unknown>;
    expect(Number(payload.solveTimeMs)).toBeGreaterThan(0);
    expect(Number.isFinite(Number(payload.terminalMissCm))).toBe(true);
  }, 120000);
});
