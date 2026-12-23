import { describe, expect, it } from 'vitest';
import handler from '../src/api/solveApi';
import fixture from '../shared/rtn-conjunction-vectors.json';

interface Captured {
  statusCode: number;
  payload: unknown;
  headers: Record<string, string>;
}

const call = (method: string, body: unknown): Captured => {
  const captured: Captured = { statusCode: 0, payload: null, headers: {} };
  const response = {
    status(code: number) {
      captured.statusCode = code;
      return response;
    },
    json(payload: unknown) {
      captured.payload = payload;
    },
    setHeader(name: string, value: string) {
      captured.headers[name] = value;
    },
  };
  handler({ method, body }, response);
  return captured;
};

const scenario = fixture.scenarios[0] as unknown as { line1: string; line2Primary: string; line2Secondary: string };

describe('POST /api/solve', () => {
  it('screens a conjunction pair and returns B-plane geometry', () => {
    const result = call('POST', {
      kind: 'conjunction',
      objects: [
        { id: 'PRIMARY', line1: scenario.line1, line2: scenario.line2Primary, covarianceKm: [1.5, 2.0, 1.0] },
        { id: 'SECONDARY', line1: scenario.line1, line2: scenario.line2Secondary, covarianceKm: [1.8, 2.4, 1.2] },
      ],
      horizonS: 10800,
      thresholdKm: 50,
      samples: 120,
    });
    expect(result.statusCode).toBe(200);
    expect(result.headers['X-Solver-Runtime']).toBe('typescript');
    expect(result.headers['X-Solve-Ms']).toBeDefined();
    const payload = result.payload as { kind: string; count: number; events: Array<Record<string, unknown>> };
    expect(payload.kind).toBe('conjunction');
    expect(payload.count).toBeGreaterThanOrEqual(1);
    const event = payload.events[0] as { missKm: number; probability: number; bPlane: { majorSigmaKm: number } };
    expect(event.missKm).toBeLessThan(50);
    expect(event.probability).toBeGreaterThanOrEqual(0);
    expect(event.bPlane.majorSigmaKm).toBeGreaterThan(0);
  }, 120000);

  it('delegates descent requests to the 6-DOF solver', () => {
    const result = call('POST', { kind: 'descent', body: 'moon', site: 'shackleton' });
    expect(result.statusCode).toBe(200);
    expect(result.headers['X-Solve-Ms']).toBeDefined();
    const payload = result.payload as Record<string, unknown>;
    expect(payload.body).toBe('moon');
    expect(Number(payload.terminalMissCm)).toBeLessThan(5);
  }, 120000);

  it('rejects malformed TLEs with diagnostics', () => {
    const result = call('POST', { kind: 'conjunction', objects: [{ line1: '1 bad', line2: '2 bad' }, { line1: '1 bad', line2: '2 bad' }] });
    expect(result.statusCode).toBe(400);
    const diagnostics = (result.payload as { diagnostics: Array<{ code: string }> }).diagnostics;
    expect(diagnostics.map((entry) => entry.code)).toContain('SOLVE-TLE-INVALID');
  });

  it('rejects out-of-range screening options', () => {
    const result = call('POST', {
      kind: 'conjunction',
      objects: [
        { line1: scenario.line1, line2: scenario.line2Primary },
        { line1: scenario.line1, line2: scenario.line2Secondary },
      ],
      horizonS: 1,
    });
    expect(result.statusCode).toBe(400);
    expect((result.payload as { diagnostics: Array<{ code: string }> }).diagnostics.map((entry) => entry.code)).toContain('SOLVE-HORIZONS-RANGE');
  });

  it('rejects non-POST requests', () => {
    expect(call('GET', null).statusCode).toBe(405);
  });
});
