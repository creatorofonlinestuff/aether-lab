import { describe, expect, it } from 'vitest';
import fixture from '../../../shared/sgp4-vectors.json';
import { isDeepSpace, sgp4, twoline2satrec } from '../sgp4';

interface VectorRow {
  tMin: number;
  r: number[];
  v: number[];
}

interface VectorCase {
  line1: string;
  line2: string;
  rows: VectorRow[];
}

const cases = fixture.cases as unknown as Record<string, VectorCase>;
const toleranceKm = fixture.toleranceKm;
const toleranceKmS = fixture.toleranceKmS;

describe('shared SGP4/SDP4 fixture (TypeScript kernel)', () => {
  for (const [name, entry] of Object.entries(cases)) {
    it(`${name} matches the Vallado reference within ${toleranceKm} km`, () => {
      const record = twoline2satrec(entry.line1, entry.line2);
      for (const row of entry.rows) {
        const result = sgp4(record, row.tMin);
        expect('error' in result, `${name} t=${row.tMin} returned error`).toBe(false);
        if ('error' in result) continue;
        const position = [result.position.x, result.position.y, result.position.z];
        const velocity = [result.velocity.x, result.velocity.y, result.velocity.z];
        position.forEach((value, axis) => {
          expect(Math.abs(value - row.r[axis]), `${name} t=${row.tMin} r[${axis}]`).toBeLessThanOrEqual(toleranceKm);
        });
        velocity.forEach((value, axis) => {
          expect(Math.abs(value - row.v[axis]), `${name} t=${row.tMin} v[${axis}]`).toBeLessThanOrEqual(toleranceKmS);
        });
      }
    });
  }

  it('selects the deep-space branch for Molniya and GEO', () => {
    expect(isDeepSpace(twoline2satrec(cases.MOLNIYA.line1, cases.MOLNIYA.line2))).toBe(true);
    expect(isDeepSpace(twoline2satrec(cases.GEO.line1, cases.GEO.line2))).toBe(true);
    expect(isDeepSpace(twoline2satrec(cases.LEO_ISS.line1, cases.LEO_ISS.line2))).toBe(false);
  });
});
