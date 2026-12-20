import { describe, expect, it } from 'vitest';
import { constellationToTle, orbitToTle, parseTle, tleChecksum } from '../tle';

const orbit = { a: 7000, e: 0.0012, i: 0.9, raan: 1.2, argp: 0.4, M: 2.2, epoch: 0 };

describe('NORAD TLE export', () => {
  const [name, line1, line2] = orbitToTle('AETHER-1', orbit, { noradId: 90201, epochDay: 42.5, epochYear: 26 });

  it('emits the three standard lines with 69-character element lines', () => {
    expect(name.startsWith('0 ')).toBe(true);
    expect(line1).toHaveLength(69);
    expect(line2).toHaveLength(69);
    expect(line1.startsWith('1 90201U')).toBe(true);
    expect(line2.startsWith('2 90201')).toBe(true);
  });

  it('appends valid modulo-10 checksums', () => {
    expect(tleChecksum(line1.slice(0, 68))).toBe(Number(line1[68]));
    expect(tleChecksum(line2.slice(0, 68))).toBe(Number(line2[68]));
  });

  it('encodes the orbital elements', () => {
    const inclination = Number(line2.slice(8, 16));
    expect(inclination).toBeCloseTo((0.9 * 180) / Math.PI, 3);
    const meanMotion = Number(line2.slice(52, 63));
    const expected = ((Math.sqrt(398600.4418 / 7000 ** 3) * 86400) / (2 * Math.PI));
    expect(meanMotion).toBeCloseTo(expected, 6);
    expect(line2.slice(26, 33)).toBe('0012000');
  });

  it('exports whole constellations', () => {
    const sats = [
      { id: 'A', name: 'SAT-A', kind: 'leo' as const, color: '#fff', orbit, massKg: 1, alive: true },
      { id: 'B', name: 'SAT-B', kind: 'leo' as const, color: '#fff', orbit, massKg: 1, alive: true },
    ];
    const text = constellationToTle(sats, 90300);
    expect(text.split('\n')).toHaveLength(6);
    expect(text).toContain('1 90300U');
    expect(text).toContain('1 90301U');
  });
});

describe('NORAD TLE import', () => {
  it('round-trips an exported TLE back to orbital elements', () => {
    const parsed = parseTle(orbitToTle('AETHER-1', orbit, { noradId: 90201, epochDay: 42.5 }).join('\n'));
    expect(parsed).toHaveLength(1);
    expect(parsed[0].name).toBe('AETHER-1');
    expect(parsed[0].noradId).toBe(90201);
    expect(parsed[0].orbit.a).toBeCloseTo(orbit.a, 1);
    expect(parsed[0].orbit.e).toBeCloseTo(orbit.e, 6);
    expect(parsed[0].orbit.i).toBeCloseTo(orbit.i, 4);
    expect(parsed[0].orbit.raan).toBeCloseTo(orbit.raan, 4);
    expect(parsed[0].orbit.argp).toBeCloseTo(orbit.argp, 4);
    expect(parsed[0].orbit.M).toBeCloseTo(orbit.M, 4);
  });

  it('parses a multi-satellite constellation export', () => {
    const sats = [
      { id: 'A', name: 'SAT-A', kind: 'leo' as const, color: '#fff', orbit, massKg: 1, alive: true },
      { id: 'B', name: 'SAT-B', kind: 'leo' as const, color: '#fff', orbit, massKg: 1, alive: true },
    ];
    const parsed = parseTle(constellationToTle(sats, 90300));
    expect(parsed).toHaveLength(2);
    expect(parsed.map((p) => p.name)).toEqual(['SAT-A', 'SAT-B']);
  });

  it('ignores malformed input', () => {
    expect(parseTle('not a tle')).toHaveLength(0);
    expect(parseTle('')).toHaveLength(0);
    expect(parseTle('1 broken\n2 also broken')).toHaveLength(0);
  });
});
