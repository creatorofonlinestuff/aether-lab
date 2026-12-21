/// <reference types="node" />
import { readFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import {
  decodeEphemeris,
  decodeEphemerisAt,
  decodeEphemerisRange,
  encodeEphemeris,
  ephemerisCompression,
  ephemerisCount,
  ephemerisScales,
  zigzagDecode,
  zigzagEncode,
} from '../ephemerisCodec';

const MU = 398600.4418;
const RADIUS = 6878.137;

function circularEphemeris(count = 2000): number[][] {
  const period = 2 * Math.PI * Math.sqrt(RADIUS ** 3 / MU);
  const omega = (2 * Math.PI) / period;
  const speed = Math.sqrt(MU / RADIUS);
  return Array.from({ length: count }, (_, k) => {
    const t = (k * period) / count;
    return [
      RADIUS * Math.cos(omega * t),
      RADIUS * Math.sin(omega * t),
      120 * Math.sin(2 * omega * t),
      -speed * Math.sin(omega * t),
      speed * Math.cos(omega * t),
      240 * omega * Math.cos(2 * omega * t),
    ];
  });
}

const SCALES = [1e-3, 1e-3, 1e-3, 1e-6, 1e-6, 1e-6];

describe('zigzag', () => {
  it('round-trips signed values', () => {
    for (const value of [0, 1, -1, 7, -7, 123456, -123456, 2 ** 30, -(2 ** 30)]) {
      expect(zigzagDecode(zigzagEncode(value))).toBe(value);
    }
    expect(zigzagEncode(0)).toBe(0);
    expect(zigzagEncode(-1)).toBe(1);
    expect(zigzagEncode(1)).toBe(2);
  });

  it('rejects values outside the safe residual range', () => {
    expect(() => zigzagEncode(2 ** 33)).toThrow();
  });
});

describe('ephemeris codec', () => {
  const samples = circularEphemeris();
  const buffer = encodeEphemeris(samples, { scales: SCALES });

  it('round-trips within half a quantization step', () => {
    const decoded = decodeEphemeris(buffer);
    expect(decoded).toHaveLength(samples.length);
    for (let k = 0; k < samples.length; k++)
      for (let c = 0; c < 6; c++) expect(Math.abs(decoded[k][c] - samples[k][c])).toBeLessThanOrEqual(SCALES[c] / 2 + 1e-12);
  });

  it('cuts the wire payload by more than 80 percent', () => {
    const reduction = ephemerisCompression(samples, buffer);
    expect(reduction).toBeGreaterThan(0.8);
  });

  it('supports O(1) random access over the compressed buffer', () => {
    const full = decodeEphemeris(buffer);
    for (let trial = 0; trial < 120; trial++) {
      const index = (trial * 977) % samples.length;
      const direct = decodeEphemerisAt(buffer, index);
      for (let c = 0; c < 6; c++) expect(direct[c]).toBe(full[index][c]);
    }
    expect(() => decodeEphemerisAt(buffer, samples.length)).toThrow();
    expect(() => decodeEphemerisAt(buffer, -1)).toThrow();
  });

  it('decodes arbitrary ranges without touching other blocks', () => {
    const full = decodeEphemeris(buffer);
    for (const [start, end] of [
      [0, 5],
      [1, 66],
      [63, 190],
      [1990, 2000],
      [777, 778],
    ]) {
      const range = decodeEphemerisRange(buffer, start, end);
      expect(range).toHaveLength(end - start);
      for (let k = 0; k < range.length; k++)
        for (let c = 0; c < 6; c++) expect(range[k][c]).toBe(full[start + k][c]);
    }
  });

  it('records the header metadata', () => {
    expect(ephemerisCount(buffer)).toBe(samples.length);
    expect(ephemerisScales(buffer)).toEqual(SCALES);
  });

  it('handles small block sizes and odd lengths', () => {
    const odd = circularEphemeris(133);
    const small = encodeEphemeris(odd, { scales: SCALES, blockSize: 8 });
    const decoded = decodeEphemeris(small);
    expect(decoded).toHaveLength(133);
    for (let k = 0; k < odd.length; k++)
      for (let c = 0; c < 6; c++) expect(Math.abs(decoded[k][c] - odd[k][c])).toBeLessThanOrEqual(SCALES[c] / 2 + 1e-12);
    const random = decodeEphemerisAt(small, 132);
    expect(random[0]).toBe(decoded[132][0]);
  });

  it('derives default scales for unspecified channels', () => {
    const bufferDefault = encodeEphemeris(samples);
    const decoded = decodeEphemeris(bufferDefault);
    expect(decoded).toHaveLength(samples.length);
    for (let k = 0; k < 50; k++) expect(Math.abs(decoded[k][0] - samples[k][0])).toBeLessThan(1);
  });

  it('handles a single channel', () => {
    const single = Array.from({ length: 500 }, (_, k) => [Math.sin(k / 40) * 1000]);
    const encoded = encodeEphemeris(single, { scales: [1e-3] });
    const decoded = decodeEphemeris(encoded);
    for (let k = 0; k < single.length; k++) expect(Math.abs(decoded[k][0] - single[k][0])).toBeLessThanOrEqual(5e-4);
    expect(ephemerisCompression(single, encoded)).toBeGreaterThan(0.75);
  });

  it('matches the committed cross-language golden fixture (Go parity)', () => {
    const fixture = JSON.parse(readFileSync('internal/telemetry/testdata/ephemeris_golden.json', 'utf8')) as {
      scales: number[];
      blockSize: number;
      hex: string;
    };
    let state = 123456789;
    const next = (): number => ((state = (state * 1664525 + 1013904223) >>> 0) / 2 ** 32);
    const golden = Array.from({ length: 128 }, (_, k) =>
      Array.from({ length: 3 }, (_, c) => 1000 * Math.sin(k / 9 + c * 0.7) + 10 * next()),
    );
    const encoded = encodeEphemeris(golden, { scales: fixture.scales, blockSize: fixture.blockSize });
    const hex = Array.from(encoded)
      .map((byte) => byte.toString(16).padStart(2, '0'))
      .join('');
    expect(hex).toBe(fixture.hex);
  });

  it('rejects malformed input and corrupted buffers', () => {
    expect(() => encodeEphemeris([[1, 2]], { scales: [1, 1] })).toThrow();
    expect(() => encodeEphemeris([[1], [2]], { scales: [0] })).toThrow();
    expect(() => encodeEphemeris([[1], [2]], { scales: [1], blockSize: 4 })).toThrow();
    const corrupted = buffer.slice();
    corrupted[0] = 0;
    expect(() => decodeEphemeris(corrupted)).toThrow();
    const truncated = buffer.slice(0, 20);
    expect(() => decodeEphemeris(truncated)).toThrow();
  });
});
