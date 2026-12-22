import { describe, expect, it } from 'vitest';
import {
  CcsdsParseError,
  exportCdmKvn,
  exportOemKvn,
  parseCdmKvn,
  parseOemKvn,
  roundTripOem,
  type OemMessage,
} from '../ccsds';

const MESSAGE: OemMessage = {
  version: '2.0',
  creationDate: '2026-12-23T00:00:00.000000',
  originator: 'AETHERLAB',
  metadata: {
    objectName: 'AETHER-1',
    objectId: '2026-001A',
    centerName: 'EARTH',
    refFrame: 'EME2000',
    timeSystem: 'UTC',
    startTime: '2026-12-23T00:00:00.000000',
    stopTime: '2026-12-23T00:20:00.000000',
  },
  states: Array.from({ length: 5 }, (_, index) => ({
    epoch: `2026-12-23T00:${String(index * 5).padStart(2, '0')}:00.000000`,
    positionKm: [7000 + index * 12.5, -1234.567890123 + index, 42.000000001 * index] as [number, number, number],
    velocityKmS: [0.123456789, -7.546 + index * 0.001, 0.000000001] as [number, number, number],
  })),
  covariance: {
    epoch: '2026-12-23T00:00:00.000000',
    refFrame: 'RTN',
    values: Array.from({ length: 21 }, (_, index) => (index + 1) * 1e-6),
  },
};

describe('CCSDS OEM v2.0 export and validation', () => {
  it('round-trips every state below 1e-9 km', () => {
    const { maxPositionErrorKm, maxVelocityErrorKmS } = roundTripOem(MESSAGE);
    expect(maxPositionErrorKm).toBeLessThan(1e-9);
    expect(maxVelocityErrorKmS).toBeLessThan(1e-9);
  });

  it('preserves metadata and covariance across the round trip', () => {
    const parsed = parseOemKvn(exportOemKvn(MESSAGE));
    expect(parsed.metadata.objectName).toBe('AETHER-1');
    expect(parsed.metadata.refFrame).toBe('EME2000');
    expect(parsed.metadata.timeSystem).toBe('UTC');
    expect(parsed.covariance?.values).toHaveLength(21);
    parsed.covariance?.values.forEach((value, index) => expect(value).toBeCloseTo(MESSAGE.covariance!.values[index], 9));
  });

  it('rejects malformed documents with diagnostic codes', () => {
    const codeOf = (text: string): string => {
      try {
        parseOemKvn(text);
        return 'NO-ERROR';
      } catch (error) {
        return error instanceof CcsdsParseError ? error.code : 'UNKNOWN';
      }
    };
    const minimal = [
      'CCSDS_OEM_VERS = 2.0',
      'CREATION_DATE = 2026-12-23T00:00:00.000000',
      'ORIGINATOR = TEST',
      'META_START',
      'OBJECT_NAME = AETHER-1',
      'OBJECT_ID = 2026-001A',
      'CENTER_NAME = EARTH',
      'REF_FRAME = EME2000',
      'TIME_SYSTEM = UTC',
      'START_TIME = 2026-12-23T00:00:00.000000',
      'STOP_TIME = 2026-12-23T00:01:00.000000',
      'META_STOP',
      '2026-12-23T00:00:00.000000 7000.0 0.0 0.0 0.0 7.5 0.0',
    ].join('\n');
    expect(codeOf(minimal)).toBe('NO-ERROR');
    expect(codeOf(minimal.replace('CCSDS_OEM_VERS = 2.0', 'CCSDS_OEM_VERS = 1.0'))).toBe('OEM-MISSING-VERSION');
    expect(codeOf(minimal.replace('2026-12-23T00:00:00.000000 7000', 'not-an-epoch 7000'))).toBe('OEM-BAD-EPOCH');
    expect(codeOf(minimal.replace('7000.0 0.0 0.0 0.0 7.5 0.0', '7000.0 0.0 0.0 0.0 7.5'))).toBe('OEM-STATE-ARITY');
    expect(codeOf('CCSDS_OEM_VERS = 2.0\n')).toBe('OEM-NO-STATES');
  });
});

describe('CCSDS CDM export', () => {
  it('round-trips the collision data', () => {
    const cdm = {
      creationDate: '2026-12-23T00:00:00.000000',
      originator: 'AETHERLAB',
      messageId: 'CAM-0001',
      tca: '2026-12-23T00:45:00.000000',
      missDistanceM: 823.456789,
      relativeSpeedMS: 11.234567,
      collisionProbability: 2.31e-4,
      hardBodyRadiusM: 10,
      primary: { designator: '25544', name: 'ISS (ZARYA)' },
      secondary: { designator: '48274', name: 'CSS (TIANHE)' },
    };
    const parsed = parseCdmKvn(exportCdmKvn(cdm));
    expect(parsed.missDistanceM).toBeCloseTo(cdm.missDistanceM, 6);
    expect(parsed.relativeSpeedMS).toBeCloseTo(cdm.relativeSpeedMS, 6);
    expect(parsed.collisionProbability).toBeCloseTo(cdm.collisionProbability, 9);
    expect(parsed.primary.name).toBe('ISS (ZARYA)');
    expect(parsed.secondary.designator).toBe('48274');
  });
});
