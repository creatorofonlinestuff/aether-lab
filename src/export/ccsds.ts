import type { Vec3 } from '../sim/poweredDescent6dof';

/**
 * CCSDS Orbit Ephemeris Message (OEM v2.0, 502.0-B-2) and Conjunction Data
 * Message (CDM 508.0-B-1) KVN export with a strict round-trip parser.
 */
export interface OemStateVector {
  epoch: string;
  positionKm: Vec3;
  velocityKmS: Vec3;
}

export interface OemMetadata {
  objectName: string;
  objectId: string;
  centerName: string;
  refFrame: 'EME2000' | 'ITRF2000';
  timeSystem: 'UTC';
  startTime: string;
  stopTime: string;
}

export interface OemCovariance {
  epoch: string;
  refFrame: 'RTN' | 'EME2000';
  /** Lower-triangular 6x6 covariance in CCSDS row order (21 values). */
  values: number[];
}

export interface OemMessage {
  version: '2.0';
  creationDate: string;
  originator: string;
  metadata: OemMetadata;
  states: OemStateVector[];
  covariance?: OemCovariance;
}

export class CcsdsParseError extends Error {
  readonly code: string;
  constructor(code: string, detail: string) {
    super(`${code}: ${detail}`);
    this.name = 'CcsdsParseError';
    this.code = code;
  }
}

const pad = (value: number, width = 2): string => String(value).padStart(width, '0');

/** Format a Date as a CCSDS epoch (UTC, microsecond precision, no Z suffix). */
export function formatOemEpoch(date: Date): string {
  return `${date.getUTCFullYear()}-${pad(date.getUTCMonth() + 1)}-${pad(date.getUTCDate())}T${pad(date.getUTCHours())}:${pad(date.getUTCMinutes())}:${pad(date.getUTCSeconds())}.${pad(date.getUTCMilliseconds() * 1000, 6)}`;
}

export function parseOemEpoch(epoch: string): Date {
  const match = /^(\d{4})-(\d{2})-(\d{2})T(\d{2}):(\d{2}):(\d{2})(?:\.(\d{1,6}))?$/.exec(epoch.trim());
  if (!match) throw new CcsdsParseError('OEM-BAD-EPOCH', `unrecognized epoch "${epoch}"`);
  const fraction = match[7] ? Number(`0.${match[7]}`) : 0;
  return new Date(Date.UTC(Number(match[1]), Number(match[2]) - 1, Number(match[3]), Number(match[4]), Number(match[5]), Number(match[6]) + fraction));
}

const number = (value: number, digits = 9): string => {
  if (!Number.isFinite(value)) throw new CcsdsParseError('OEM-NON-FINITE', 'state vector contains a non-finite value');
  return value.toFixed(digits).replace(/0+$/, '').replace(/\.$/, '.0');
};

/** Serialize an OEM message to CCSDS 502.0-B-2 KVN. */
export function exportOemKvn(message: OemMessage): string {
  const lines: string[] = [
    'CCSDS_OEM_VERS = 2.0',
    `CREATION_DATE = ${message.creationDate}`,
    `ORIGINATOR = ${message.originator}`,
    '',
    'META_START',
    `OBJECT_NAME = ${message.metadata.objectName}`,
    `OBJECT_ID = ${message.metadata.objectId}`,
    `CENTER_NAME = ${message.metadata.centerName}`,
    `REF_FRAME = ${message.metadata.refFrame}`,
    `TIME_SYSTEM = ${message.metadata.timeSystem}`,
    `START_TIME = ${message.metadata.startTime}`,
    `STOP_TIME = ${message.metadata.stopTime}`,
    'META_STOP',
    '',
  ];
  if (message.states.length === 0) throw new CcsdsParseError('OEM-NO-STATES', 'an OEM needs at least one state vector');
  for (const state of message.states) {
    lines.push(
      `${state.epoch} ${number(state.positionKm[0])} ${number(state.positionKm[1])} ${number(state.positionKm[2])} ${number(state.velocityKmS[0])} ${number(state.velocityKmS[1])} ${number(state.velocityKmS[2])}`,
    );
  }
  if (message.covariance) {
    lines.push('', 'COVARIANCE_START', `EPOCH = ${message.covariance.epoch}`, `COV_REF_FRAME = ${message.covariance.refFrame}`);
    for (let row = 0; row < 6; row++) {
      const rowValues: string[] = [];
      for (let column = 0; column <= row; column++) {
        rowValues.push(number(message.covariance.values[(row * (row + 1)) / 2 + column], 12));
      }
      lines.push(rowValues.join(' '));
    }
    lines.push('COVARIANCE_STOP');
  }
  return `${lines.join('\n')}\n`;
}

/** Parse and validate an OEM KVN message. Throws CcsdsParseError with a code. */
export function parseOemKvn(text: string): OemMessage {
  const lines = text.split(/\r?\n/).map((line) => line.trim()).filter((line) => line.length > 0);
  if (lines.length === 0) throw new CcsdsParseError('OEM-EMPTY', 'empty OEM document');
  const header = new Map<string, string>();
  const meta = new Map<string, string>();
  const states: OemStateVector[] = [];
  let inMeta = false;
  let covariance: OemCovariance | undefined;
  let inCovariance = false;
  let covarianceRows: number[][] = [];
  for (const line of lines) {
    if (line === 'META_START') { inMeta = true; continue; }
    if (line === 'META_STOP') { inMeta = false; continue; }
    if (line === 'COVARIANCE_START') { inCovariance = true; covarianceRows = []; continue; }
    if (line === 'COVARIANCE_STOP') {
      inCovariance = false;
      const values: number[] = [];
      for (const row of covarianceRows) values.push(...row);
      covariance = {
        epoch: meta.get('EPOCH') ?? '',
        refFrame: (meta.get('COV_REF_FRAME') as 'RTN' | 'EME2000') ?? 'RTN',
        values,
      };
      continue;
    }
    if (inMeta || inCovariance) {
      const match = /^([A-Z_]+)\s*=\s*(.+)$/.exec(line);
      if (!match) {
        if (inCovariance) {
          const values = line.split(/\s+/).map(Number);
          if (values.some((value) => !Number.isFinite(value))) throw new CcsdsParseError('OEM-BAD-COVARIANCE', line);
          covarianceRows.push(values);
        }
        continue;
      }
      meta.set(match[1], match[2].trim());
      continue;
    }
    const headerMatch = /^([A-Z_]+)\s*=\s*(.+)$/.exec(line);
    if (headerMatch && !/^\d{4}-/.test(line)) {
      header.set(headerMatch[1], headerMatch[2].trim());
      continue;
    }
    const parts = line.split(/\s+/);
    if (parts.length === 1) {
      // A bare epoch starts a new META block in multi-segment OEM files; keep
      // the first segment and reject ambiguous documents instead of guessing.
      throw new CcsdsParseError('OEM-MULTI-SEGMENT', 'multi-segment OEM is not supported');
    }
    if (parts.length !== 7) throw new CcsdsParseError('OEM-STATE-ARITY', `expected 7 fields, got ${parts.length}`);
    const epoch = parts[0];
    parseOemEpoch(epoch);
    const values = parts.slice(1).map(Number);
    if (values.some((value) => !Number.isFinite(value))) throw new CcsdsParseError('OEM-BAD-STATE', line);
    states.push({ epoch, positionKm: [values[0], values[1], values[2]], velocityKmS: [values[3], values[4], values[5]] });
  }
  if (header.get('CCSDS_OEM_VERS') !== '2.0') throw new CcsdsParseError('OEM-MISSING-VERSION', 'CCSDS_OEM_VERS must be 2.0');
  if (states.length === 0) throw new CcsdsParseError('OEM-NO-STATES', 'no state vectors found');
  const refFrame = meta.get('REF_FRAME');
  if (refFrame !== 'EME2000' && refFrame !== 'ITRF2000') throw new CcsdsParseError('OEM-BAD-FRAME', String(refFrame));
  const timeSystem = meta.get('TIME_SYSTEM');
  if (timeSystem !== 'UTC') throw new CcsdsParseError('OEM-BAD-TIME-SYSTEM', String(timeSystem));
  for (const key of ['OBJECT_NAME', 'OBJECT_ID', 'CENTER_NAME', 'START_TIME', 'STOP_TIME']) {
    if (!meta.has(key)) throw new CcsdsParseError('OEM-MISSING-META', key);
  }
  const start = parseOemEpoch(meta.get('START_TIME')!);
  const stop = parseOemEpoch(meta.get('STOP_TIME')!);
  if (stop.getTime() < start.getTime()) throw new CcsdsParseError('OEM-EPOCH-ORDER', 'STOP_TIME precedes START_TIME');
  const previous = states[0];
  for (const state of states.slice(1)) {
    if (parseOemEpoch(state.epoch).getTime() < parseOemEpoch(previous.epoch).getTime()) {
      throw new CcsdsParseError('OEM-EPOCH-ORDER', 'state epochs are not monotonic');
    }
  }
  return {
    version: '2.0',
    creationDate: header.get('CREATION_DATE') ?? '',
    originator: header.get('ORIGINATOR') ?? '',
    metadata: {
      objectName: meta.get('OBJECT_NAME')!,
      objectId: meta.get('OBJECT_ID')!,
      centerName: meta.get('CENTER_NAME')!,
      refFrame,
      timeSystem: 'UTC',
      startTime: meta.get('START_TIME')!,
      stopTime: meta.get('STOP_TIME')!,
    },
    states,
    covariance,
  };
}

/** Round-trip an OEM and report the worst position/velocity error. */
export function roundTripOem(message: OemMessage): { maxPositionErrorKm: number; maxVelocityErrorKmS: number } {
  const parsed = parseOemKvn(exportOemKvn(message));
  if (parsed.states.length !== message.states.length) throw new CcsdsParseError('OEM-ROUNDTRIP', 'state count changed');
  let maxPositionErrorKm = 0;
  let maxVelocityErrorKmS = 0;
  for (let i = 0; i < message.states.length; i++) {
    const original = message.states[i];
    const restored = parsed.states[i];
    for (let axis = 0; axis < 3; axis++) {
      maxPositionErrorKm = Math.max(maxPositionErrorKm, Math.abs(original.positionKm[axis] - restored.positionKm[axis]));
      maxVelocityErrorKmS = Math.max(maxVelocityErrorKmS, Math.abs(original.velocityKmS[axis] - restored.velocityKmS[axis]));
    }
  }
  return { maxPositionErrorKm, maxVelocityErrorKmS };
}

export interface CdmObject {
  designator: string;
  name: string;
  catalogName?: string;
}

export interface CdmEvent {
  creationDate: string;
  originator: string;
  messageId: string;
  tca: string;
  missDistanceM: number;
  relativeSpeedMS: number;
  collisionProbability: number;
  hardBodyRadiusM: number;
  primary: CdmObject;
  secondary: CdmObject;
}

/** Serialize the mandatory CCSDS 508.0-B-1 CDM fields used by AetherLab. */
export function exportCdmKvn(event: CdmEvent): string {
  return [
    'CCSDS_CDM_VERS = 1.0',
    `CREATION_DATE = ${event.creationDate}`,
    `ORIGINATOR = ${event.originator}`,
    'MESSAGE_FOR = OPERATOR',
    `MESSAGE_ID = ${event.messageId}`,
    'COMMENT AetherLab conjunction screening',
    '',
    `TCA = ${event.tca}`,
    `MISS_DISTANCE = ${event.missDistanceM.toFixed(6)} [m]`,
    `RELATIVE_SPEED = ${event.relativeSpeedMS.toFixed(6)} [m/s]`,
    `COLLISION_PROBABILITY = ${event.collisionProbability.toExponential(6)}`,
    `HARD_BODY_RADIUS = ${event.hardBodyRadiusM.toFixed(3)} [m]`,
    '',
    'OBJECT = OBJECT1',
    `OBJECT_DESIGNATOR = ${event.primary.designator}`,
    `CATALOG_NAME = ${event.primary.catalogName ?? event.primary.name}`,
    'OBJECT = OBJECT2',
    `OBJECT_DESIGNATOR = ${event.secondary.designator}`,
    `CATALOG_NAME = ${event.secondary.catalogName ?? event.secondary.name}`,
    '',
  ].join('\n');
}

/** Parse the subset of a CDM written by exportCdmKvn. */
export function parseCdmKvn(text: string): CdmEvent {
  const values = new Map<string, string>();
  const objects: Array<Map<string, string>> = [];
  let current: Map<string, string> | null = null;
  for (const raw of text.split(/\r?\n/)) {
    const line = raw.trim();
    if (!line || line.startsWith('COMMENT')) continue;
    if (line === 'OBJECT = OBJECT1' || line === 'OBJECT = OBJECT2') {
      current = new Map();
      objects.push(current);
      continue;
    }
    const match = /^([A-Z_]+)\s*=\s*(.+)$/.exec(line);
    if (!match) continue;
    const value = match[2].replace(/\s*\[[^\]]+\]$/, '').trim();
    if (current && (match[1] === 'OBJECT_DESIGNATOR' || match[1] === 'CATALOG_NAME')) current.set(match[1], value);
    else values.set(match[1], value);
  }
  if (values.get('CCSDS_CDM_VERS') !== '1.0') throw new CcsdsParseError('CDM-MISSING-VERSION', 'CCSDS_CDM_VERS must be 1.0');
  for (const key of ['TCA', 'MISS_DISTANCE', 'RELATIVE_SPEED', 'COLLISION_PROBABILITY', 'HARD_BODY_RADIUS']) {
    if (!values.has(key)) throw new CcsdsParseError('CDM-MISSING-FIELD', key);
  }
  const objectAt = (index: number): CdmObject => ({
    designator: objects[index]?.get('OBJECT_DESIGNATOR') ?? '',
    name: objects[index]?.get('CATALOG_NAME') ?? '',
  });
  return {
    creationDate: values.get('CREATION_DATE') ?? '',
    originator: values.get('ORIGINATOR') ?? '',
    messageId: values.get('MESSAGE_ID') ?? '',
    tca: values.get('TCA')!,
    missDistanceM: Number(values.get('MISS_DISTANCE')),
    relativeSpeedMS: Number(values.get('RELATIVE_SPEED')),
    collisionProbability: Number(values.get('COLLISION_PROBABILITY')),
    hardBodyRadiusM: Number(values.get('HARD_BODY_RADIUS')),
    primary: objectAt(0),
    secondary: objectAt(1),
  };
}
