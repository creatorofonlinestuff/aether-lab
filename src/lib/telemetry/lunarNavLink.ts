/**
 * Cislunar relay navigation and Ka-band link budget.
 *
 * GDOP/PDOP come from the range-measurement geometry matrix H = [LOS, 1]
 * (the trailing column is the receiver clock). The link budget is the Friis
 * chain: FSPL, received power, kTB noise, Eb/N0, LDPC coding gain and the
 * maximum data rate the link can close. Reports are packed with the
 * Elias-Fano ephemeris codec for the downlink.
 */

import { decodeEphemerisAt, encodeEphemeris } from './ephemerisCodec';

export type Vec3 = [number, number, number];

export interface RelaySite {
  id: string;
  positionKm: Vec3;
}

export interface DopResult {
  gdop: number;
  pdop: number;
  hdop: number;
  vdop: number;
  tdop: number;
  visible: number;
}

export interface LinkBudgetConfig {
  transmitPowerDbW: number;
  transmitGainDb: number;
  receiveGainDb: number;
  frequencyGHz: number;
  rangeKm: number;
  systemLossDb: number;
  noiseFigureDb: number;
  bandwidthHz: number;
  dataRateBps: number;
  requiredEbN0Db: number;
  ldpcCodingGainDb: number;
  implementationMarginDb: number;
}

export interface LinkBudgetResult {
  fsplDb: number;
  receivedPowerDbW: number;
  noisePowerDbW: number;
  ebN0Db: number;
  requiredEbN0Db: number;
  linkMarginDb: number;
  maxDataRateKbps: number;
  closes: boolean;
}

export interface NavLinkFrame {
  gdop: number;
  pdop: number;
  ebN0Db: number;
  maxKbps: number;
}

const dot3 = (a: Vec3, b: Vec3): number => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const norm3 = (v: Vec3): number => Math.hypot(v[0], v[1], v[2]);

/** Gauss-Jordan inverse with partial pivoting; null when singular. */
export function invert(A: number[][]): number[][] | null {
  const n = A.length;
  const M = A.map((row, i) => [...row, ...Array.from({ length: n }, (_, j) => (i === j ? 1 : 0))]);
  for (let col = 0; col < n; col++) {
    let pivot = col;
    for (let row = col + 1; row < n; row++) if (Math.abs(M[row][col]) > Math.abs(M[pivot][col])) pivot = row;
    if (Math.abs(M[pivot][col]) < 1e-14) return null;
    [M[col], M[pivot]] = [M[pivot], M[col]];
    const p = M[col][col];
    for (let j = 0; j < 2 * n; j++) M[col][j] /= p;
    for (let row = 0; row < n; row++) {
      if (row === col) continue;
      const factor = M[row][col];
      if (factor === 0) continue;
      for (let j = 0; j < 2 * n; j++) M[row][j] -= factor * M[col][j];
    }
  }
  return M.map((row) => row.slice(n));
}

/**
 * GDOP/PDOP from visible relay line-of-sight geometry at a lunar site.
 * `elevationMaskDeg` is measured above the local horizon; pass a negative
 * value to disable the mask (useful for pure geometry tests).
 */
export function relayDop(userKm: Vec3, relays: RelaySite[], elevationMaskDeg = 0): DopResult {
  const userNorm = Math.max(norm3(userKm), 1e-9);
  const radial: Vec3 = [userKm[0] / userNorm, userKm[1] / userNorm, userKm[2] / userNorm];
  const maskSin = Math.sin((elevationMaskDeg * Math.PI) / 180);
  const rows: number[][] = [];
  for (const relay of relays) {
    const d: Vec3 = [
      relay.positionKm[0] - userKm[0],
      relay.positionKm[1] - userKm[1],
      relay.positionKm[2] - userKm[2],
    ];
    const range = norm3(d);
    if (range < 1e-9) continue;
    const los: Vec3 = [d[0] / range, d[1] / range, d[2] / range];
    if (dot3(los, radial) < maskSin) continue;
    rows.push([los[0], los[1], los[2], 1]);
  }
  const empty: DopResult = {
    gdop: Infinity,
    pdop: Infinity,
    hdop: Infinity,
    vdop: Infinity,
    tdop: Infinity,
    visible: rows.length,
  };
  if (rows.length < 4) return empty;
  const normal = Array.from({ length: 4 }, (_, a) =>
    Array.from({ length: 4 }, (_, b) => rows.reduce((sum, row) => sum + row[a] * row[b], 0)),
  );
  const covariance = invert(normal);
  if (!covariance) return empty;
  const trace = (indices: number[]): number =>
    indices.reduce((sum, index) => sum + Math.max(0, covariance[index][index]), 0);
  return {
    gdop: Math.sqrt(trace([0, 1, 2, 3])),
    pdop: Math.sqrt(trace([0, 1, 2])),
    hdop: Math.sqrt(trace([0, 1])),
    vdop: Math.sqrt(trace([2])),
    tdop: Math.sqrt(trace([3])),
    visible: rows.length,
  };
}

/** Friis free-space path loss in dB (range km, frequency GHz). */
export function friisPathLossDb(frequencyGHz: number, rangeKm: number): number {
  return 92.45 + 20 * Math.log10(Math.max(rangeKm, 1e-6)) + 20 * Math.log10(Math.max(frequencyGHz, 1e-9));
}

/** Ka-band link budget with LDPC coding gain and implementation margin. */
export function linkBudget(config: LinkBudgetConfig): LinkBudgetResult {
  const fsplDb = friisPathLossDb(config.frequencyGHz, config.rangeKm);
  const receivedPowerDbW =
    config.transmitPowerDbW + config.transmitGainDb + config.receiveGainDb - fsplDb - config.systemLossDb;
  // kTB at 290 K: -204 dBW/Hz.
  const noisePowerDbW = -204 + 10 * Math.log10(Math.max(config.bandwidthHz, 1e-9)) + config.noiseFigureDb;
  const ebN0Db = receivedPowerDbW - noisePowerDbW - 10 * Math.log10(Math.max(config.dataRateBps, 1e-9));
  const requiredEbN0Db = config.requiredEbN0Db - config.ldpcCodingGainDb + config.implementationMarginDb;
  const linkMarginDb = ebN0Db - requiredEbN0Db;
  const maxDataRateBps = 10 ** ((receivedPowerDbW - noisePowerDbW - requiredEbN0Db) / 10);
  return {
    fsplDb,
    receivedPowerDbW,
    noisePowerDbW,
    ebN0Db,
    requiredEbN0Db,
    linkMarginDb,
    maxDataRateKbps: maxDataRateBps / 1000,
    closes: linkMarginDb >= 0,
  };
}

/** Pack DOP/link frames into an Elias-Fano ephemeris buffer. */
export function packNavLinkFrames(frames: NavLinkFrame[]): Uint8Array {
  const samples = frames.map((frame) => [frame.gdop, frame.pdop, frame.ebN0Db, frame.maxKbps]);
  return encodeEphemeris(samples, { scales: [1e-3, 1e-3, 1e-2, 1e-2], blockSize: 32 });
}

/** O(block size) random access into a packed DOP/link buffer. */
export function unpackNavLinkFrame(buffer: Uint8Array, index: number): NavLinkFrame {
  const [gdop, pdop, ebN0Db, maxKbps] = decodeEphemerisAt(buffer, index);
  return { gdop, pdop, ebN0Db, maxKbps };
}
