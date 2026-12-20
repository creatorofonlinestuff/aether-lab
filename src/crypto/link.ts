import { ascon128aOpen, ascon128aSeal, constantTimeEqual } from './ascon';
import { blake3Mac, deriveKey } from './blake3';
import { bytesToHex, concatBytes, fromUtf8, utf8 } from './hex';

export type LinkDirection = 'uplink' | 'downlink';

export const LINK_MAGIC = 'AELK';
export const LINK_VERSION = 1;
export const LINK_HEADER_BYTES = 32;
export const LINK_TAG_BYTES = 16;
export const LINK_MAC_BYTES = 32;
export const LINK_OVERHEAD_BYTES = LINK_HEADER_BYTES + LINK_TAG_BYTES + LINK_MAC_BYTES;
export const REPLAY_WINDOW = 64;

const DIRECTION_CODE: Record<LinkDirection, number> = { uplink: 1, downlink: 2 };

export interface LinkKeys {
  aeadKey: Uint8Array;
  macKey: Uint8Array;
}

/** Direction-specific Ascon key and BLAKE3 MAC key from one shared master secret. */
export function deriveLinkKeys(master: Uint8Array, direction: LinkDirection): LinkKeys {
  return {
    aeadKey: deriveKey(master, `aether/link/${direction}/ascon-128a`, 16),
    macKey: deriveKey(master, `aether/link/${direction}/blake3-mac`, 32),
  };
}

export interface LinkHeader {
  direction: LinkDirection;
  sequence: number;
  timestampMs: number;
  payloadLength: number;
  keyId: number;
}

function writeUint64BE(out: Uint8Array, offset: number, value: number): void {
  let remaining = BigInt(Math.max(0, Math.floor(value)));
  for (let i = 7; i >= 0; i--) {
    out[offset + i] = Number(remaining & 0xffn);
    remaining >>= 8n;
  }
}

function readUint64BE(bytes: Uint8Array, offset: number): number {
  let value = 0n;
  for (let i = 0; i < 8; i++) value = (value << 8n) | BigInt(bytes[offset + i]);
  const asNumber = Number(value);
  return Number.isSafeInteger(asNumber) ? asNumber : Number.MAX_SAFE_INTEGER;
}

export function encodeHeader(header: LinkHeader): Uint8Array {
  const out = new Uint8Array(LINK_HEADER_BYTES);
  out.set(utf8(LINK_MAGIC), 0);
  out[4] = LINK_VERSION;
  out[5] = DIRECTION_CODE[header.direction];
  writeUint64BE(out, 6, header.sequence);
  writeUint64BE(out, 14, header.timestampMs);
  out[22] = (header.payloadLength >> 8) & 0xff;
  out[23] = header.payloadLength & 0xff;
  out[24] = (header.keyId >>> 24) & 0xff;
  out[25] = (header.keyId >>> 16) & 0xff;
  out[26] = (header.keyId >>> 8) & 0xff;
  out[27] = header.keyId & 0xff;
  return out;
}

export function decodeHeader(bytes: Uint8Array): LinkHeader | null {
  if (bytes.length < LINK_HEADER_BYTES) return null;
  if (fromUtf8(bytes.subarray(0, 4)) !== LINK_MAGIC) return null;
  if (bytes[4] !== LINK_VERSION) return null;
  const direction = bytes[5] === 1 ? 'uplink' : bytes[5] === 2 ? 'downlink' : null;
  if (!direction) return null;
  return {
    direction,
    sequence: readUint64BE(bytes, 6),
    timestampMs: readUint64BE(bytes, 14),
    payloadLength: (bytes[22] << 8) | bytes[23],
    keyId: ((bytes[24] << 24) | (bytes[25] << 16) | (bytes[26] << 8) | bytes[27]) >>> 0,
  };
}

function nonceFor(direction: LinkDirection, sequence: number): Uint8Array {
  const nonce = new Uint8Array(16);
  writeUint64BE(nonce, 0, sequence);
  nonce[8] = DIRECTION_CODE[direction];
  return nonce;
}

export type OpenResult =
  | { ok: true; payload: Uint8Array; sequence: number; timestampMs: number }
  | { ok: false; reason: 'malformed' | 'wrong-direction' | 'bad-mac' | 'bad-tag' | 'replay' };

export interface LinkFrameReport {
  direction: LinkDirection;
  sequence: number;
  payloadBytes: number;
  frameBytes: number;
  macPrefix: string;
  verified: boolean;
  preview: string;
  at: number;
}

/**
 * Authenticated, sequenced link channel. Sealing is transmit-side; opening is
 * receive-side with a 64-frame sliding replay window.
 */
export class LinkChannel {
  readonly keys: LinkKeys;
  readonly direction: LinkDirection;
  readonly keyId: number;
  private txSequence = 0;
  private highestSequence = -1;
  private seen = 0n;

  constructor(keys: LinkKeys, direction: LinkDirection, keyId = 1) {
    this.keys = keys;
    this.direction = direction;
    this.keyId = keyId;
  }

  seal(payload: Uint8Array, timestampMs = Date.now()): { frame: Uint8Array; sequence: number } {
    const sequence = this.txSequence++;
    const header = encodeHeader({
      direction: this.direction,
      sequence,
      timestampMs,
      payloadLength: payload.length,
      keyId: this.keyId,
    });
    const sealed = ascon128aSeal(this.keys.aeadKey, nonceFor(this.direction, sequence), payload, header);
    const mac = blake3Mac(this.keys.macKey, concatBytes(header, sealed));
    return { frame: concatBytes(header, sealed, mac), sequence };
  }

  open(frame: Uint8Array): OpenResult {
    if (frame.length < LINK_OVERHEAD_BYTES) return { ok: false, reason: 'malformed' };
    const headerBytes = frame.subarray(0, LINK_HEADER_BYTES);
    const header = decodeHeader(headerBytes);
    if (!header || header.direction !== this.direction) return { ok: false, reason: 'wrong-direction' };
    if (frame.length !== LINK_OVERHEAD_BYTES + header.payloadLength) return { ok: false, reason: 'malformed' };

    const sealedEnd = frame.length - LINK_MAC_BYTES;
    const sealed = frame.subarray(LINK_HEADER_BYTES, sealedEnd);
    const mac = frame.subarray(sealedEnd);
    const expectedMac = blake3Mac(this.keys.macKey, frame.subarray(0, sealedEnd));
    if (!constantTimeEqual(mac, expectedMac)) return { ok: false, reason: 'bad-mac' };

    const payload = ascon128aOpen(
      this.keys.aeadKey,
      nonceFor(this.direction, header.sequence),
      sealed,
      headerBytes,
    );
    if (!payload) return { ok: false, reason: 'bad-tag' };

    if (!this.acceptSequence(header.sequence)) return { ok: false, reason: 'replay' };
    return { ok: true, payload, sequence: header.sequence, timestampMs: header.timestampMs };
  }

  private acceptSequence(sequence: number): boolean {
    if (this.highestSequence < 0 || sequence > this.highestSequence) {
      const shift = this.highestSequence < 0 ? 0 : sequence - this.highestSequence;
      this.seen = shift >= REPLAY_WINDOW ? 0n : this.seen << BigInt(shift);
      this.seen |= 1n;
      this.highestSequence = sequence;
      return true;
    }
    const delta = this.highestSequence - sequence;
    if (delta >= REPLAY_WINDOW) return false;
    const bit = 1n << BigInt(delta);
    if ((this.seen & bit) !== 0n) return false;
    this.seen |= bit;
    return true;
  }
}

/** Ground station and satellite share one simulated link with both directions. */
export class SpaceLink {
  readonly uplink: LinkChannel;
  readonly downlink: LinkChannel;
  private lastUplinkFrame: Uint8Array | null = null;
  private lastDownlinkFrame: Uint8Array | null = null;

  constructor(master: Uint8Array) {
    this.uplink = new LinkChannel(deriveLinkKeys(master, 'uplink'), 'uplink');
    this.downlink = new LinkChannel(deriveLinkKeys(master, 'downlink'), 'downlink');
  }

  sendCommand(command: string, at = Date.now()): LinkFrameReport {
    const { frame, sequence } = this.uplink.seal(utf8(command), at);
    this.lastUplinkFrame = frame;
    const opened = this.uplink.open(frame);
    return {
      direction: 'uplink',
      sequence,
      payloadBytes: command.length,
      frameBytes: frame.length,
      macPrefix: bytesToHex(frame.subarray(frame.length - LINK_MAC_BYTES, frame.length - LINK_MAC_BYTES + 6)),
      verified: opened.ok,
      preview: command.slice(0, 48),
      at,
    };
  }

  sendTelemetry(telemetry: Record<string, unknown>, at = Date.now()): LinkFrameReport {
    const text = JSON.stringify(telemetry);
    const { frame, sequence } = this.downlink.seal(utf8(text), at);
    this.lastDownlinkFrame = frame;
    const opened = this.downlink.open(frame);
    return {
      direction: 'downlink',
      sequence,
      payloadBytes: text.length,
      frameBytes: frame.length,
      macPrefix: bytesToHex(frame.subarray(frame.length - LINK_MAC_BYTES, frame.length - LINK_MAC_BYTES + 6)),
      verified: opened.ok,
      preview: text.slice(0, 48),
      at,
    };
  }

  /** Re-inject the last sent frame (uplink preferred) to demonstrate replay rejection. */
  replayLastCommand(): { accepted: boolean; reason?: string } {
    if (this.lastUplinkFrame) {
      const result = this.uplink.open(this.lastUplinkFrame);
      return result.ok ? { accepted: true } : { accepted: false, reason: result.reason };
    }
    if (this.lastDownlinkFrame) {
      const result = this.downlink.open(this.lastDownlinkFrame);
      return result.ok ? { accepted: true } : { accepted: false, reason: result.reason };
    }
    return { accepted: false, reason: 'no frame' };
  }
}
