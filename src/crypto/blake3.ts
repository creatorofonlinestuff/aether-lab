import { blake3 } from '@noble/hashes/blake3.js';
import { bytesToHex } from './hex';

const DOMAIN = new TextEncoder();

export function blake3Hash(data: Uint8Array, length = 32): Uint8Array {
  return blake3(data, { dkLen: length });
}

export function blake3Hex(data: Uint8Array): string {
  return bytesToHex(blake3Hash(data));
}

export function blake3Mac(key: Uint8Array, data: Uint8Array): Uint8Array {
  if (key.length !== 32) throw new Error('BLAKE3 keyed MAC requires a 32-byte key');
  return blake3(data, { key, dkLen: 32 });
}

/** BLAKE3 derive-key mode: domain-separated subkeys from one master secret. */
export function deriveKey(master: Uint8Array, context: string, length = 32): Uint8Array {
  return blake3(master, { context: DOMAIN.encode(context), dkLen: length });
}
