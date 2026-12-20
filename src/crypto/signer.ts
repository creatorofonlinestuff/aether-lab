import { ed25519 } from '@noble/curves/ed25519.js';
import { ml_dsa65 } from '@noble/post-quantum/ml-dsa.js';
import { blake3Hex, deriveKey } from './blake3';
import { bytesToHex, hexToBytes, utf8 } from './hex';
import { randomBytes } from './random';

export type SignedKind = 'tle' | 'docking-log' | 'mission';

export interface SignatureBlock {
  algorithm: string;
  publicKey: string;
  signature: string;
}

export interface DualKeyPair {
  ed25519: { publicKey: Uint8Array; secretKey: Uint8Array };
  mlDsa65: { publicKey: Uint8Array; secretKey: Uint8Array };
}

export interface SignedDocument {
  format: 'aetherlab-signed-document';
  version: 1;
  kind: SignedKind;
  issuedAt: string;
  payloadHash: string;
  payload: string;
  signatures: {
    ed25519: SignatureBlock;
    mlDsa65: SignatureBlock;
  };
}

export interface VerifyResult {
  valid: boolean;
  payloadHash: boolean;
  ed25519: boolean;
  mlDsa65: boolean;
  reason?: string;
}

/** Deterministic dual key pair from a 32-byte seed; random when omitted. */
export function createDualKeyPair(seed: Uint8Array = randomBytes(32)): DualKeyPair {
  if (seed.length !== 32) throw new Error('dual key seed must be 32 bytes');
  const edSeed = deriveKey(seed, 'aether/sign/ed25519', 32);
  const pqSeed = deriveKey(seed, 'aether/sign/ml-dsa-65', 32);
  const ed = ed25519.keygen(edSeed);
  const pq = ml_dsa65.keygen(pqSeed);
  return {
    ed25519: { publicKey: ed.publicKey, secretKey: ed.secretKey },
    mlDsa65: { publicKey: pq.publicKey, secretKey: pq.secretKey },
  };
}

/** Bytes covered by both signatures: a versioned, length-free canonical header. */
export function signableBytes(kind: SignedKind, issuedAt: string, payloadHash: string): Uint8Array {
  return utf8(`AETHER-SIG-V1\n${kind}\n${issuedAt}\n${payloadHash}`);
}

export function signDocument(
  kind: SignedKind,
  payload: string,
  keys: DualKeyPair,
  issuedAt: string = new Date().toISOString(),
): SignedDocument {
  const payloadHash = blake3Hex(utf8(payload));
  const message = signableBytes(kind, issuedAt, payloadHash);
  return {
    format: 'aetherlab-signed-document',
    version: 1,
    kind,
    issuedAt,
    payloadHash,
    payload,
    signatures: {
      ed25519: {
        algorithm: 'Ed25519',
        publicKey: bytesToHex(keys.ed25519.publicKey),
        signature: bytesToHex(ed25519.sign(message, keys.ed25519.secretKey)),
      },
      mlDsa65: {
        algorithm: 'ML-DSA-65',
        publicKey: bytesToHex(keys.mlDsa65.publicKey),
        signature: bytesToHex(ml_dsa65.sign(message, keys.mlDsa65.secretKey)),
      },
    },
  };
}

/** Require both signatures and a matching payload hash before accepting a document. */
export function verifyDocument(doc: SignedDocument): VerifyResult {
  if (doc?.format !== 'aetherlab-signed-document' || doc.version !== 1) {
    return { valid: false, payloadHash: false, ed25519: false, mlDsa65: false, reason: 'unknown format' };
  }
  const payloadHash = blake3Hex(utf8(doc.payload));
  const hashOk = payloadHash === doc.payloadHash;
  const message = signableBytes(doc.kind, doc.issuedAt, payloadHash);

  let edOk = false;
  let pqOk = false;
  try {
    edOk = ed25519.verify(
      hexToBytes(doc.signatures.ed25519.signature),
      message,
      hexToBytes(doc.signatures.ed25519.publicKey),
    );
  } catch {
    edOk = false;
  }
  try {
    pqOk = ml_dsa65.verify(
      hexToBytes(doc.signatures.mlDsa65.signature),
      message,
      hexToBytes(doc.signatures.mlDsa65.publicKey),
    );
  } catch {
    pqOk = false;
  }

  const valid = hashOk && edOk && pqOk;
  return {
    valid,
    payloadHash: hashOk,
    ed25519: edOk,
    mlDsa65: pqOk,
    reason: valid ? undefined : !hashOk ? 'payload hash mismatch' : !edOk ? 'Ed25519 rejected' : 'ML-DSA-65 rejected',
  };
}

export function signatureSummary(doc: SignedDocument): string {
  return `Ed25519 ${doc.signatures.ed25519.signature.slice(0, 12)}… · ML-DSA-65 ${doc.signatures.mlDsa65.signature.slice(0, 12)}…`;
}
