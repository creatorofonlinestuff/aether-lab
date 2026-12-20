import { describe, expect, it } from 'vitest';
import { createDualKeyPair, signDocument, signatureSummary, verifyDocument } from '../signer';

const SEED = new Uint8Array(32).fill(0x11);

describe('dual-signed documents', () => {
  it('signs and verifies with both Ed25519 and ML-DSA-65', () => {
    const keys = createDualKeyPair(SEED);
    const doc = signDocument('tle', '0 AETHER-1\n1 90200U ...\n2 90200 ...', keys, '2026-12-20T00:00:00.000Z');
    const result = verifyDocument(doc);
    expect(result).toEqual({ valid: true, payloadHash: true, ed25519: true, mlDsa65: true, reason: undefined });
    expect(signatureSummary(doc)).toMatch(/^Ed25519 [0-9a-f]{12}… · ML-DSA-65 [0-9a-f]{12}…$/);
  });

  it('uses standard signature sizes', () => {
    const keys = createDualKeyPair(SEED);
    const doc = signDocument('docking-log', '{"score":98}', keys);
    expect(doc.signatures.ed25519.signature).toHaveLength(64 * 2);
    expect(doc.signatures.ed25519.publicKey).toHaveLength(32 * 2);
    expect(doc.signatures.mlDsa65.signature).toHaveLength(3309 * 2);
    expect(doc.signatures.mlDsa65.publicKey).toHaveLength(1952 * 2);
  });

  it('rejects a tampered payload', () => {
    const doc = signDocument('mission', '{"preset":"navic"}', createDualKeyPair(SEED));
    const tampered = { ...doc, payload: '{"preset":"lunar"}' };
    const result = verifyDocument(tampered);
    expect(result.valid).toBe(false);
    expect(result.payloadHash).toBe(false);
  });

  it('rejects a tampered Ed25519 signature while ML-DSA-65 still passes', () => {
    const doc = signDocument('mission', '{"preset":"navic"}', createDualKeyPair(SEED));
    const bad = doc.signatures.ed25519.signature.slice(0, -2) + (doc.signatures.ed25519.signature.endsWith('00') ? '01' : '00');
    const result = verifyDocument({ ...doc, signatures: { ...doc.signatures, ed25519: { ...doc.signatures.ed25519, signature: bad } } });
    expect(result.valid).toBe(false);
    expect(result.ed25519).toBe(false);
    expect(result.mlDsa65).toBe(true);
  });

  it('rejects unknown document formats', () => {
    const result = verifyDocument({ format: 'nope' } as never);
    expect(result.valid).toBe(false);
    expect(result.reason).toBe('unknown format');
  });
});
