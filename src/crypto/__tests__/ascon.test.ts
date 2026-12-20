import { describe, expect, it } from 'vitest';
import {
  ascon128aDecrypt,
  ascon128aEncrypt,
  ascon128aOpen,
  ascon128aSeal,
  constantTimeEqual,
} from '../ascon';
import { bytesToHex, hexToBytes } from '../hex';

const KEY = hexToBytes('000102030405060708090a0b0c0d0e0f');
const NONCE = hexToBytes('101112131415161718191a1b1c1d1e1f');

describe('Ascon-AEAD128 official KAT', () => {
  it('matches count 1 (empty plaintext and associated data)', () => {
    const sealed = ascon128aSeal(KEY, NONCE, new Uint8Array());
    expect(bytesToHex(sealed)).toBe('4f9c278211bec9316bf68f46ee8b2ec6');
  });

  it('matches count 35 (1-byte plaintext and associated data)', () => {
    const sealed = ascon128aSeal(KEY, NONCE, hexToBytes('20'), hexToBytes('30'));
    expect(bytesToHex(sealed)).toBe('962b8016836c75a7d86866588ca245d886');
  });

  it('round-trips multi-block payloads with associated data', () => {
    const plaintext = new TextEncoder().encode('AETHERLAB uplink :: BURN PROGRADE 250 m/s');
    const ad = new TextEncoder().encode('header:seq=42');
    const sealed = ascon128aSeal(KEY, NONCE, plaintext, ad);
    const opened = ascon128aOpen(KEY, NONCE, sealed, ad);
    expect(opened).not.toBeNull();
    expect(bytesToHex(opened!)).toBe(bytesToHex(plaintext));
  });

  it('rejects a tampered tag and tampered associated data', () => {
    const sealed = ascon128aSeal(KEY, NONCE, hexToBytes('deadbeef'), hexToBytes('aa'));
    const tamperedTag = sealed.slice();
    tamperedTag[tamperedTag.length - 1] ^= 0x01;
    expect(ascon128aOpen(KEY, NONCE, tamperedTag, hexToBytes('aa'))).toBeNull();
    expect(ascon128aOpen(KEY, NONCE, sealed, hexToBytes('ab'))).toBeNull();
  });

  it('rejects a wrong key length', () => {
    expect(() => ascon128aEncrypt(new Uint8Array(15), NONCE, new Uint8Array())).toThrow(/16 bytes/);
  });

  it('compares tags without leaking length mismatches', () => {
    expect(constantTimeEqual(hexToBytes('0102'), hexToBytes('0102'))).toBe(true);
    expect(constantTimeEqual(hexToBytes('0102'), hexToBytes('0103'))).toBe(false);
    expect(constantTimeEqual(hexToBytes('0102'), hexToBytes('010203'))).toBe(false);
  });

  it('returns null for a truncated tag', () => {
    expect(ascon128aDecrypt(KEY, NONCE, new Uint8Array(), hexToBytes('00'))).toBeNull();
  });
});
