/**
 * Ascon-AEAD128 (Ascon-128a) authenticated encryption.
 *
 * Reference: NIST SP 800-232, Ascon v1.2 (rate 128 bits, a=12, b=8, 128-bit tag).
 * Validated against the official ascon-c LWC KAT vectors in ascon.test.ts.
 */

const MASK64 = (1n << 64n) - 1n;
const RATE = 16;
const TAG_BYTES = 16;

const P12_ROUNDS = [0xf0, 0xe1, 0xd2, 0xc3, 0xb4, 0xa5, 0x96, 0x87, 0x78, 0x69, 0x5a, 0x4b];
const P8_ROUNDS = P12_ROUNDS.slice(4);

const IV =
  (1n << 0n) | (12n << 16n) | (8n << 20n) | (BigInt(TAG_BYTES * 8) << 24n) | (BigInt(RATE) << 40n);

function rotr64(x: bigint, n: number): bigint {
  const k = BigInt(n % 64);
  return ((x >> k) | (x << (64n - k))) & MASK64;
}

function round(s: bigint[], c: number): void {
  s[2] ^= BigInt(c);
  s[0] ^= s[4];
  s[4] ^= s[3];
  s[2] ^= s[1];
  const t0 = s[0] ^ (~s[1] & s[2]);
  const t1 = s[1] ^ (~s[2] & s[3]);
  const t2 = s[2] ^ (~s[3] & s[4]);
  const t3 = s[3] ^ (~s[4] & s[0]);
  const t4 = s[4] ^ (~s[0] & s[1]);
  const u1 = t1 ^ t0;
  const u0 = t0 ^ t4;
  const u3 = t3 ^ t2;
  const u2 = ~t2 & MASK64;
  s[0] = u0 ^ rotr64(u0, 19) ^ rotr64(u0, 28);
  s[1] = u1 ^ rotr64(u1, 61) ^ rotr64(u1, 39);
  s[2] = u2 ^ rotr64(u2, 1) ^ rotr64(u2, 6);
  s[3] = u3 ^ rotr64(u3, 10) ^ rotr64(u3, 17);
  s[4] = t4 ^ rotr64(t4, 7) ^ rotr64(t4, 41);
}

function permute(s: bigint[], rounds: number[]): void {
  for (const c of rounds) round(s, c);
}

function loadWord(bytes: Uint8Array, offset: number, length: number): bigint {
  let x = 0n;
  for (let i = 0; i < length; i++) x |= BigInt(bytes[offset + i] ?? 0) << BigInt(8 * i);
  return x;
}

function storeWord(out: Uint8Array, offset: number, x: bigint, length: number): void {
  for (let i = 0; i < length; i++) out[offset + i] = Number((x >> BigInt(8 * i)) & 0xffn);
}

function pad(byteIndex: number): bigint {
  return 0x01n << BigInt(8 * byteIndex);
}

function assertKeyAndNonce(key: Uint8Array, nonce: Uint8Array): void {
  if (key.length !== 16) throw new Error(`Ascon-128a key must be 16 bytes, got ${key.length}`);
  if (nonce.length !== 16) throw new Error(`Ascon-128a nonce must be 16 bytes, got ${nonce.length}`);
}

function initialize(key: Uint8Array, nonce: Uint8Array): bigint[] {
  assertKeyAndNonce(key, nonce);
  const k0 = loadWord(key, 0, 8);
  const k1 = loadWord(key, 8, 8);
  const s = [IV, k0, k1, loadWord(nonce, 0, 8), loadWord(nonce, 8, 8)];
  permute(s, P12_ROUNDS);
  s[3] ^= k0;
  s[4] ^= k1;
  return s;
}

function absorbAssociatedData(s: bigint[], ad: Uint8Array): void {
  let offset = 0;
  let remaining = ad.length;
  while (remaining >= RATE) {
    s[0] ^= loadWord(ad, offset, 8);
    s[1] ^= loadWord(ad, offset + 8, 8);
    permute(s, P8_ROUNDS);
    offset += RATE;
    remaining -= RATE;
  }
  if (remaining >= 8) {
    s[0] ^= loadWord(ad, offset, 8);
    s[1] ^= loadWord(ad, offset + 8, remaining - 8);
    s[1] ^= pad(remaining - 8);
  } else if (remaining > 0) {
    s[0] ^= loadWord(ad, offset, remaining);
    s[0] ^= pad(remaining);
  }
  permute(s, P8_ROUNDS);
}

function finalize(s: bigint[], key: Uint8Array): Uint8Array {
  const k0 = loadWord(key, 0, 8);
  const k1 = loadWord(key, 8, 8);
  s[2] ^= k0;
  s[3] ^= k1;
  permute(s, P12_ROUNDS);
  s[3] ^= k0;
  s[4] ^= k1;
  const tag = new Uint8Array(TAG_BYTES);
  storeWord(tag, 0, s[3], 8);
  storeWord(tag, 8, s[4], 8);
  return tag;
}

/** Encrypt with Ascon-128a; returns ciphertext and a 16-byte tag. */
export function ascon128aEncrypt(
  key: Uint8Array,
  nonce: Uint8Array,
  plaintext: Uint8Array,
  associatedData: Uint8Array = new Uint8Array(),
): { ciphertext: Uint8Array; tag: Uint8Array } {
  const s = initialize(key, nonce);
  if (associatedData.length > 0) absorbAssociatedData(s, associatedData);
  s[4] ^= 0x80n << 56n;

  const ciphertext = new Uint8Array(plaintext.length);
  let offset = 0;
  let remaining = plaintext.length;
  while (remaining >= RATE) {
    s[0] ^= loadWord(plaintext, offset, 8);
    s[1] ^= loadWord(plaintext, offset + 8, 8);
    storeWord(ciphertext, offset, s[0], 8);
    storeWord(ciphertext, offset + 8, s[1], 8);
    permute(s, P8_ROUNDS);
    offset += RATE;
    remaining -= RATE;
  }
  if (remaining >= 8) {
    s[0] ^= loadWord(plaintext, offset, 8);
    s[1] ^= loadWord(plaintext, offset + 8, remaining - 8);
    storeWord(ciphertext, offset, s[0], 8);
    storeWord(ciphertext, offset + 8, s[1], remaining - 8);
    s[1] ^= pad(remaining - 8);
  } else {
    s[0] ^= loadWord(plaintext, offset, remaining);
    storeWord(ciphertext, offset, s[0], remaining);
    s[0] ^= pad(remaining);
  }
  return { ciphertext, tag: finalize(s, key) };
}

export function constantTimeEqual(a: Uint8Array, b: Uint8Array): boolean {
  if (a.length !== b.length) return false;
  let diff = 0;
  for (let i = 0; i < a.length; i++) diff |= a[i] ^ b[i];
  return diff === 0;
}

/** Decrypt and authenticate with Ascon-128a; returns null when the tag is invalid. */
export function ascon128aDecrypt(
  key: Uint8Array,
  nonce: Uint8Array,
  ciphertext: Uint8Array,
  tag: Uint8Array,
  associatedData: Uint8Array = new Uint8Array(),
): Uint8Array | null {
  if (tag.length !== TAG_BYTES) return null;
  const s = initialize(key, nonce);
  if (associatedData.length > 0) absorbAssociatedData(s, associatedData);
  s[4] ^= 0x80n << 56n;

  const plaintext = new Uint8Array(ciphertext.length);
  let offset = 0;
  let remaining = ciphertext.length;
  while (remaining >= RATE) {
    const c0 = loadWord(ciphertext, offset, 8);
    const c1 = loadWord(ciphertext, offset + 8, 8);
    storeWord(plaintext, offset, s[0] ^ c0, 8);
    storeWord(plaintext, offset + 8, s[1] ^ c1, 8);
    s[0] = c0;
    s[1] = c1;
    permute(s, P8_ROUNDS);
    offset += RATE;
    remaining -= RATE;
  }
  if (remaining >= 8) {
    const c0 = loadWord(ciphertext, offset, 8);
    const c1 = loadWord(ciphertext, offset + 8, remaining - 8);
    storeWord(plaintext, offset, s[0] ^ c0, 8);
    storeWord(plaintext, offset + 8, s[1] ^ c1, remaining - 8);
    s[0] = c0;
    s[1] = (s[1] & ~lowMask(remaining - 8)) | c1;
    s[1] ^= pad(remaining - 8);
  } else {
    const c0 = loadWord(ciphertext, offset, remaining);
    storeWord(plaintext, offset, s[0] ^ c0, remaining);
    s[0] = (s[0] & ~lowMask(remaining)) | c0;
    s[0] ^= pad(remaining);
  }
  const expected = finalize(s, key);
  return constantTimeEqual(expected, tag) ? plaintext : null;
}

function lowMask(bytes: number): bigint {
  return bytes <= 0 ? 0n : (1n << BigInt(8 * bytes)) - 1n;
}

/** Seal plaintext into ciphertext || tag. */
export function ascon128aSeal(
  key: Uint8Array,
  nonce: Uint8Array,
  plaintext: Uint8Array,
  associatedData: Uint8Array = new Uint8Array(),
): Uint8Array {
  const { ciphertext, tag } = ascon128aEncrypt(key, nonce, plaintext, associatedData);
  const out = new Uint8Array(ciphertext.length + TAG_BYTES);
  out.set(ciphertext, 0);
  out.set(tag, ciphertext.length);
  return out;
}

/** Open a sealed ciphertext || tag; returns null on authentication failure. */
export function ascon128aOpen(
  key: Uint8Array,
  nonce: Uint8Array,
  sealed: Uint8Array,
  associatedData: Uint8Array = new Uint8Array(),
): Uint8Array | null {
  if (sealed.length < TAG_BYTES) return null;
  const ciphertext = sealed.subarray(0, sealed.length - TAG_BYTES);
  const tag = sealed.subarray(sealed.length - TAG_BYTES);
  return ascon128aDecrypt(key, nonce, ciphertext, tag, associatedData);
}

export const ASCON128A_IV = IV;
export const ASCON128A_TAG_BYTES = TAG_BYTES;
export const ASCON128A_RATE = RATE;
