# AetherLab Crypto Spec

Status: simulation-grade cryptography for the AetherLab space-link and mission
vault. This is **not** flight-certified and must not protect real spacecraft
commands.

## 1. Goals and threat model

- Uplink commands and downlink telemetry are confidential and authenticated.
- Frames cannot be modified, reordered beyond a bounded window, or replayed.
- Exported TLE sets and docking logs carry two independent signatures so a
  verifier can require both classical and post-quantum approval.
- Assumed attacker: can observe, inject, drop, delay and replay frames; can
  modify exported files; has no access to the session master secret or the
  signing secret keys.
- Out of scope: endpoint compromise, key exchange/PKI, identity trust,
  side-channel resistance in JavaScript, traffic analysis.

## 2. Primitives

| Purpose | Primitive | Parameters | Implementation |
| --- | --- | --- | --- |
| Link AEAD | Ascon-AEAD128 (Ascon-128a) | 128-bit key, 128-bit nonce, 128-bit tag, rate 16 bytes, a=12, b=8 | `src/crypto/ascon.ts`, validated against the official ascon-c `LWC_AEAD_KAT_128_128.txt` vectors |
| Frame MAC | BLAKE3 keyed MAC | 256-bit key, 256-bit output | `@noble/hashes` |
| Key derivation | BLAKE3 derive-key mode | Domain-separated context strings | `src/crypto/blake3.ts` |
| Classical signature | Ed25519 | 32-byte public key, 64-byte signature | `@noble/curves` |
| Post-quantum signature | ML-DSA-65 (FIPS 204) | 1952-byte public key, 3309-byte signature | `@noble/post-quantum` |

Ascon is the NIST lightweight-AEAD standard (SP 800-232). BLAKE3 provides a
second, independent authentication layer. ML-DSA-65 is the NIST category-3
post-quantum signature; Ed25519 is the classical companion. Both signatures are
required on export verification.

## 3. Link frame format

Every frame is `header || Ascon(ciphertext || tag) || BLAKE3-MAC`, little-endian
Ascon words and big-endian header integers. All lengths in bytes.

| Offset | Size | Field |
| --- | --- | --- |
| 0 | 4 | Magic `AELK` |
| 4 | 1 | Version `1` |
| 5 | 1 | Direction: `1` uplink, `2` downlink |
| 6 | 8 | Sequence number, uint64 big-endian, per direction |
| 14 | 8 | Timestamp, Unix milliseconds, uint64 big-endian |
| 22 | 2 | Payload length, uint16 big-endian |
| 24 | 4 | Key id, uint32 big-endian |
| 28 | 4 | Reserved, zero |
| 32 | n | Ascon-128a ciphertext |
| 32+n | 16 | Ascon-128a tag |
| 48+n | 32 | BLAKE3 keyed MAC over bytes `[0, 48+n)` |

- Associated data for Ascon = the 32-byte header.
- Nonce = `sequence (8 bytes BE) || direction code (1 byte) || 7 zero bytes`.
  A key is direction-specific and the sequence is monotonic, so nonces never
  repeat under a key.
- Keys are derived from a 32-byte session master:
  - `aeadKey = BLAKE3-DERIVE(master, "aether/link/<direction>/ascon-128a", 16)`
  - `macKey = BLAKE3-DERIVE(master, "aether/link/<direction>/blake3-mac", 32)`
- Receive order: length/shape checks, direction check, constant-time BLAKE3 MAC
  check, Ascon tag check, then replay-window check. Any failure discards the
  frame and does not advance the window.
- Replay window: 64 frames. Frames newer than the highest accepted sequence are
  accepted and shift the bitmap; older unseen frames inside the window are
  accepted once; duplicates and frames older than the window are rejected.

## 4. Dual-signed mission exports

Envelope (`SignedDocument`):

```json
{
  "format": "aetherlab-signed-document",
  "version": 1,
  "kind": "tle | docking-log | mission",
  "issuedAt": "<ISO-8601>",
  "payloadHash": "<BLAKE3-256 hex of payload UTF-8 bytes>",
  "payload": "<TLE text or JSON string>",
  "signatures": {
    "ed25519": { "algorithm": "Ed25519", "publicKey": "<hex>", "signature": "<hex>" },
    "mlDsa65": { "algorithm": "ML-DSA-65", "publicKey": "<hex>", "signature": "<hex>" }
  }
}
```

Both signatures cover exactly:

```
AETHER-SIG-V1\n<kind>\n<issuedAt>\n<payloadHash>
```

Verification recomputes the payload hash, rebuilds the signed bytes and checks
both signatures. The document is accepted only when the hash and **both**
signatures verify. A verifier that only supports one algorithm can still see
which half failed, but must not treat a single valid signature as acceptance.

Key generation: a 32-byte seed is expanded with BLAKE3 derive-key into separate
Ed25519 and ML-DSA-65 seeds (`aether/sign/ed25519`,
`aether/sign/ml-dsa-65`). In the cockpit the seed is random per session; the
public keys travel in the envelope. There is no certificate chain, so the
envelope proves integrity and possession of the private keys, not operator
identity.

## 5. Key lifecycle

- Link master and signing seed are generated with `crypto.getRandomValues` on
  first use and live only in memory for the session. Nothing is persisted.
- Exported envelopes contain public keys and signatures only.
- Rotating a session (reload) invalidates old link replay state; old signed
  envelopes remain verifiable because their public keys are embedded.

## 6. Test coverage

- Ascon KAT counts 1 and 35 from ascon-c (empty and non-empty plaintext/AD),
  multi-block round-trip, tampered tag/AD rejection, key-length validation.
- Link: seal/open both directions, sequence monotonicity, tampering, wrong
  direction, truncation, replay, out-of-order acceptance and window expiry.
- Signer: dual verification, standard signature sizes, tampered payload,
  one-signature failure, unknown format.

Run: `npx vitest run src/crypto`.

## 7. Limitations

- JavaScript/BigInt Ascon is not constant-time and has no side-channel
  hardening. The BLAKE3 and signature libraries are third-party audited-style
  implementations but are not certified.
- No key agreement, no certificates, no secure key storage, no ratcheting.
- The replay window is per process instance; a restart resets it.
