/**
 * PCG64 (128-bit LCG, XSL-RR output) with a 64-bit BigInt state.
 *
 * Deterministic across platforms: the same seed and stream always produce the
 * same sequence, which is what makes the Merkle flight recorder replayable.
 */

const MASK64 = (1n << 64n) - 1n;
const MASK128 = (1n << 128n) - 1n;
const MULTIPLIER = 0x2360ed051fc65da44385df649fccf645n;

/** FNV-1a 64-bit hash for string seeds and stream labels. */
export function fnv1a64(text: string): bigint {
  let hash = 0xcbf29ce484222325n;
  for (let i = 0; i < text.length; i++) {
    hash ^= BigInt(text.charCodeAt(i));
    hash = (hash * 0x100000001b3n) & MASK64;
  }
  return hash;
}

export class Pcg64 {
  private state: bigint;
  private readonly inc: bigint;

  constructor(seed: bigint | number | string, stream: bigint = 1n) {
    const seedValue =
      typeof seed === 'string' ? fnv1a64(seed) : typeof seed === 'number' ? BigInt(Math.trunc(seed)) : seed & MASK128;
    this.state = 0n;
    this.inc = ((stream << 1n) | 1n) & MASK128;
    this.advance();
    this.state = (this.state + seedValue) & MASK128;
    this.advance();
  }

  private advance(): bigint {
    this.state = (this.state * MULTIPLIER + this.inc) & MASK128;
    return this.state;
  }

  /** XSL-RR output: xor the 128-bit state halves, then rotate. */
  nextUint64(): bigint {
    const old = this.state;
    this.advance();
    const xorshifted = ((old >> 64n) ^ old) & MASK64;
    const rot = Number(old >> 122n);
    return ((xorshifted >> BigInt(rot)) | (xorshifted << BigInt(64 - rot))) & MASK64;
  }

  /** Uniform double in [0, 1) with 53 bits of precision. */
  next(): number {
    return Number(this.nextUint64() >> 11n) / 2 ** 53;
  }

  /** Uniform integer in [0, bound). */
  nextInt(bound: number): number {
    if (!Number.isInteger(bound) || bound <= 0) throw new Error('pcg64: bound must be a positive integer');
    return Math.floor(this.next() * bound);
  }

  /** Standard normal pair via Box-Muller. */
  nextGaussian(): number {
    const u = Math.max(this.next(), 1e-12);
    const v = this.next();
    return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
  }

  /** Independent stream derived from a label. */
  fork(label: string): Pcg64 {
    return new Pcg64(fnv1a64(label), 1n);
  }

  /** Current 128-bit state, for debugging and determinism tests. */
  peekState(): bigint {
    return this.state;
  }
}
