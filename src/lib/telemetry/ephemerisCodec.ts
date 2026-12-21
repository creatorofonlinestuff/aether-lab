/**
 * Low-bandwidth ephemeris codec.
 *
 * Pipeline per channel and block:
 *   1. quantize to signed integers with a per-channel scale
 *   2. second-order polynomial prediction residual  r_k = q_k - 2 q_{k-1} + q_{k-2}
 *   3. ZigZag to an unsigned integer
 *   4. Elias-Fano style bit packing: l low bits stored verbatim, the high
 *      part stored in unary. l is chosen per block to minimize the bit count.
 *
 * Every block stores its two preceding samples, so a block can be decoded
 * independently: random-access scrubbing is O(block size), independent of
 * the ephemeris length. Layout is little-endian and byte-stable.
 */

const MAGIC = [0x41, 0x45, 0x50, 0x31]; // "AEP1"
const VERSION = 1;
const DEFAULT_BLOCK_SIZE = 64;

export interface EphemerisCodecOptions {
  scales?: number[];
  blockSize?: number;
}

class ByteWriter {
  private bytes: number[] = [];

  u8(value: number): void {
    this.bytes.push(value & 0xff);
  }

  u16(value: number): void {
    this.bytes.push(value & 0xff, (value >>> 8) & 0xff);
  }

  u32(value: number): void {
    this.bytes.push(value & 0xff, (value >>> 8) & 0xff, (value >>> 16) & 0xff, (value >>> 24) & 0xff);
  }

  f64(value: number): void {
    const buffer = new ArrayBuffer(8);
    new DataView(buffer).setFloat64(0, value, true);
    for (const byte of new Uint8Array(buffer)) this.bytes.push(byte);
  }

  varint(value: number): void {
    let v = value >>> 0;
    while (v >= 0x80) {
      this.bytes.push((v & 0x7f) | 0x80);
      v >>>= 7;
    }
    this.bytes.push(v);
  }

  raw(data: Uint8Array): void {
    for (const byte of data) this.bytes.push(byte);
  }

  toUint8Array(): Uint8Array {
    return Uint8Array.from(this.bytes);
  }
}

class ByteReader {
  private view: DataView;
  private offset = 0;
  private data: Uint8Array;

  constructor(data: Uint8Array) {
    this.data = data;
    this.view = new DataView(data.buffer, data.byteOffset, data.byteLength);
  }

  get position(): number {
    return this.offset;
  }

  seek(offset: number): void {
    this.offset = offset;
  }

  u8(): number {
    return this.view.getUint8(this.offset++);
  }

  u16(): number {
    const value = this.view.getUint16(this.offset, true);
    this.offset += 2;
    return value;
  }

  u32(): number {
    const value = this.view.getUint32(this.offset, true);
    this.offset += 4;
    return value;
  }

  f64(): number {
    const value = this.view.getFloat64(this.offset, true);
    this.offset += 8;
    return value;
  }

  varint(): number {
    let value = 0;
    let shift = 0;
    while (true) {
      const byte = this.u8();
      value += (byte & 0x7f) * 2 ** shift;
      if ((byte & 0x80) === 0) break;
      shift += 7;
      if (shift > 35) throw new Error('ephemeris: varint overflow');
    }
    return value >>> 0;
  }

  raw(length: number): Uint8Array {
    const slice = this.data.subarray(this.offset, this.offset + length);
    this.offset += length;
    return slice;
  }
}

class BitWriter {
  private bytes: number[] = [];
  private current = 0;
  private bits = 0;

  bit(value: number): void {
    this.current |= (value & 1) << this.bits;
    this.bits++;
    if (this.bits === 8) {
      this.bytes.push(this.current);
      this.current = 0;
      this.bits = 0;
    }
  }

  write(value: number, count: number): void {
    let v = value >>> 0;
    for (let i = 0; i < count; i++) {
      this.bit(v & 1);
      v = Math.floor(v / 2);
    }
  }

  unary(value: number): void {
    for (let i = 0; i < value; i++) this.bit(0);
    this.bit(1);
  }

  finish(): Uint8Array {
    if (this.bits > 0) {
      this.bytes.push(this.current);
      this.current = 0;
      this.bits = 0;
    }
    return Uint8Array.from(this.bytes);
  }
}

class BitReader {
  private position = 0;
  private data: Uint8Array;

  constructor(data: Uint8Array) {
    this.data = data;
  }

  bit(): number {
    const byte = this.data[this.position >> 3];
    if (byte === undefined) throw new Error('ephemeris: truncated bitstream');
    const value = (byte >> (this.position & 7)) & 1;
    this.position++;
    return value;
  }

  read(count: number): number {
    let value = 0;
    for (let i = 0; i < count; i++) value += this.bit() * 2 ** i;
    return value;
  }

  unary(): number {
    let count = 0;
    while (this.bit() === 0) count++;
    return count;
  }
}

// Arithmetic ZigZag keeps the full safe-integer range; bitwise variants would
// silently truncate residuals to 32 bits.
export function zigzagEncode(value: number): number {
  if (!Number.isSafeInteger(value) || Math.abs(value) > 2 ** 32 - 1) throw new Error('ephemeris: residual overflow');
  return value >= 0 ? value * 2 : -value * 2 - 1;
}

export function zigzagDecode(value: number): number {
  return value % 2 === 0 ? value / 2 : -(value + 1) / 2;
}

function bestLowBits(values: number[]): number {
  let best = 0;
  let bestBits = Infinity;
  const max = values.reduce((m, value) => Math.max(m, value), 0);
  const upper = Math.min(30, Math.ceil(Math.log2(max + 1)));
  for (let l = 0; l <= upper; l++) {
    let bits = values.length * l;
    for (const value of values) bits += Math.floor(value / 2 ** l) + 1;
    if (bits < bestBits) {
      bestBits = bits;
      best = l;
    }
  }
  return best;
}

function validate(samples: number[][], channels: number): void {
  if (samples.length < 2) throw new Error('ephemeris: at least two samples are required');
  for (const sample of samples) {
    if (sample.length !== channels) throw new Error('ephemeris: channel count mismatch');
    if (!sample.every((value) => Number.isFinite(value))) throw new Error('ephemeris: non-finite sample');
  }
}

/** Quantized integer samples plus the scales used to store them. */
export function quantizeEphemeris(samples: number[][], scales: number[]): number[][] {
  const quantized = samples.map((sample) =>
    sample.map((value, channel) => {
      const q = Math.round(value / scales[channel]);
      if (!Number.isSafeInteger(q) || Math.abs(q) >= 2 ** 30) throw new Error('ephemeris: quantized value out of range');
      return q;
    }),
  );
  return quantized;
}

/** Encode a multi-channel ephemeris into the compact binary format. */
export function encodeEphemeris(samples: number[][], options: EphemerisCodecOptions = {}): Uint8Array {
  const channels = samples[0]?.length ?? 0;
  if (channels < 1 || channels > 64) throw new Error('ephemeris: channels must be in [1, 64]');
  validate(samples, channels);
  const scales =
    options.scales ??
    Array.from({ length: channels }, (_, channel) => {
      const max = samples.reduce((m, sample) => Math.max(m, Math.abs(sample[channel])), 1e-12);
      return max / 2 ** 20;
    });
  if (scales.length !== channels || scales.some((scale) => !(scale > 0) || !Number.isFinite(scale))) {
    throw new Error('ephemeris: invalid scales');
  }
  const blockSize = options.blockSize ?? DEFAULT_BLOCK_SIZE;
  if (blockSize < 8 || blockSize > 1024) throw new Error('ephemeris: block size must be in [8, 1024]');
  const count = samples.length;
  const quantized = quantizeEphemeris(samples, scales);

  const writer = new ByteWriter();
  for (const byte of MAGIC) writer.u8(byte);
  writer.u8(VERSION);
  writer.u16(channels);
  writer.u32(count);
  writer.u16(blockSize);
  for (const scale of scales) writer.f64(scale);
  // Seeds are sample-major: index 0 for every channel, then index 1.
  for (let sample = 0; sample < 2; sample++) {
    for (let channel = 0; channel < channels; channel++) writer.varint(zigzagEncode(quantized[sample][channel]));
  }

  const blockCount = count > 2 ? Math.ceil((count - 2) / blockSize) : 0;
  writer.u32(blockCount);
  const tableOffset = writer.toUint8Array().length;
  for (let block = 0; block < blockCount; block++) writer.u32(0);

  const offsets: number[] = [];
  for (let block = 0; block < blockCount; block++) {
    offsets.push(writer.toUint8Array().length);
    const start = 2 + block * blockSize;
    const end = Math.min(count, start + blockSize);
    for (let channel = 0; channel < channels; channel++) {
      const prev2 = quantized[start - 2][channel];
      const prev1 = quantized[start - 1][channel];
      writer.varint(zigzagEncode(prev2));
      writer.varint(zigzagEncode(prev1));
      const residuals: number[] = [];
      let a = prev2;
      let b = prev1;
      for (let k = start; k < end; k++) {
        const q = quantized[k][channel];
        residuals.push(zigzagEncode(q - (2 * b - a)));
        a = b;
        b = q;
      }
      const lowBits = bestLowBits(residuals);
      const low = new BitWriter();
      const high = new BitWriter();
      for (const value of residuals) {
        low.write(value % 2 ** lowBits, lowBits);
        high.unary(Math.floor(value / 2 ** lowBits));
      }
      const lowBytes = low.finish();
      const highBytes = high.finish();
      writer.u8(lowBits);
      writer.varint(lowBytes.length);
      writer.varint(highBytes.length);
      writer.raw(lowBytes);
      writer.raw(highBytes);
    }
  }
  const bytes = writer.toUint8Array();
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  offsets.forEach((offset, block) => view.setUint32(tableOffset + block * 4, offset, true));
  return bytes;
}

interface Header {
  channels: number;
  count: number;
  blockSize: number;
  scales: number[];
  seeds: number[][];
  blockCount: number;
  tableOffset: number;
  blockDataStart: number;
}

function readHeader(buffer: Uint8Array): Header {
  const reader = new ByteReader(buffer);
  for (const expected of MAGIC) if (reader.u8() !== expected) throw new Error('ephemeris: bad magic');
  const version = reader.u8();
  if (version !== VERSION) throw new Error(`ephemeris: unsupported version ${version}`);
  const channels = reader.u16();
  const count = reader.u32();
  const blockSize = reader.u16();
  if (channels < 1 || channels > 64 || count < 2 || blockSize < 8) throw new Error('ephemeris: corrupt header');
  const scales = Array.from({ length: channels }, () => reader.f64());
  const seeds = Array.from({ length: count >= 2 ? 2 : count }, () =>
    Array.from({ length: channels }, () => zigzagDecode(reader.varint())),
  );
  const blockCount = reader.u32();
  const tableOffset = reader.position;
  reader.seek(tableOffset + blockCount * 4);
  return { channels, count, blockSize, scales, seeds, blockCount, tableOffset, blockDataStart: reader.position };
}

function decodeBlock(header: Header, buffer: Uint8Array, block: number): number[][] {
  const { channels, count, blockSize, tableOffset, blockDataStart } = header;
  const view = new DataView(buffer.buffer, buffer.byteOffset, buffer.byteLength);
  const offset = view.getUint32(tableOffset + block * 4, true);
  const reader = new ByteReader(buffer);
  reader.seek(offset || blockDataStart);
  const start = 2 + block * blockSize;
  const end = Math.min(count, start + blockSize);
  const out: number[][] = [];
  for (let k = start; k < end; k++) out.push(new Array<number>(channels).fill(0));
  for (let channel = 0; channel < channels; channel++) {
    let prev2 = zigzagDecode(reader.varint());
    let prev1 = zigzagDecode(reader.varint());
    const lowBits = reader.u8();
    const lowLength = reader.varint();
    const highLength = reader.varint();
    const low = new BitReader(reader.raw(lowLength));
    const high = new BitReader(reader.raw(highLength));
    for (let k = 0; k < end - start; k++) {
      const value = high.unary() * 2 ** lowBits + low.read(lowBits);
      const q = 2 * prev1 - prev2 + zigzagDecode(value);
      out[k][channel] = q;
      prev2 = prev1;
      prev1 = q;
    }
  }
  return out;
}

/** Decode every sample of an ephemeris buffer. */
export function decodeEphemeris(buffer: Uint8Array): number[][] {
  const header = readHeader(buffer);
  const out: number[][] = header.seeds.map((seed) => seed.map((q, channel) => q * header.scales[channel]));
  for (let block = 0; block < header.blockCount; block++) {
    for (const sample of decodeBlock(header, buffer, block)) {
      out.push(sample.map((q, channel) => q * header.scales[channel]));
    }
  }
  return out;
}

/** O(1) random access: only the containing block is decoded. */
export function decodeEphemerisAt(buffer: Uint8Array, index: number): number[] {
  const header = readHeader(buffer);
  if (index < 0 || index >= header.count) throw new Error('ephemeris: index out of range');
  if (index < 2) return header.seeds[index].map((q, channel) => q * header.scales[channel]);
  const block = Math.floor((index - 2) / header.blockSize);
  const within = (index - 2) % header.blockSize;
  const sample = decodeBlock(header, buffer, block)[within];
  return sample.map((q, channel) => q * header.scales[channel]);
}

/** Decode a half-open index range without touching the rest of the buffer. */
export function decodeEphemerisRange(buffer: Uint8Array, start: number, end: number): number[][] {
  const header = readHeader(buffer);
  if (start < 0 || end > header.count || start > end) throw new Error('ephemeris: range out of bounds');
  const out: number[][] = [];
  const firstBlock = start < 2 ? 0 : Math.floor((start - 2) / header.blockSize);
  const lastBlock = end <= 2 ? -1 : Math.floor((end - 3) / header.blockSize);
  for (let index = start; index < Math.min(end, 2); index++) {
    out.push(header.seeds[index].map((q, channel) => q * header.scales[channel]));
  }
  for (let block = firstBlock; block <= lastBlock; block++) {
    const decoded = decodeBlock(header, buffer, block);
    const blockStart = 2 + block * header.blockSize;
    for (let k = 0; k < decoded.length; k++) {
      const index = blockStart + k;
      if (index < start || index >= end) continue;
      out.push(decoded[k].map((q, channel) => q * header.scales[channel]));
    }
  }
  return out;
}

/** Wire reduction (0.8 means 80% smaller than raw float64 samples). */
export function ephemerisCompression(samples: number[][], buffer: Uint8Array): number {
  const raw = samples.length * (samples[0]?.length ?? 0) * 8;
  return raw === 0 ? 0 : 1 - buffer.length / raw;
}

/** Channel scales recorded in a buffer header. */
export function ephemerisScales(buffer: Uint8Array): number[] {
  return readHeader(buffer).scales;
}

/** Sample count recorded in a buffer header. */
export function ephemerisCount(buffer: Uint8Array): number {
  return readHeader(buffer).count;
}
