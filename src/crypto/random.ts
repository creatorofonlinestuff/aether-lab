export function randomBytes(length: number): Uint8Array {
  const source = globalThis.crypto;
  if (!source || typeof source.getRandomValues !== 'function') {
    throw new Error('secure random source unavailable');
  }
  const out = new Uint8Array(length);
  source.getRandomValues(out);
  return out;
}
