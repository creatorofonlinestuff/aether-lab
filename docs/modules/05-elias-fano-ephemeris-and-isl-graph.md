# 05 · Elias-Fano Ephemeris & ISL Graph

> **Status: codec/CSR/recorder shipped; GDOP/link budget target.**
> TypeScript: `src/lib/telemetry/ephemerisCodec.ts`, `pcg64.ts`,
> `flightRecorder.ts`, `src/sim/csrConstellation.ts`.
> Go: `internal/telemetry/ephemeris.go`, `internal/dispersion/montecarlo.go`.
> Tests: `ephemerisCodec.test.ts`, `pcg64.test.ts`, `flightRecorder.test.ts`,
> `csrConstellation.test.ts`, `internal/telemetry/ephemeris_test.go`.

## 1. Purpose & Aerospace Problem Solved

Deep-space telemetry is bandwidth-starved and intermittent. A cislunar relay
network must ship orbit ephemerides, link quality and visibility state over a
few kilobits per second while keeping random-access scrubbing on the ground.
Four compression/graph primitives solve that:

1. **Second-order Delta + ZigZag.** Ephemeris channels are smooth, so the
   second difference is small and centred on zero. ZigZag maps signed residuals
   to unsigned integers without wasting a sign bit.
2. **Elias-Fano bit packing.** For each block the codec chooses the low-bit
   count `l` that minimises `n*l + sum(floor(v/2^l)+1)`; low bits are stored
   verbatim, high parts in unary. Blocks are independently decodable because
   each stores its two preceding samples.
3. **CSR graph + succinct bitvector.** Inter-satellite links and ground
   visibility form a sparse graph; compressed sparse row storage keeps BFS
   sub-millisecond for 100+ nodes, and a rank/select bitvector stores raw
   visibility bits in O(1) rank queries.
4. **PCG64 + Merkle flight recorder.** A deterministic 128-bit LCG stream
   makes drills replayable; SHA-256 frames form an append-only DAG whose replay
   package is a seed plus command log under 2 KB.

The GDOP/PDOP and Ka-band link-budget stage is the target extension: it turns
relay geometry and RF physics into the numbers the codec ships.

## 2. Architecture & Data Flow Diagram

```
  f64 samples [k][channel]
        │ quantize (per-channel scale)
        ▼
  int32 q[k][c] ──▶ 2nd-order delta ──▶ ZigZag ──▶ bestLowBits(l)
        │                                           │
        │                          ┌────────────────┴────────────────┐
        │                          ▼                                 ▼
        │                    low bits (l)                    high parts (unary)
        │                          └──────────┬──────────────────────┘
        ▼                                     ▼
  block table (u32 offsets) ──▶ AEP1 byte stream ──▶ Go Encode/DecodeAll
        │                                     (byte-exact golden fixture)
        ▼
  decodeEphemerisAt(index)  O(block size)

  relay positions + user position
        │
        ▼
  H = [ LOS_i , 1 ]  (visible relays)
        ▼
  (H^T H)^-1 ──▶ GDOP = sqrt(tr), PDOP = sqrt(tr position block)
        │
        ▼
  Friis FSPL + Eb/N0 + LDPC gain ──▶ max rate (kbps)
        │
        ▼
  packet samples [GDOP, PDOP, EbN0, kbps] ──▶ ephemeris codec ──▶ downlink
```

## 3. Public Contracts, Governing Equations & `1e-9` Parity Rules

### 3.1 Contracts

| Symbol | Signature | Guarantee |
| --- | --- | --- |
| `encodeEphemeris` | `(samples, options?) => Uint8Array` | `AEP1` header, block table, byte-stable little-endian layout. |
| `decodeEphemeris` | `(buffer) => number[][]` | Full decode; throws on malformed input. |
| `decodeEphemerisAt` | `(buffer, index) => number[]` | O(block size) random access. |
| `decodeEphemerisRange` | `(buffer, start, end) => number[][]` | Half-open range without touching other blocks. |
| `ephemerisCompression` | `(samples, buffer) => number` | `1 - encoded/raw`, > 0.8 on the reference fixture. |
| `buildCsrGraph` | `(n, edges, symmetric?) => CsrGraph` | Sorted, deterministic adjacency. |
| `bfs` | `(csr, sources) => BfsResult` | Distances, parents, visited count. |
| `SuccinctBitvector` | `new (bits)` | `get`, `rank1`, `select1`, `count1`. |
| `buildVisibilityGraph` | `(positions, options) => VisibilityGraph` | ISL + ground edges, succinct visibility bits. |
| `Pcg64` | `new (seed, stream?)` | XSL-RR output, `fork(label)` sub-streams. |
| `MerkleFlightRecorder` | `static open(store, seed)` | Append-only DAG, `verify()`, `exportReplay()`. |
| `relayDop` | `(userKm, relays, maskDeg?) => DopResult` | **Target**; GDOP/PDOP/HDOP/VDOP/TDOP. |
| `linkBudget` | `(config) => LinkBudgetResult` | **Target**; FSPL, Eb/N0, margin, max rate. |

### 3.2 Governing equations

**Residual and ZigZag** for quantised channel samples \(q_k\):

\[
r_k=q_k-2q_{k-1}+q_{k-2},\qquad
\mathrm{zz}(r)=\begin{cases}2r & r\ge 0\\ -2r-1 & r<0\end{cases}
\]

**Elias-Fano cost** for a block of \(n\) unsigned residuals:

\[
\mathrm{bits}(l)=n\,l+\sum_{i=1}^{n}\left(\left\lfloor \frac{v_i}{2^l}\right\rfloor+1\right),
\qquad
l^\star=\arg\min_{0\le l\le 30}\mathrm{bits}(l).
\]

**GDOP/PDOP** for range measurements with an unknown receiver clock:

\[
H=\begin{bmatrix}\hat{\mathbf e}_1^T & 1\\ \vdots & \vdots\\ \hat{\mathbf e}_m^T & 1\end{bmatrix},
\qquad
Q=(H^TH)^{-1},
\]

\[
\mathrm{GDOP}=\sqrt{\operatorname{tr}Q},\quad
\mathrm{PDOP}=\sqrt{Q_{11}+Q_{22}+Q_{33}},\quad
\mathrm{TDOP}=\sqrt{Q_{44}}.
\]

For a regular tetrahedron of four relays, \(\sum \hat e_i\hat e_i^T=\frac43 I\),
so \(PDOP=1.5\) and \(GDOP=\sqrt{2.5}\approx1.5811\).

**Friis free-space path loss** with range \(d\) in km and frequency \(f\) in GHz:

\[
\mathrm{FSPL}_{dB}=92.45+20\log_{10}d_{km}+20\log_{10}f_{GHz}.
\]

**Link budget** (dBW, dB-Hz):

\[
P_r=P_t+G_t+G_r-\mathrm{FSPL}-L,
\qquad
N=-204+10\log_{10}B+NF,
\]

\[
\frac{E_b}{N_0}=P_r-N-10\log_{10}R_b,
\qquad
R_{b,\max}=10^{\left(P_r-N-\left(E_b/N_0\right)_{\mathrm{req}}\right)/10}.
\]

The required \(E_b/N_0\) includes LDPC coding gain and an implementation
margin; the link closes when the actual \(E_b/N_0\) exceeds the requirement.

### 3.3 Parity rules

- **P1 (codec):** TypeScript and Go must produce **identical bytes** for the
  same samples/options. The golden fixture
  `internal/telemetry/testdata/ephemeris_golden.json` is the contract.
- **P1 (CSR):** offsets, targets and weights are integers; compare exactly
  after canonical row sorting.
- **P1 (PCG64):** the 128-bit state and XSL-RR output are exact integers;
  compare as hex strings.
- **P1 (Merkle):** SHA-256 hashes are exact hex.
- **P2 (GDOP/link):** real-valued; `1e-9 * max(1, |value|)`.
- **P2 (decoded samples):** lossy by design; the bound is half a quantisation
  step, `|decoded - original| <= scale/2 + 1e-12`, not `1e-9`.
- **P4:** visibility edge lists are sorted by `(a, b)` before comparison.

## 4. Core Reference Implementation Code

### 4.1 Quantisation, ZigZag and optimal low-bit selection (TypeScript)

```ts
// src/lib/telemetry/ephemerisCodec.ts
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
```

### 4.2 Block encode loop (TypeScript)

```ts
// src/lib/telemetry/ephemerisCodec.ts (condensed)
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
```

### 4.3 Independent block decode and O(1) random access (TypeScript)

```ts
// src/lib/telemetry/ephemerisCodec.ts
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

export function decodeEphemerisAt(buffer: Uint8Array, index: number): number[] {
  const header = readHeader(buffer);
  if (index < 0 || index >= header.count) throw new Error('ephemeris: index out of range');
  if (index < 2) return header.seeds[index].map((q, channel) => q * header.scales[channel]);
  const block = Math.floor((index - 2) / header.blockSize);
  const within = (index - 2) % header.blockSize;
  const sample = decodeBlock(header, buffer, block)[within];
  return sample.map((q, channel) => q * header.scales[channel]);
}
```

### 4.4 Go parity: ZigZag, low bits and block payload

```go
// internal/telemetry/ephemeris.go
func zigzagEncode(v int64) uint64 { return uint64(v<<1) ^ uint64(v>>63) }
func zigzagDecode(v uint64) int64 { return int64(v>>1) ^ -int64(v&1) }

func bestLowBits(values []uint64) int {
	var max uint64
	for _, v := range values {
		if v > max {
			max = v
		}
	}
	upper := 30
	if max > 0 {
		if candidate := int(math.Ceil(math.Log2(float64(max + 1)))); candidate < upper {
			upper = candidate
		}
	}
	best, bestBits := 0, math.MaxInt64
	for l := 0; l <= upper; l++ {
		bits := len(values) * l
		for _, v := range values {
			bits += int(v>>uint(l)) + 1
			if bits >= bestBits {
				break
			}
		}
		if bits < bestBits {
			bestBits = bits
			best = l
		}
	}
	return best
}
```

Note the Go `bestLowBits` breaks early once a candidate cannot beat the
current best; the selected `l` is nevertheless identical to TypeScript.

### 4.5 CSR graph and succinct bitvector (TypeScript)

```ts
// src/sim/csrConstellation.ts
export function buildCsrGraph(n: number, edges: CsrEdge[], symmetric = true): CsrGraph {
  if (!Number.isInteger(n) || n < 1) throw new Error('csr: node count must be a positive integer');
  const directed: CsrEdge[] = [];
  for (const edge of edges) {
    if (edge.a < 0 || edge.a >= n || edge.b < 0 || edge.b >= n) throw new Error('csr: edge endpoint out of range');
    directed.push(edge);
    if (symmetric && edge.a !== edge.b) directed.push({ a: edge.b, b: edge.a, weight: edge.weight });
  }
  const offsets = new Int32Array(n + 1);
  for (const edge of directed) offsets[edge.a + 1]++;
  for (let i = 0; i < n; i++) offsets[i + 1] += offsets[i];
  const targets = new Int32Array(directed.length);
  const weights = new Float64Array(directed.length);
  const cursor = offsets.slice(0, n);
  for (const edge of directed) {
    const slot = cursor[edge.a]++;
    targets[slot] = edge.b;
    weights[slot] = edge.weight ?? 1;
  }
  // Sort each row by target for deterministic traversal.
  // ...
  return { n, offsets, targets, weights };
}

rank1(index: number): number {
  const clamped = Math.max(0, Math.min(this.length, index));
  const word = clamped >> 5;
  const offset = clamped & 31;
  const block = Math.floor(word / SuccinctBitvector.WORDS_PER_RANK);
  let count = this.rankBlocks[block];
  for (let w = block * SuccinctBitvector.WORDS_PER_RANK; w < word; w++) count += popcount32(this.words[w]);
  if (offset > 0 && word < this.words.length) count += popcount32(this.words[word] & ((1 << offset) - 1));
  return count;
}
```

### 4.6 PCG64 and Merkle frame hashing (TypeScript)

```ts
// src/lib/telemetry/pcg64.ts
nextUint64(): bigint {
  const old = this.state;
  this.advance();
  const xorshifted = ((old >> 64n) ^ old) & MASK64;
  const rot = Number(old >> 122n);
  return ((xorshifted >> BigInt(rot)) | (xorshifted << BigInt(64 - rot))) & MASK64;
}

// src/lib/telemetry/flightRecorder.ts
function frameHash(frame: Omit<FlightFrame, 'hash'>): string {
  const canonical = canonicalJson({
    parents: [...frame.parents].sort(),
    seq: frame.seq,
    t: frame.t,
    kind: frame.kind,
    payload: frame.payload,
  });
  return bytesToHex(sha256(new TextEncoder().encode(canonical)));
}
```

### 4.7 GDOP/PDOP reference implementation (target)

```ts
// src/lib/telemetry/lunarNavLink.ts (target)
export type Vec3 = [number, number, number];

export interface RelaySite {
  id: string;
  positionKm: Vec3;
}

export interface DopResult {
  gdop: number;
  pdop: number;
  hdop: number;
  vdop: number;
  tdop: number;
  visible: number;
}

const dot3 = (a: Vec3, b: Vec3): number => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const norm3 = (v: Vec3): number => Math.hypot(v[0], v[1], v[2]);

function invert(A: number[][]): number[][] | null {
  const n = A.length;
  const M = A.map((row, i) => [...row, ...Array.from({ length: n }, (_, j) => (i === j ? 1 : 0))]);
  for (let col = 0; col < n; col++) {
    let pivot = col;
    for (let row = col + 1; row < n; row++) if (Math.abs(M[row][col]) > Math.abs(M[pivot][col])) pivot = row;
    if (Math.abs(M[pivot][col]) < 1e-14) return null;
    [M[col], M[pivot]] = [M[pivot], M[col]];
    const p = M[col][col];
    for (let j = 0; j < 2 * n; j++) M[col][j] /= p;
    for (let row = 0; row < n; row++) {
      if (row === col) continue;
      const factor = M[row][col];
      if (factor === 0) continue;
      for (let j = 0; j < 2 * n; j++) M[row][j] -= factor * M[col][j];
    }
  }
  return M.map((row) => row.slice(n));
}

/** GDOP/PDOP from visible relay line-of-sight geometry at a lunar site. */
export function relayDop(userKm: Vec3, relays: RelaySite[], elevationMaskDeg = 0): DopResult {
  const radial: Vec3 = (() => {
    const n = Math.max(norm3(userKm), 1e-9);
    return [userKm[0] / n, userKm[1] / n, userKm[2] / n];
  })();
  const maskSin = Math.sin((elevationMaskDeg * Math.PI) / 180);
  const rows: number[][] = [];
  for (const relay of relays) {
    const d: Vec3 = [relay.positionKm[0] - userKm[0], relay.positionKm[1] - userKm[1], relay.positionKm[2] - userKm[2]];
    const range = norm3(d);
    if (range < 1e-9) continue;
    const los: Vec3 = [d[0] / range, d[1] / range, d[2] / range];
    if (dot3(los, radial) < maskSin) continue; // below the local horizon
    rows.push([los[0], los[1], los[2], 1]);
  }
  const empty: DopResult = { gdop: Infinity, pdop: Infinity, hdop: Infinity, vdop: Infinity, tdop: Infinity, visible: rows.length };
  if (rows.length < 4) return empty;
  const normal = Array.from({ length: 4 }, (_, a) =>
    Array.from({ length: 4 }, (_, b) => rows.reduce((sum, row) => sum + row[a] * row[b], 0)),
  );
  const covariance = invert(normal);
  if (!covariance) return empty; // coplanar or degenerate geometry
  const trace = (block: number[]): number => block.reduce((sum, index) => sum + Math.max(0, covariance[index][index]), 0);
  return {
    gdop: Math.sqrt(trace([0, 1, 2, 3])),
    pdop: Math.sqrt(trace([0, 1, 2])),
    hdop: Math.sqrt(trace([0, 1])),
    vdop: Math.sqrt(trace([2])),
    tdop: Math.sqrt(trace([3])),
    visible: rows.length,
  };
}
```

### 4.8 Ka-band link budget reference implementation (target)

```ts
// src/lib/telemetry/lunarNavLink.ts (target)
export interface LinkBudgetConfig {
  transmitPowerDbW: number;
  transmitGainDb: number;
  receiveGainDb: number;
  frequencyGHz: number;
  rangeKm: number;
  systemLossDb: number;
  noiseFigureDb: number;
  bandwidthHz: number;
  dataRateBps: number;
  requiredEbN0Db: number;
  ldpcCodingGainDb: number;
  implementationMarginDb: number;
}

export interface LinkBudgetResult {
  fsplDb: number;
  receivedPowerDbW: number;
  noisePowerDbW: number;
  ebN0Db: number;
  requiredEbN0Db: number;
  linkMarginDb: number;
  maxDataRateKbps: number;
  closes: boolean;
}

export function friisPathLossDb(frequencyGHz: number, rangeKm: number): number {
  return 92.45 + 20 * Math.log10(Math.max(rangeKm, 1e-6)) + 20 * Math.log10(Math.max(frequencyGHz, 1e-9));
}

export function linkBudget(config: LinkBudgetConfig): LinkBudgetResult {
  const fsplDb = friisPathLossDb(config.frequencyGHz, config.rangeKm);
  const receivedPowerDbW =
    config.transmitPowerDbW + config.transmitGainDb + config.receiveGainDb - fsplDb - config.systemLossDb;
  // kTB at 290 K: -204 dBW/Hz.
  const noisePowerDbW = -204 + 10 * Math.log10(Math.max(config.bandwidthHz, 1e-9)) + config.noiseFigureDb;
  const ebN0Db = receivedPowerDbW - noisePowerDbW - 10 * Math.log10(Math.max(config.dataRateBps, 1e-9));
  const requiredEbN0Db = config.requiredEbN0Db - config.ldpcCodingGainDb + config.implementationMarginDb;
  const linkMarginDb = ebN0Db - requiredEbN0Db;
  const maxDataRateBps = 10 ** ((receivedPowerDbW - noisePowerDbW - requiredEbN0Db) / 10);
  return {
    fsplDb,
    receivedPowerDbW,
    noisePowerDbW,
    ebN0Db,
    requiredEbN0Db,
    linkMarginDb,
    maxDataRateKbps: maxDataRateBps / 1000,
    closes: linkMarginDb >= 0,
  };
}
```

### 4.9 Packing the DOP/link report into an ephemeris

```ts
// src/lib/telemetry/lunarNavLink.ts (target)
import { encodeEphemeris } from './ephemerisCodec';

export function packNavLinkFrames(frames: { gdop: number; pdop: number; ebN0Db: number; maxKbps: number }[]): Uint8Array {
  const samples = frames.map((frame) => [frame.gdop, frame.pdop, frame.ebN0Db, frame.maxKbps]);
  return encodeEphemeris(samples, { scales: [1e-3, 1e-3, 1e-2, 1e-2], blockSize: 32 });
}
```

The receiver scrubs one frame with `decodeEphemerisAt(buffer, index)`; the block
table makes that O(32) rather than O(total frames).

## 5. Failure Modes, Numerical Bounds & Test Invariants

| Failure mode | Mechanism | Guard / bound | Test invariant |
| --- | --- | --- | --- |
| Residual overflow | Quantised second difference exceeds 32 bits | `Number.isSafeInteger` + `2^32-1` check | Throws `ephemeris: residual overflow` |
| Corrupt header | Truncated buffer, bad magic/version | Explicit magic/version/channel/block checks | Malformed inputs throw, never return partial data |
| Random access reads wrong block | Offset table off by one | `block = floor((index-2)/blockSize)` | `decodeEphemerisAt` equals `decodeEphemeris()[index]` for all indices |
| Lossy round-trip beyond quantisation | Scaling or predictor mismatch | Per-channel scale in header | `abs(decoded - original) <= scale/2 + 1e-12` |
| Poor compression | Bad `l` choice | Exhaustive `l` search | Compression `> 0.8` on 6-channel fixture, `> 0.75` single channel |
| Go/TS codec divergence | Endianness or varint mismatch | Shared golden fixture | Byte-for-byte equality with `ephemeris_golden.json` |
| CSR row unsorted | Edge insertion order | Per-row sort by target | `offsets == [0,1,2,5,6]`, `targets == [2,2,0,1,3,2]` on the fixture |
| BFS wrong source | Multi-source handling | Distance-0 seeds, queue dedupe | `distance == [0,1,2,3,1]` |
| Bitvector rank/select off by one | Block boundaries | Rank block prefix + masked popcount | `select1(k)` is the k-th set bit for every k |
| Degenerate DOP | Coplanar relays, `H^T H` singular | `invert` returns null | `gdop === Infinity`, never `NaN` |
| Weak relay geometry | Few visible relays | `visible < 4` guard | `gdop === Infinity` |
| Link budget sign error | dB arithmetic | Positive margin means closure | FSPL(1000 km, 20 GHz) matches `92.45 + 60 + 20 log10(20)` within `1e-9` |
| Packet drift | Scale mismatch | Fixed scale vector | Decoded GDOP within `5e-4` |
| RNG bias | Bad rotate or truncation | XSL-RR reference | 10 buckets of 10 000 draws within `±120`; Gaussian mean `< 0.03`, variance `~1 ± 0.04` |
| Merkle tamper | Payload edited after hashing | Recompute every hash in `verify` | `report.ok === false` on tamper; replay export `< 2048` bytes |
| Replay not deterministic | Hidden time/randomness | Logical `seq`/`t`, seed in package | Restored recorder reproduces the same tip |
