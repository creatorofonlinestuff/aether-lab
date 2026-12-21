/**
 * Compressed sparse constellation graphs and succinct visibility bitvectors.
 *
 * Inter-satellite link (ISL) and ground-station visibility matrices are built
 * as CSR typed arrays, so BFS routing and blackout detection stay
 * sub-millisecond for 100+ satellites. A rank/select bitvector stores the raw
 * visibility bits with O(1) rank queries.
 */

import type { Vec3 } from './vec';

export interface CsrEdge {
  a: number;
  b: number;
  weight?: number;
}

export interface CsrGraph {
  n: number;
  offsets: Int32Array;
  targets: Int32Array;
  weights: Float64Array;
}

/** Build a CSR adjacency from an edge list (symmetric by default). */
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
  for (let i = 0; i < n; i++) {
    const start = offsets[i];
    const end = offsets[i + 1];
    const order = Array.from({ length: end - start }, (_, k) => start + k).sort((a, b) => targets[a] - targets[b]);
    const rowTargets = order.map((index) => targets[index]);
    const rowWeights = order.map((index) => weights[index]);
    for (let k = start; k < end; k++) {
      targets[k] = rowTargets[k - start];
      weights[k] = rowWeights[k - start];
    }
  }
  return { n, offsets, targets, weights };
}

export function degree(csr: CsrGraph, node: number): number {
  return csr.offsets[node + 1] - csr.offsets[node];
}

export interface BfsResult {
  distance: Int32Array;
  parent: Int32Array;
  visited: number;
}

/** Breadth-first traversal from one source (or several, with distance 0). */
export function bfs(csr: CsrGraph, sources: number | number[]): BfsResult {
  const queue = new Int32Array(csr.n);
  const distance = new Int32Array(csr.n).fill(-1);
  const parent = new Int32Array(csr.n).fill(-1);
  let head = 0;
  let tail = 0;
  for (const source of Array.isArray(sources) ? sources : [sources]) {
    if (source < 0 || source >= csr.n) throw new Error('csr: source out of range');
    if (distance[source] === -1) {
      distance[source] = 0;
      queue[tail++] = source;
    }
  }
  while (head < tail) {
    const node = queue[head++];
    for (let slot = csr.offsets[node]; slot < csr.offsets[node + 1]; slot++) {
      const next = csr.targets[slot];
      if (distance[next] !== -1) continue;
      distance[next] = distance[node] + 1;
      parent[next] = node;
      queue[tail++] = next;
    }
  }
  let visited = 0;
  for (let i = 0; i < csr.n; i++) if (distance[i] !== -1) visited++;
  return { distance, parent, visited };
}

/** Shortest path between two nodes, or null when disconnected. */
export function shortestPath(csr: CsrGraph, from: number, to: number): number[] | null {
  const { distance, parent } = bfs(csr, from);
  if (distance[to] === -1) return null;
  const path: number[] = [];
  let node = to;
  while (node !== -1) {
    path.push(node);
    if (node === from) break;
    node = parent[node];
  }
  return path.reverse();
}

export function connectedComponents(csr: CsrGraph): { labels: Int32Array; count: number; sizes: number[] } {
  const labels = new Int32Array(csr.n).fill(-1);
  let count = 0;
  const sizes: number[] = [];
  for (let node = 0; node < csr.n; node++) {
    if (labels[node] !== -1) continue;
    const { distance } = bfs(csr, node);
    let size = 0;
    for (let i = 0; i < csr.n; i++) {
      if (distance[i] !== -1 && labels[i] === -1) {
        labels[i] = count;
        size++;
      }
    }
    sizes.push(size);
    count++;
  }
  return { labels, count, sizes };
}

// ------------------------------ bitvector ----------------------------------

const popcount32 = (value: number): number => {
  let v = value - ((value >>> 1) & 0x55555555);
  v = (v & 0x33333333) + ((v >>> 2) & 0x33333333);
  return (((v + (v >>> 4)) & 0x0f0f0f0f) * 0x01010101) >>> 24;
};

export class SuccinctBitvector {
  readonly length: number;
  private words: Uint32Array;
  private rankBlocks: Int32Array;
  private selectBlocks: Int32Array;
  private total: number;
  private static readonly WORDS_PER_RANK = 8;
  private static readonly ONES_PER_SELECT = 256;

  constructor(bits: Uint8Array | boolean[]) {
    this.length = bits.length;
    const wordCount = Math.ceil(this.length / 32);
    this.words = new Uint32Array(wordCount);
    let ones = 0;
    for (let i = 0; i < this.length; i++) {
      if (bits[i]) {
        this.words[i >> 5] |= 1 << (i & 31);
        ones++;
      }
    }
    this.total = ones;
    const rankBlockCount = Math.ceil(wordCount / SuccinctBitvector.WORDS_PER_RANK) + 1;
    this.rankBlocks = new Int32Array(rankBlockCount);
    let running = 0;
    for (let block = 0; block < rankBlockCount; block++) {
      this.rankBlocks[block] = running;
      for (let w = block * SuccinctBitvector.WORDS_PER_RANK; w < Math.min(wordCount, (block + 1) * SuccinctBitvector.WORDS_PER_RANK); w++) {
        running += popcount32(this.words[w]);
      }
    }
    const selectBlockCount = Math.ceil(ones / SuccinctBitvector.ONES_PER_SELECT) + 1;
    this.selectBlocks = new Int32Array(selectBlockCount).fill(-1);
    let seen = 0;
    let block = 0;
    this.selectBlocks[0] = 0;
    for (let word = 0; word < wordCount; word++) {
      const count = popcount32(this.words[word]);
      while (seen + count >= (block + 1) * SuccinctBitvector.ONES_PER_SELECT && block + 1 < selectBlockCount) {
        block++;
        this.selectBlocks[block] = word;
      }
      seen += count;
    }
  }

  get(index: number): 0 | 1 {
    if (index < 0 || index >= this.length) return 0;
    return ((this.words[index >> 5] >>> (index & 31)) & 1) as 0 | 1;
  }

  /** Number of ones in [0, index). */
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

  /** Zero-based index of the k-th one. */
  select1(k: number): number {
    if (k < 0 || k >= this.total) throw new Error('bitvector: select out of range');
    const block = Math.floor(k / SuccinctBitvector.ONES_PER_SELECT);
    const word0 = this.selectBlocks[block];
    // The 256th one may live inside word0, so the number of ones before the
    // search start must come from rank, not from the block ordinal.
    let seen = this.rank1(word0 * 32);
    let word = word0;
    while (word < this.words.length) {
      const count = popcount32(this.words[word]);
      if (seen + count > k) {
        let value = this.words[word];
        let remaining = k - seen;
        while (remaining > 0) {
          value &= value - 1;
          remaining--;
        }
        return word * 32 + (31 - Math.clz32(value & -value));
      }
      seen += count;
      word++;
    }
    throw new Error('bitvector: inconsistent select index');
  }

  count1(): number {
    return this.total;
  }
}

// --------------------------- visibility graphs -----------------------------

/** True when segment a-b does not pass through the sphere at the origin. */
export function segmentClearsSphere(a: Vec3, b: Vec3, radius: number): boolean {
  const d: Vec3 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
  const len2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
  if (len2 < 1e-12) return Math.hypot(...a) > radius;
  const t = Math.max(0, Math.min(1, -(a[0] * d[0] + a[1] * d[1] + a[2] * d[2]) / len2));
  const closest: Vec3 = [a[0] + d[0] * t, a[1] + d[1] * t, a[2] + d[2] * t];
  return Math.hypot(...closest) > radius;
}

export interface VisibilityGraphOptions {
  maxRangeKm: number;
  occluderRadiusKm?: number;
  groundPositions?: Vec3[];
}

export interface VisibilityGraph {
  csr: CsrGraph;
  edges: CsrEdge[];
  visibility: SuccinctBitvector;
  satelliteCount: number;
  groundCount: number;
}

/**
 * Build the ISL + ground-link graph and its succinct visibility bitvector.
 * Node order is satellites first, then ground stations.
 */
export function buildVisibilityGraph(positions: Vec3[], options: VisibilityGraphOptions): VisibilityGraph {
  const ground = options.groundPositions ?? [];
  const occluder = options.occluderRadiusKm ?? 6378.137;
  const nodes = [...positions, ...ground];
  const satelliteCount = positions.length;
  const groundCount = ground.length;
  const edges: CsrEdge[] = [];
  const bits = new Uint8Array(nodes.length * nodes.length);
  for (let i = 0; i < nodes.length; i++) {
    for (let j = i + 1; j < nodes.length; j++) {
      const distance = Math.hypot(
        nodes[i][0] - nodes[j][0],
        nodes[i][1] - nodes[j][1],
        nodes[i][2] - nodes[j][2],
      );
      const clear = segmentClearsSphere(nodes[i], nodes[j], occluder);
      if (distance <= options.maxRangeKm && clear) {
        edges.push({ a: i, b: j, weight: distance });
        bits[i * nodes.length + j] = 1;
        bits[j * nodes.length + i] = 1;
      }
    }
  }
  return {
    csr: buildCsrGraph(nodes.length, edges),
    edges,
    visibility: new SuccinctBitvector(bits),
    satelliteCount,
    groundCount,
  };
}

export interface BlackoutWindow {
  start: number;
  end: number;
  steps: number;
}

/**
 * Intervals during which no satellite can reach any ground station.
 * `graphs[k]` is the visibility graph at step k; ground nodes are the last
 * `groundCount` nodes of every graph.
 */
export function communicationBlackouts(graphs: CsrGraph[], groundCount: number): BlackoutWindow[] {
  const windows: BlackoutWindow[] = [];
  let open: BlackoutWindow | null = null;
  graphs.forEach((graph, step) => {
    const groundNodes = Array.from({ length: groundCount }, (_, k) => graph.n - groundCount + k);
    const { distance } = bfs(graph, groundNodes);
    let reachable = 0;
    for (let node = 0; node < graph.n - groundCount; node++) if (distance[node] !== -1) reachable++;
    if (reachable === 0) {
      if (!open) open = { start: step, end: step, steps: 0 };
      open.end = step;
      open.steps++;
    } else if (open) {
      windows.push(open);
      open = null;
    }
  });
  if (open) windows.push(open);
  return windows;
}
