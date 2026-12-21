/**
 * Merkle-DAG mission flight recorder.
 *
 * Every maneuver or telemetry frame is SHA-256 hashed over its canonical
 * payload and parent hashes, forming an append-only DAG with branchable
 * checkpoints. Frames persist in IndexedDB (or any FrameStore), and a whole
 * drill serializes to a < 2 KB seed plus command log for deterministic replay.
 */

import { sha256 } from '@noble/hashes/sha2.js';

export interface FlightFrame {
  hash: string;
  parents: string[];
  seq: number;
  t: number;
  kind: string;
  payload: unknown;
}

export interface FrameStore {
  put(frame: FlightFrame): Promise<void>;
  get(hash: string): Promise<FlightFrame | undefined>;
  all(): Promise<FlightFrame[]>;
  clear(): Promise<void>;
}

export function bytesToHex(bytes: Uint8Array): string {
  return Array.from(bytes)
    .map((byte) => byte.toString(16).padStart(2, '0'))
    .join('');
}

/** Stable JSON: object keys sorted, undefined members dropped. */
export function canonicalJson(value: unknown): string {
  if (value === null || typeof value !== 'object') return JSON.stringify(value) ?? 'null';
  if (Array.isArray(value)) return `[${value.map((entry) => canonicalJson(entry)).join(',')}]`;
  const record = value as Record<string, unknown>;
  const keys = Object.keys(record)
    .filter((key) => record[key] !== undefined)
    .sort();
  return `{${keys.map((key) => `${JSON.stringify(key)}:${canonicalJson(record[key])}`).join(',')}}`;
}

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

export class MemoryFrameStore implements FrameStore {
  readonly frames = new Map<string, FlightFrame>();

  async put(frame: FlightFrame): Promise<void> {
    this.frames.set(frame.hash, structuredClone(frame));
  }

  async get(hash: string): Promise<FlightFrame | undefined> {
    const frame = this.frames.get(hash);
    return frame ? structuredClone(frame) : undefined;
  }

  async all(): Promise<FlightFrame[]> {
    return [...this.frames.values()].map((frame) => structuredClone(frame));
  }

  async clear(): Promise<void> {
    this.frames.clear();
  }
}

/** Durable IndexedDB store used by the browser console. */
export class IndexedDbFrameStore implements FrameStore {
  private db: Promise<IDBDatabase> | null = null;
  private readonly databaseName: string;
  private readonly storeName: string;

  constructor(databaseName = 'aether-flight-recorder', storeName = 'frames') {
    if (typeof indexedDB === 'undefined') throw new Error('IndexedDB is not available in this environment');
    this.databaseName = databaseName;
    this.storeName = storeName;
  }

  private open(): Promise<IDBDatabase> {
    if (this.db) return this.db;
    this.db = new Promise((resolve, reject) => {
      const request = indexedDB.open(this.databaseName, 1);
      request.onupgradeneeded = () => {
        const db = request.result;
        if (!db.objectStoreNames.contains(this.storeName)) db.createObjectStore(this.storeName, { keyPath: 'hash' });
      };
      request.onsuccess = () => resolve(request.result);
      request.onerror = () => reject(request.error ?? new Error('IndexedDB open failed'));
    });
    return this.db;
  }

  private async transaction<T>(mode: IDBTransactionMode, operation: (store: IDBObjectStore) => IDBRequest<T>): Promise<T> {
    const db = await this.open();
    return new Promise<T>((resolve, reject) => {
      const tx = db.transaction(this.storeName, mode);
      const request = operation(tx.objectStore(this.storeName));
      request.onsuccess = () => resolve(request.result);
      request.onerror = () => reject(request.error ?? new Error('IndexedDB request failed'));
    });
  }

  async put(frame: FlightFrame): Promise<void> {
    await this.transaction('readwrite', (store) => store.put(frame));
  }

  async get(hash: string): Promise<FlightFrame | undefined> {
    return this.transaction('readonly', (store) => store.get(hash)) as Promise<FlightFrame | undefined>;
  }

  async all(): Promise<FlightFrame[]> {
    return this.transaction('readonly', (store) => store.getAll()) as Promise<FlightFrame[]>;
  }

  async clear(): Promise<void> {
    await this.transaction('readwrite', (store) => store.clear());
  }
}

export interface VerificationReport {
  ok: boolean;
  frames: number;
  roots: string[];
  tips: string[];
  errors: string[];
}

export interface ReplayCommand {
  seq: number;
  t: number;
  kind: string;
  payload: unknown;
}

export interface ReplayData {
  seed: string;
  commands: ReplayCommand[];
  tip: string;
}

/** Append-only Merkle DAG recorder with deterministic logical time. */
export class MerkleFlightRecorder {
  private leaves: string[];
  private branch: string[];
  private seq: number;
  private time: number;
  readonly seed: string;
  private readonly store: FrameStore;

  private constructor(store: FrameStore, seed: string, tips: string[], seq: number, time: number) {
    this.store = store;
    this.seed = seed;
    this.leaves = [...tips];
    this.branch = [...tips];
    this.seq = seq;
    this.time = time;
  }

  /** Open (or initialize) a recorder backed by the store. */
  static async open(store: FrameStore, seed: string): Promise<MerkleFlightRecorder> {
    const existing = await store.all();
    if (existing.length === 0) {
      const genesis: FlightFrame = {
        hash: '',
        parents: [],
        seq: 0,
        t: 0,
        kind: 'genesis',
        payload: { seed },
      };
      genesis.hash = frameHash(genesis);
      await store.put(genesis);
      return new MerkleFlightRecorder(store, seed, [genesis.hash], 1, 1);
    }
    const referenced = new Set(existing.flatMap((frame) => frame.parents));
    const tips = existing.filter((frame) => !referenced.has(frame.hash)).map((frame) => frame.hash);
    const maxSeq = Math.max(...existing.map((frame) => frame.seq));
    const maxTime = Math.max(...existing.map((frame) => frame.t));
    return new MerkleFlightRecorder(store, seed, tips, maxSeq + 1, maxTime + 1);
  }

  get tip(): string {
    return this.branch[this.branch.length - 1];
  }

  /** Append a frame; parents default to the current working branch. */
  async append(kind: string, payload: unknown, parents?: string[]): Promise<FlightFrame> {
    if (kind === 'genesis') throw new Error('recorder: genesis is reserved');
    const parentList = [...(parents ?? this.branch)].sort();
    for (const parent of parentList) {
      if (!(await this.store.get(parent))) throw new Error(`recorder: unknown parent ${parent}`);
    }
    const frame: FlightFrame = {
      hash: '',
      parents: parentList,
      seq: this.seq,
      t: this.time,
      kind,
      payload,
    };
    frame.hash = frameHash(frame);
    await this.store.put(frame);
    this.seq++;
    this.time++;
    this.leaves = [...new Set([...this.leaves.filter((tip) => !parentList.includes(tip)), frame.hash])];
    this.branch = [frame.hash];
    return frame;
  }

  /** Explicit branch point: subsequent appends chain from `hash`. */
  checkpoint(hash = this.tip): string {
    this.branch = [hash];
    return hash;
  }

  async frames(): Promise<FlightFrame[]> {
    return (await this.store.all()).sort((a, b) => a.seq - b.seq);
  }

  /** Recompute every hash and validate DAG linkage and acyclicity. */
  async verify(): Promise<VerificationReport> {
    const frames = await this.store.all();
    const byHash = new Map(frames.map((frame) => [frame.hash, frame]));
    const errors: string[] = [];
    for (const frame of frames) {
      const recomputed = frameHash(frame);
      if (recomputed !== frame.hash) errors.push(`hash mismatch at seq ${frame.seq}`);
      for (const parent of frame.parents) if (!byHash.has(parent)) errors.push(`missing parent ${parent} at seq ${frame.seq}`);
    }
    const roots = frames.filter((frame) => frame.parents.length === 0).map((frame) => frame.hash);
    if (roots.length !== 1) errors.push(`expected exactly one root, found ${roots.length}`);
    // Cycle detection over parent edges.
    const visiting = new Set<string>();
    const visited = new Set<string>();
    const walk = (hash: string): void => {
      if (visited.has(hash)) return;
      if (visiting.has(hash)) {
        errors.push(`cycle at ${hash}`);
        return;
      }
      visiting.add(hash);
      for (const parent of byHash.get(hash)?.parents ?? []) walk(parent);
      visiting.delete(hash);
      visited.add(hash);
    };
    for (const frame of frames) walk(frame.hash);
    const referenced = new Set(frames.flatMap((frame) => frame.parents));
    const tips = frames.filter((frame) => !referenced.has(frame.hash)).map((frame) => frame.hash).sort();
    const expectedTips = [...this.leaves].sort();
    if (tips.join(',') !== expectedTips.join(',')) errors.push('tip set does not match the recorder state');
    return { ok: errors.length === 0, frames: frames.length, roots, tips, errors };
  }

  /** Seed plus ordered command log - enough to replay the whole drill. */
  async replay(): Promise<ReplayData> {
    const frames = await this.frames();
    const commands = frames
      .filter((frame) => frame.kind !== 'genesis')
      .map((frame) => ({ seq: frame.seq, t: frame.t, kind: frame.kind, payload: frame.payload }));
    return { seed: this.seed, commands, tip: this.tip };
  }

  /** UTF-8 JSON bytes of the replay package (kept under 2 KB per drill). */
  async exportReplay(): Promise<Uint8Array> {
    const replay = await this.replay();
    return new TextEncoder().encode(JSON.stringify(replay));
  }

  /** Rebuild a recorder from an exported replay package. */
  static async restore(store: FrameStore, bytes: Uint8Array): Promise<{ recorder: MerkleFlightRecorder; data: ReplayData }> {
    const data = JSON.parse(new TextDecoder().decode(bytes)) as ReplayData;
    if (typeof data.seed !== 'string' || !Array.isArray(data.commands)) throw new Error('recorder: invalid replay package');
    const recorder = await MerkleFlightRecorder.open(store, data.seed);
    for (const command of data.commands) await recorder.append(command.kind, command.payload);
    return { recorder, data };
  }
}
