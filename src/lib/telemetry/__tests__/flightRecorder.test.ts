import { describe, expect, it } from 'vitest';
import {
  IndexedDbFrameStore,
  MemoryFrameStore,
  MerkleFlightRecorder,
  bytesToHex,
  canonicalJson,
} from '../flightRecorder';

const commands = Array.from({ length: 20 }, (_, k) => ({
  kind: k % 3 === 0 ? 'burn' : k % 3 === 1 ? 'attitude' : 'telemetry',
  payload: { seq: k, dvMs: Number((0.4 + k * 0.13).toFixed(3)), axis: [1, 0, 0], note: `cmd-${k}` },
}));

describe('canonical JSON', () => {
  it('sorts keys and drops undefined values', () => {
    expect(canonicalJson({ b: 1, a: { d: [3, 2], c: 'x' }, u: undefined })).toBe('{"a":{"c":"x","d":[3,2]},"b":1}');
    expect(canonicalJson([1, null, 'z'])).toBe('[1,null,"z"]');
  });
});

describe('Merkle flight recorder', () => {
  it('initializes a genesis frame and verifies', async () => {
    const recorder = await MerkleFlightRecorder.open(new MemoryFrameStore(), 'seed-alpha');
    const report = await recorder.verify();
    expect(report.ok).toBe(true);
    expect(report.frames).toBe(1);
    expect(report.roots).toHaveLength(1);
    expect(report.tips).toEqual([recorder.tip]);
  });

  it('appends frames into a verified chain', async () => {
    const recorder = await MerkleFlightRecorder.open(new MemoryFrameStore(), 'seed-beta');
    for (const command of commands) await recorder.append(command.kind, command.payload);
    const report = await recorder.verify();
    expect(report.ok).toBe(true);
    expect(report.frames).toBe(commands.length + 1);
    const replay = await recorder.replay();
    expect(replay.seed).toBe('seed-beta');
    expect(replay.commands).toHaveLength(commands.length);
    expect(replay.commands[7].payload).toEqual(commands[7].payload);
  });

  it('is deterministic: same seed and commands yield the same tip', async () => {
    const first = await MerkleFlightRecorder.open(new MemoryFrameStore(), 'seed-gamma');
    const second = await MerkleFlightRecorder.open(new MemoryFrameStore(), 'seed-gamma');
    for (const command of commands) {
      await first.append(command.kind, command.payload);
      await second.append(command.kind, command.payload);
    }
    expect(first.tip).toBe(second.tip);
    const other = await MerkleFlightRecorder.open(new MemoryFrameStore(), 'seed-delta');
    await other.append(commands[0].kind, commands[0].payload);
    expect(other.tip).not.toBe(first.tip);
  });

  it('supports branching and merging', async () => {
    const recorder = await MerkleFlightRecorder.open(new MemoryFrameStore(), 'seed-branch');
    const genesis = recorder.tip;
    const a = await recorder.append('burn', { dvMs: 1 });
    recorder.checkpoint(genesis);
    const b = await recorder.append('burn', { dvMs: 2 });
    expect(a.hash).not.toBe(b.hash);
    const merged = await recorder.append('merge', { reason: 'reconcile' }, [a.hash, b.hash]);
    expect(merged.parents.sort()).toEqual([a.hash, b.hash].sort());
    const report = await recorder.verify();
    expect(report.ok).toBe(true);
  });

  it('detects tampering', async () => {
    const store = new MemoryFrameStore();
    const recorder = await MerkleFlightRecorder.open(store, 'seed-tamper');
    const frame = await recorder.append('burn', { dvMs: 3.2 });
    const stored = await store.get(frame.hash);
    expect(stored).toBeDefined();
    stored!.payload = { dvMs: 99 };
    await store.put(stored!);
    const report = await recorder.verify();
    expect(report.ok).toBe(false);
    expect(report.errors.some((error) => error.includes('hash mismatch'))).toBe(true);
  });

  it('exports a sub-2KB replay package and restores it exactly', async () => {
    const recorder = await MerkleFlightRecorder.open(new MemoryFrameStore(), 'seed-replay');
    for (const command of commands) await recorder.append(command.kind, command.payload);
    const exported = await recorder.exportReplay();
    expect(exported.byteLength).toBeLessThan(2048);
    const restoredStore = new MemoryFrameStore();
    const { recorder: restored, data } = await MerkleFlightRecorder.restore(restoredStore, exported);
    expect(restored.tip).toBe(recorder.tip);
    expect(data.commands).toHaveLength(commands.length);
    expect((await restored.verify()).ok).toBe(true);
  });

  it('requires IndexedDB in the browser store', () => {
    // The vitest environment is Node, so the browser store must fail loudly
    // instead of silently persisting to memory.
    expect(() => new IndexedDbFrameStore()).toThrow(/IndexedDB/);
  });

  it('rejects reserved and unknown-parent frames', async () => {
    const recorder = await MerkleFlightRecorder.open(new MemoryFrameStore(), 'seed-guard');
    await expect(recorder.append('genesis', {})).rejects.toThrow();
    await expect(recorder.append('burn', {}, ['deadbeef'])).rejects.toThrow();
  });

  it('formats hashes as lowercase hex', () => {
    expect(bytesToHex(new Uint8Array([0, 15, 255]))).toBe('000fff');
  });
});
