import { describe, expect, it } from 'vitest';
import { LinkChannel, SpaceLink, deriveLinkKeys, decodeHeader, encodeHeader } from '../link';

const MASTER = new Uint8Array(32).fill(0x42);

describe('authenticated space link', () => {
  it('seals and opens sequenced uplink and downlink frames', () => {
    const link = new SpaceLink(MASTER);
    const uplink = link.sendCommand('BURN PROGRADE 250 m/s');
    const downlink = link.sendTelemetry({ altitudeKm: 412.5, battery: 0.87 });
    expect(uplink.verified).toBe(true);
    expect(downlink.verified).toBe(true);
    expect(uplink.sequence).toBe(0);
    expect(downlink.sequence).toBe(0);
    expect(uplink.frameBytes).toBeGreaterThan(uplink.payloadBytes);
  });

  it('increments sequence numbers per direction', () => {
    const link = new SpaceLink(MASTER);
    expect(link.sendCommand('A').sequence).toBe(0);
    expect(link.sendCommand('B').sequence).toBe(1);
    expect(link.sendTelemetry({ x: 1 }).sequence).toBe(0);
  });

  it('rejects replayed uplink frames', () => {
    const link = new SpaceLink(MASTER);
    link.sendCommand('DEPLOY PAYLOAD');
    expect(link.replayLastCommand()).toEqual({ accepted: false, reason: 'replay' });
  });

  it('falls back to the last downlink for the replay test', () => {
    const link = new SpaceLink(MASTER);
    link.sendTelemetry({ altitudeKm: 412.5 });
    expect(link.replayLastCommand()).toEqual({ accepted: false, reason: 'replay' });
  });

  it('rejects tampered frames at the BLAKE3 MAC layer', () => {
    const keys = deriveLinkKeys(MASTER, 'uplink');
    const tx = new LinkChannel(keys, 'uplink');
    const rx = new LinkChannel(keys, 'uplink');
    const { frame } = tx.seal(new TextEncoder().encode('hello'));
    expect(rx.open(frame).ok).toBe(true);
    const tampered = frame.slice();
    tampered[40] ^= 0xff;
    expect(rx.open(tampered)).toEqual({ ok: false, reason: 'bad-mac' });
  });

  it('rejects frames from the wrong direction, malformed frames and short frames', () => {
    const downKeys = deriveLinkKeys(MASTER, 'downlink');
    const downTx = new LinkChannel(downKeys, 'downlink');
    const upRx = new LinkChannel(deriveLinkKeys(MASTER, 'uplink'), 'uplink');
    const { frame } = downTx.seal(new TextEncoder().encode('telemetry'));
    expect(upRx.open(frame)).toEqual({ ok: false, reason: 'wrong-direction' });
    expect(upRx.open(new Uint8Array(4))).toEqual({ ok: false, reason: 'malformed' });
    const upFrame = new LinkChannel(deriveLinkKeys(MASTER, 'uplink'), 'uplink').seal(new TextEncoder().encode('cmd')).frame;
    expect(upRx.open(upFrame.subarray(0, upFrame.length - 5))).toEqual({ ok: false, reason: 'malformed' });
  });

  it('accepts out-of-order frames inside the replay window and rejects stale ones', () => {
    const keys = deriveLinkKeys(MASTER, 'uplink');
    const tx = new LinkChannel(keys, 'uplink');
    const rx = new LinkChannel(keys, 'uplink');
    const frames = Array.from({ length: 70 }, (_, i) => tx.seal(new TextEncoder().encode(`cmd-${i}`)).frame);
    expect(rx.open(frames[69]).ok).toBe(true);
    expect(rx.open(frames[68]).ok).toBe(true);
    expect(rx.open(frames[10]).ok).toBe(true);
    expect(rx.open(frames[10])).toEqual({ ok: false, reason: 'replay' });
    expect(rx.open(frames[0])).toEqual({ ok: false, reason: 'replay' });
  });

  it('round-trips the fixed 32-byte header layout', () => {
    const header = { direction: 'downlink' as const, sequence: 123456789, timestampMs: 1_700_000_000_000, payloadLength: 300, keyId: 7 };
    const decoded = decodeHeader(encodeHeader(header));
    expect(decoded).toEqual(header);
  });
});
