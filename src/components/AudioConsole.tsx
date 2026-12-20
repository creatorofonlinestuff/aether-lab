import { useEffect, useRef, useState } from 'react';
import type { MissionWorld, Snapshot } from '../sim/world';
import { GROUND_STATIONS, groundStationEcef, stationById } from '../sim/groundStations';
import { ecefToEci, elementsAtTime, stateFromElements } from '../sim/orbit';
import { samplePath } from '../sim/constellations';
import { dopplerTone, radialVelocityKmS, relativisticDoppler } from '../sim/doppler';
import { dot, sub, type Vec3 } from '../sim/vec';
import { Panel } from './Panel';

interface AudioConsoleProps {
  world: MissionWorld;
  snapshot: Snapshot;
}

const EMIT_HZ = 2200e6;

function satStateAt(world: MissionWorld, id: string, t: number): { r: Vec3; v: Vec3 } | null {
  const sat = world.sats.find((s) => s.id === id);
  if (!sat) return null;
  if (sat.path && sat.path.length > 0) {
    const sample = samplePath(sat.path, t);
    return { r: sample.r, v: sample.v };
  }
  const el = elementsAtTime(sat.orbit, t, { j2: true });
  return stateFromElements(el);
}

function playBlip(ctx: AudioContext, freq: number, duration: number, type: OscillatorType = 'triangle'): void {
  const osc = ctx.createOscillator();
  const gain = ctx.createGain();
  osc.type = type;
  osc.frequency.value = freq;
  gain.gain.setValueAtTime(0.0001, ctx.currentTime);
  gain.gain.exponentialRampToValueAtTime(0.06, ctx.currentTime + 0.012);
  gain.gain.exponentialRampToValueAtTime(0.0001, ctx.currentTime + duration);
  osc.connect(gain).connect(ctx.destination);
  osc.start();
  osc.stop(ctx.currentTime + duration + 0.03);
}

export function AudioConsole({ world, snapshot }: AudioConsoleProps) {
  const [enabled, setEnabled] = useState(false);
  const [stationId, setStationId] = useState('istrac');
  const [readout, setReadout] = useState<{
    visible: boolean;
    observedMHz: number;
    shiftKhz: number;
    radialKmS: number;
    tone: number;
  } | null>(null);
  const contextRef = useRef<AudioContext | null>(null);
  const prevVisible = useRef<boolean | null>(null);
  const prevExecuted = useRef<number | null>(null);
  const prevCollisions = useRef<number | null>(null);

  useEffect(() => {
    if (!enabled) return;
    const AudioCtor =
      window.AudioContext ??
      (window as unknown as { webkitAudioContext?: typeof AudioContext }).webkitAudioContext;
    if (!AudioCtor) return;
    const ctx = new AudioCtor();
    contextRef.current = ctx;
    const osc = ctx.createOscillator();
    const gain = ctx.createGain();
    osc.type = 'sine';
    gain.gain.value = 0.0001;
    osc.connect(gain);
    gain.connect(ctx.destination);
    osc.start();
    gain.gain.setTargetAtTime(0.022, ctx.currentTime, 0.4);
    prevVisible.current = null;

    const id = window.setInterval(() => {
      const station = stationById(stationId) ?? GROUND_STATIONS[0];
      const stationPos = ecefToEci(groundStationEcef(station), world.clock);
      const state = satStateAt(world, world.selectedId, world.clock);
      if (!state) return;
      const radial = radialVelocityKmS(stationPos, state.r, state.v);
      const observed = relativisticDoppler(EMIT_HZ, radial);
      const tone = dopplerTone(EMIT_HZ, observed);
      osc.frequency.setTargetAtTime(tone, ctx.currentTime, 0.1);
      const visible = dot(sub(state.r, stationPos), stationPos) > 0;
      if (prevVisible.current !== null && prevVisible.current !== visible) {
        playBlip(ctx, visible ? 880 : 392, visible ? 0.12 : 0.22);
      }
      prevVisible.current = visible;
      setReadout({
        visible,
        observedMHz: observed / 1e6,
        shiftKhz: (observed - EMIT_HZ) / 1000,
        radialKmS: radial,
        tone,
      });
    }, 130);

    return () => {
      window.clearInterval(id);
      osc.stop();
      osc.disconnect();
      gain.disconnect();
      void ctx.close();
      contextRef.current = null;
      prevVisible.current = null;
    };
  }, [enabled, stationId, world]);

  useEffect(() => {
    const executed = snapshot.commands.filter((c) => c.executed).length;
    if (enabled && contextRef.current && prevExecuted.current !== null && executed > prevExecuted.current) {
      playBlip(contextRef.current, 660, 0.18, 'sawtooth');
    }
    prevExecuted.current = executed;
  }, [snapshot.commands, enabled]);

  useEffect(() => {
    if (enabled && contextRef.current && prevCollisions.current !== null && snapshot.collisions > prevCollisions.current) {
      playBlip(contextRef.current, 110, 0.5, 'square');
    }
    prevCollisions.current = snapshot.collisions;
  }, [snapshot.collisions, enabled]);

  return (
    <Panel title="RF Beacon Sonification" meta={enabled ? 'LIVE' : 'MUTED'}>
      <div className="audio-controls">
        <button className={`audio-btn ${enabled ? 'is-on' : ''}`} onClick={() => setEnabled((e) => !e)}>
          {enabled ? 'STOP AUDIO' : 'ENABLE AUDIO'}
        </button>
        <select className="beacon-select" value={stationId} onChange={(e) => setStationId(e.target.value)} aria-label="Ground station">
          {GROUND_STATIONS.filter((s) => s.role === 'station').map((station) => (
            <option key={station.id} value={station.id}>{station.short}</option>
          ))}
        </select>
        <span className="edge-source">S-BAND 2200 MHz</span>
      </div>
      <div className="audio-readout">
        <span>OBS <b>{readout ? `${readout.observedMHz.toFixed(3)} MHz` : '--'}</b></span>
        <span>SHIFT <b>{readout ? `${readout.shiftKhz.toFixed(1)} kHz` : '--'}</b></span>
        <span>v<sub>r</sub> <b>{readout ? `${readout.radialKmS.toFixed(3)} km/s` : '--'}</b></span>
        <span>TONE <b>{readout ? `${readout.tone.toFixed(0)} Hz` : '--'}</b></span>
        <span className={readout?.visible ? 'is-green' : ''}>{readout ? (readout.visible ? 'AOS · LINK LOCK' : 'LOS · BELOW HORIZON') : 'STANDBY'}</span>
      </div>
      <div className="hint-note">f′ = f √((1−β)/(1+β)) · APPROACHING BEACONS RISE IN PITCH · BURN + COLLISION CUES MIX INTO THE CHANNEL</div>
    </Panel>
  );
}
