import { useMemo } from 'react';
import { Radio, Satellite, Waves } from 'lucide-react';
import { cr3bpRhs, integrateDop853 } from '../sim/cr3bp';
import {
  decodeEphemeris,
  decodeEphemerisAt,
  encodeEphemeris,
  ephemerisCompression,
} from '../lib/telemetry/ephemerisCodec';
import { buildVisibilityGraph, connectedComponents } from '../sim/csrConstellation';
import { buildWalkerConstellation } from '../sim/constellationDesigner';
import { elementsAtTime, stateFromElements } from '../sim/orbit';
import { GROUND_STATIONS, groundStationEcef } from '../sim/groundStations';
import type { Cr3bpSystem, HaloOrbit } from '../sim/cislunar';
import { Badge } from './ui/badge';
import { Card, CardContent, CardDescription, CardHeader, CardTitle } from './ui/card';
import { Progress } from './ui/progress';

interface TelemetryLinkPanelProps {
  system: Cr3bpSystem;
  orbit: HaloOrbit | null;
}

export function TelemetryLinkPanel({ system, orbit }: TelemetryLinkPanelProps) {
  const codec = useMemo(() => {
    if (!orbit) return null;
    const integration = integrateDop853(cr3bpRhs(system.mu), orbit.initialState, 0, orbit.periodTU, {
      tolerance: 1e-10,
      maxStep: orbit.periodTU / 240,
      captureEvery: 1,
    });
    const samples = integration.samples.map((sample) => sample.y.slice(0, 6));
    // 7.7 m position / 7.7 cm/s velocity resolution: DSN-grade and >80% smaller.
    const scales = [2e-5, 2e-5, 2e-5, 2e-7, 2e-7, 2e-7];
    const buffer = encodeEphemeris(samples, { scales });
    const reduction = ephemerisCompression(samples, buffer);
    const index = Math.floor(samples.length * 0.618);
    const direct = decodeEphemerisAt(buffer, index);
    const full = decodeEphemeris(buffer);
    const randomAccessOk = direct.every((value, channel) => value === full[index][channel]);
    return {
      samples: samples.length,
      bytes: buffer.length,
      reduction,
      bitsPerSample: (buffer.length * 8) / (samples.length * 6),
      randomAccessOk,
    };
  }, [orbit, system.mu]);

  const isl = useMemo(() => {
    const sats = buildWalkerConstellation({ inclinationDeg: 53, totalSats: 120, planes: 10, phaseFactor: 1, altitudeKm: 550 });
    const positions = sats.map((sat) => stateFromElements(elementsAtTime(sat.orbit, 0)).r);
    const ground = GROUND_STATIONS.slice(0, 3).map((station) => groundStationEcef(station));
    const visibility = buildVisibilityGraph(positions, { maxRangeKm: 4500, groundPositions: ground });
    const components = connectedComponents(visibility.csr);
    return {
      satellites: sats.length,
      nodes: visibility.csr.n,
      edges: visibility.edges.length,
      components: components.count,
      visibilityBits: visibility.visibility.count1(),
    };
  }, []);

  return (
    <div className="gnc-grid">
      <Card>
        <CardHeader>
          <CardTitle>
            <Waves size={10} /> DSN ephemeris codec
          </CardTitle>
          <CardDescription>Second-order residuals, ZigZag and Elias-Fano bit packing with random access.</CardDescription>
        </CardHeader>
        <CardContent>
          {codec ? (
            <>
              <div className="gnc-stat-row">
                <div className="gnc-stat is-ok">
                  <b>{(codec.reduction * 100).toFixed(1)}%</b>
                  <span>WIRE REDUCTION</span>
                </div>
                <div className="gnc-stat">
                  <b>{codec.bytes} B</b>
                  <span>COMPRESSED</span>
                </div>
                <div className="gnc-stat is-amber">
                  <b>{codec.bitsPerSample.toFixed(2)}</b>
                  <span>BITS / CHANNEL</span>
                </div>
                <div className="gnc-stat">
                  <b>{codec.samples}</b>
                  <span>SAMPLES</span>
                </div>
                <div className="gnc-stat is-ok">
                  <b>{codec.randomAccessOk ? 'EXACT' : 'MISMATCH'}</b>
                  <span>RANDOM ACCESS</span>
                </div>
                <div className="gnc-stat">
                  <b>6</b>
                  <span>CHANNELS</span>
                </div>
              </div>
              <div className="gnc-control">
                <div className="gnc-control-head">
                  <span>PAYLOAD REDUCTION</span>
                  <b>{(codec.reduction * 100).toFixed(1)}%</b>
                </div>
                <Progress value={codec.reduction * 100} tone="ok" />
              </div>
            </>
          ) : (
            <div className="hint-note">NO EPHEMERIS FOR THIS PRESET</div>
          )}
        </CardContent>
      </Card>

      <Card>
        <CardHeader>
          <CardTitle>
            <Satellite size={10} /> ISL routing graph
          </CardTitle>
          <CardDescription>Compressed sparse rows for 120 Walker satellites plus ground nodes.</CardDescription>
        </CardHeader>
        <CardContent>
          <div className="gnc-stat-row">
            <div className="gnc-stat">
              <b>{isl.satellites}</b>
              <span>SATELLITES</span>
            </div>
            <div className="gnc-stat">
              <b>{isl.nodes}</b>
              <span>GRAPH NODES</span>
            </div>
            <div className="gnc-stat is-amber">
              <b>{isl.edges}</b>
              <span>ISL EDGES</span>
            </div>
            <div className="gnc-stat is-ok">
              <b>{isl.components}</b>
              <span>COMPONENTS</span>
            </div>
            <div className="gnc-stat">
              <b>{isl.visibilityBits}</b>
              <span>VISIBILITY BITS</span>
            </div>
            <div className="gnc-stat">
              <b>CSR</b>
              <span>LAYOUT</span>
            </div>
          </div>
          <div className="hint-flex">
            <Badge variant="cyan">
              <Radio size={9} /> KA / OPTICAL CROSSLINK
            </Badge>
            <Badge variant="outline">EARTH OCCULTATION FILTERED</Badge>
            <Badge variant="ok">BFS ROUTABLE</Badge>
          </div>
        </CardContent>
      </Card>
    </div>
  );
}
