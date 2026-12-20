import { useRef } from 'react';
import { geoMercator, geoPath } from 'd3-geo';
import { feature } from 'topojson-client';
import worldData from 'world-atlas/countries-110m.json';
import type { GeometryCollection, Topology } from 'topojson-specification';
import type { FeatureCollection, Geometry } from 'geojson';
import type { MissionWorld, Snapshot } from '../sim/world';
import { eciToEcef, elementsAtTime, orbitalPeriod, stateFromElements } from '../sim/orbit';
import { groundStationEcef, GROUND_STATIONS } from '../sim/groundStations';
import { R_EARTH } from '../sim/constants';
import { clamp } from '../sim/vec';
import { useCanvas } from '../ui/useLiveCanvas';

interface GroundTrackMapProps {
  world: MissionWorld;
  snapshot: Snapshot;
  onClose: () => void;
}

const mercatorY = (latDeg: number, height: number): number => {
  const lat = Math.max(-84, Math.min(84, latDeg)) * (Math.PI / 180);
  const scale = height / (2 * Math.PI);
  return height / 2 - scale * Math.log(Math.tan(Math.PI / 4 + lat / 2));
};

const mercatorX = (lonDeg: number, width: number): number => ((lonDeg + 180) / 360) * width;

export function GroundTrackMap({ world, snapshot, onClose }: GroundTrackMapProps) {
  const landCache = useRef<{ key: string; canvas: HTMLCanvasElement } | null>(null);

  const landCanvas = (width: number, height: number): HTMLCanvasElement => {
    const key = `${width}x${height}`;
    if (landCache.current?.key === key) return landCache.current.canvas;
    const canvas = document.createElement('canvas');
    canvas.width = width;
    canvas.height = height;
    const ctx = canvas.getContext('2d')!;
    ctx.fillStyle = 'rgba(8, 10, 14, 0.92)';
    ctx.fillRect(0, 0, width, height);
    const topology = worldData as unknown as Topology<{ countries: GeometryCollection }>;
    const countries = feature(topology, topology.objects.countries) as unknown as FeatureCollection<Geometry>;
    const projection = geoMercator()
      .scale(width / (2 * Math.PI))
      .translate([width / 2, height / 2]);
    const path = geoPath(projection, ctx);
    ctx.fillStyle = 'rgba(150, 140, 125, 0.2)';
    ctx.strokeStyle = 'rgba(150, 140, 125, 0.14)';
    ctx.lineWidth = 0.6;
    for (const f of countries.features) {
      ctx.beginPath();
      path(f);
      ctx.fill();
      ctx.stroke();
    }
    ctx.strokeStyle = 'rgba(111, 168, 160, 0.14)';
    ctx.lineWidth = 0.5;
    for (let lat = -60; lat <= 60; lat += 30) {
      const y = mercatorY(lat, height);
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(width, y);
      ctx.stroke();
    }
    for (let lon = -150; lon <= 150; lon += 30) {
      const x = mercatorX(lon, width);
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, height);
      ctx.stroke();
    }
    landCache.current = { key, canvas };
    return canvas;
  };

  const clockBucket = Math.floor(snapshot.clock / 30);

  const canvasRef = useCanvas(
    (ctx, width, height) => {
      ctx.drawImage(landCanvas(width, height), 0, 0);
      const clock = world.clock;
      const selectedId = world.selectedId;
      for (const sat of world.sats) {
        if (!sat.alive || (sat.path && sat.path.length > 0)) continue;
        const selected = sat.id === selectedId;
        const period = orbitalPeriod(sat.orbit.a);
        const samples = selected ? 48 : 20;
        const points: [number, number][] = [];
        for (let k = 0; k <= samples; k++) {
          const t = clock + (period * k) / samples;
          const el = elementsAtTime(sat.orbit, t);
          const { r } = stateFromElements(el);
          const ecef = eciToEcef(r, t);
          const radius = Math.hypot(ecef[0], ecef[1], ecef[2]);
          const lat = (Math.asin(ecef[2] / radius) * 180) / Math.PI;
          const lon = (Math.atan2(ecef[1], ecef[0]) * 180) / Math.PI;
          points.push([mercatorX(lon, width), mercatorY(lat, height)]);
        }
        ctx.strokeStyle = selected ? sat.color : 'rgba(125, 168, 138, 0.28)';
        ctx.lineWidth = selected ? 1.5 : 0.6;
        ctx.beginPath();
        points.forEach(([x, y], index) => {
          if (index === 0) ctx.moveTo(x, y);
          else {
            const prev = points[index - 1];
            if (Math.abs(x - prev[0]) > width / 2) ctx.moveTo(x, y);
            else ctx.lineTo(x, y);
          }
        });
        ctx.stroke();
        if (selected) {
          const footprint =
            (Math.acos(R_EARTH / (R_EARTH + Math.max(100, snapshot.selected?.altitudeKm ?? 550))) * 180) / Math.PI;
          ctx.strokeStyle = 'rgba(201, 138, 94, 0.22)';
          ctx.lineWidth = clamp((footprint / 90) * height, 2, 42);
          ctx.beginPath();
          points.forEach(([x, y], index) => (index === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y)));
          ctx.stroke();
          const [cx, cy] = points[0];
          ctx.fillStyle = sat.color;
          ctx.beginPath();
          ctx.arc(cx, cy, 2.6, 0, Math.PI * 2);
          ctx.fill();
        }
      }
      for (const station of GROUND_STATIONS) {
        const ecef = groundStationEcef(station);
        const lat = (Math.asin(ecef[2] / Math.hypot(...ecef)) * 180) / Math.PI;
        const lon = (Math.atan2(ecef[1], ecef[0]) * 180) / Math.PI;
        const x = mercatorX(lon, width);
        const y = mercatorY(lat, height);
        ctx.fillStyle = station.role === 'endpoint' ? 'rgba(255, 180, 84, 0.85)' : 'rgba(111, 216, 255, 0.75)';
        ctx.beginPath();
        ctx.arc(x, y, 1.8, 0, Math.PI * 2);
        ctx.fill();
      }
    },
    [clockBucket, snapshot.presetId, snapshot.selected?.id],
  );

  return (
    <div className="groundtrack-overlay">
      <div className="groundtrack-head">
        <span>Ground Track · Mercator</span>
        <button className="chip" onClick={onClose}>HIDE</button>
      </div>
      <canvas ref={canvasRef} className="groundtrack-canvas" />
      <div className="groundtrack-legend">
        <span><span className="legend-dot" style={{ background: '#c98a5e' }} />SELECTED + FOOTPRINT</span>
        <span><span className="legend-dot" style={{ background: '#7da88a' }} />CONSTELLATION</span>
        <span><span className="legend-dot" style={{ background: '#4fd8ff' }} />STATIONS</span>
      </div>
    </div>
  );
}
