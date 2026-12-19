import * as THREE from 'three';
import countriesTopo from 'world-atlas/countries-110m.json';
import { feature } from 'topojson-client';
import { geoEquirectangular, geoPath } from 'd3-geo';
import type { GeometryCollection, Topology } from 'topojson-specification';
import type { FeatureCollection, Geometry } from 'geojson';

const WIDTH = 2048;
const HEIGHT = 1024;

const hash2 = (x: number, y: number): number => {
  const s = Math.sin(x * 127.1 + y * 311.7) * 43758.5453;
  return s - Math.floor(s);
};

const smooth = (t: number) => t * t * (3 - 2 * t);

function vnoise(x: number, y: number): number {
  const ix = Math.floor(x);
  const iy = Math.floor(y);
  const fx = smooth(x - ix);
  const fy = smooth(y - iy);
  const a = hash2(ix, iy);
  const b = hash2(ix + 1, iy);
  const c = hash2(ix, iy + 1);
  const d = hash2(ix + 1, iy + 1);
  return a + (b - a) * fx + (c - a) * fy + (a - b - c + d) * fx * fy;
}

function fbm(x: number, y: number, octaves = 4): number {
  let value = 0;
  let amp = 0.5;
  let freq = 1;
  for (let o = 0; o < octaves; o++) {
    value += amp * vnoise(x * freq, y * freq);
    freq *= 2.03;
    amp *= 0.5;
  }
  return value;
}

const METRO_HUBS: [number, number, number][] = [
  [77.2, 28.6, 1.0], [72.9, 19.1, 0.9], [88.4, 22.6, 0.8], [80.3, 13.1, 0.7],
  [-74.0, 40.7, 1.0], [-118.2, 34.0, 0.9], [-87.6, 41.9, 0.8], [-79.4, 43.7, 0.7],
  [139.7, 35.7, 1.0], [121.5, 31.2, 0.9], [126.9, 37.6, 0.8], [103.8, 1.35, 0.8],
  [-0.13, 51.5, 0.95], [2.35, 48.9, 0.85], [13.4, 52.5, 0.8], [37.6, 55.75, 0.8],
  [31.2, 30.0, 0.85], [3.4, 6.5, 0.8], [28.0, -26.2, 0.7], [-46.6, -23.5, 0.85],
  [-58.4, -34.6, 0.7], [151.2, -33.9, 0.7], [174.8, -36.9, 0.5], [-99.1, 19.4, 0.85],
  [-122.4, 37.8, 0.8], [55.3, 25.3, 0.8], [39.2, 21.5, 0.6], [29.0, 41.0, 0.75],
  [114.1, 22.3, 0.9], [100.5, 13.75, 0.75], [106.8, -6.2, 0.8], [73.0, 33.7, 0.6],
  [36.8, -1.3, 0.55], [-70.7, -33.4, 0.6], [18.4, -33.9, 0.5], [47.5, 8.5, 0.4],
];

function drawGlow(ctx: CanvasRenderingContext2D, x: number, y: number, radius: number, alpha: number): void {
  const gradient = ctx.createRadialGradient(x, y, 0, x, y, radius);
  gradient.addColorStop(0, `rgba(255, 214, 150, ${alpha})`);
  gradient.addColorStop(0.4, `rgba(255, 184, 92, ${alpha * 0.45})`);
  gradient.addColorStop(1, 'rgba(255, 160, 60, 0)');
  ctx.fillStyle = gradient;
  ctx.beginPath();
  ctx.arc(x, y, radius, 0, Math.PI * 2);
  ctx.fill();
}

export interface EarthTextures {
  land: THREE.CanvasTexture;
  cities: THREE.CanvasTexture;
}

let cached: EarthTextures | null = null;

export function createEarthTextures(): EarthTextures {
  if (cached) return cached;

  const topology = countriesTopo as unknown as Topology<{ countries: GeometryCollection }>;
  const countries = feature(topology, topology.objects.countries) as unknown as FeatureCollection<Geometry>;

  const maskCanvas = document.createElement('canvas');
  maskCanvas.width = WIDTH;
  maskCanvas.height = HEIGHT;
  const maskCtx = maskCanvas.getContext('2d', { willReadFrequently: true })!;
  maskCtx.fillStyle = '#000000';
  maskCtx.fillRect(0, 0, WIDTH, HEIGHT);
  const projection = geoEquirectangular()
    .scale(WIDTH / (2 * Math.PI))
    .translate([WIDTH / 2, HEIGHT / 2]);
  const path = geoPath(projection, maskCtx);
  maskCtx.fillStyle = '#ffffff';
  for (const f of countries.features) {
    maskCtx.beginPath();
    path(f);
    maskCtx.fill();
  }

  const maskData = maskCtx.getImageData(0, 0, WIDTH, HEIGHT).data;

  const cityCanvas = document.createElement('canvas');
  cityCanvas.width = WIDTH;
  cityCanvas.height = HEIGHT;
  const cityCtx = cityCanvas.getContext('2d')!;
  cityCtx.fillStyle = '#000000';
  cityCtx.fillRect(0, 0, WIDTH, HEIGHT);
  cityCtx.globalCompositeOperation = 'lighter';

  const isLand = (px: number, py: number): boolean => {
    const x = Math.max(0, Math.min(WIDTH - 1, px));
    const y = Math.max(0, Math.min(HEIGHT - 1, py));
    return maskData[(y * WIDTH + x) * 4] > 128;
  };

  let seed = 987654321;
  const rand = () => {
    seed = (seed * 1664525 + 1013904223) >>> 0;
    return seed / 4294967296;
  };

  for (let y = 0; y < HEIGHT; y += 2) {
    for (let x = 0; x < WIDTH; x += 2) {
      if (!isLand(x, y)) continue;
      const lon = (x / WIDTH) * 360 - 180;
      const lat = 90 - (y / HEIGHT) * 180;
      const cluster = fbm(lon * 0.06 + 10, lat * 0.06 - 4);
      const detail = fbm(lon * 0.35, lat * 0.35, 3);
      const coastal = !isLand(x + 5, y) || !isLand(x - 5, y) || !isLand(x, y + 5) || !isLand(x, y - 5) ? 0.35 : 0;
      const polarPenalty = Math.abs(lat) > 62 ? 0.25 : 0;
      const w = Math.max(0, cluster * 0.6 + detail * 0.35 + coastal - polarPenalty);
      if (rand() < w * w * 0.14) {
        drawGlow(cityCtx, x, y, 1 + rand() * 2.4, 0.25 + rand() * 0.55);
      }
    }
  }

  for (const [lon, lat, weight] of METRO_HUBS) {
    const x = ((lon + 180) / 360) * WIDTH;
    const y = ((90 - lat) / 180) * HEIGHT;
    for (let k = 0; k < 14; k++) {
      const ox = x + (rand() - 0.5) * 26;
      const oy = y + (rand() - 0.5) * 18;
      drawGlow(cityCtx, ox, oy, 1.5 + rand() * 3.5, weight * (0.35 + rand() * 0.5));
    }
  }

  const land = new THREE.CanvasTexture(maskCanvas);
  land.wrapS = THREE.RepeatWrapping;
  land.anisotropy = 4;
  const cities = new THREE.CanvasTexture(cityCanvas);
  cities.wrapS = THREE.RepeatWrapping;
  cities.anisotropy = 4;
  cached = { land, cities };
  return cached;
}
