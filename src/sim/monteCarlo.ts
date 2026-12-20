import { MU_EARTH } from './constants';
import { elementsAtTime, stateFromElements, stateToElements } from './orbit';
import { gaussianPair } from './ekf';
import { norm, type Vec3 } from './vec';

export interface MonteCarloInput {
  r: Vec3;
  v: Vec3;
  sigmaPosKm: number;
  sigmaVelKmS: number;
  samples: number;
  dt: number;
  seed: number;
}

export interface MonteCarloEllipse {
  center: Vec3;
  semiMajor3SigmaKm: number;
  semiMinor3SigmaKm: number;
  angleDeg: number;
}

export interface MonteCarloResult {
  mean: Vec3;
  stdDevKm: Vec3;
  ellipse: MonteCarloEllipse;
  containedFraction: number;
  samples: Vec3[];
}

export function mulberry32(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a |= 0;
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/** Monte Carlo state dispersion propagated with two-body elements. */
export function runMonteCarlo(input: MonteCarloInput): MonteCarloResult {
  const rand = mulberry32(input.seed);
  const positions: Vec3[] = [];
  for (let k = 0; k < input.samples; k++) {
    const [g1, g2] = gaussianPair(rand);
    const [g3] = gaussianPair(rand);
    const [g4, g5] = gaussianPair(rand);
    const [g6] = gaussianPair(rand);
    const r: Vec3 = [
      input.r[0] + g1 * input.sigmaPosKm,
      input.r[1] + g2 * input.sigmaPosKm,
      input.r[2] + g3 * input.sigmaPosKm,
    ];
    const v: Vec3 = [
      input.v[0] + g4 * input.sigmaVelKmS,
      input.v[1] + g5 * input.sigmaVelKmS,
      input.v[2] + g6 * input.sigmaVelKmS,
    ];
    const elements = stateToElements(r, v, 0);
    const propagated = stateFromElements(elementsAtTime(elements, input.dt));
    positions.push(propagated.r);
  }

  const mean: Vec3 = [0, 0, 0];
  for (const p of positions) {
    mean[0] += p[0] / positions.length;
    mean[1] += p[1] / positions.length;
    mean[2] += p[2] / positions.length;
  }
  const cov = [
    [0, 0, 0],
    [0, 0, 0],
    [0, 0, 0],
  ];
  for (const p of positions) {
    const d = [p[0] - mean[0], p[1] - mean[1], p[2] - mean[2]];
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) cov[i][j] += (d[i] * d[j]) / (positions.length - 1);
  }

  const radialUnit: Vec3 = mean.map((c) => c / norm(mean)) as Vec3;
  const aid: Vec3 = Math.abs(radialUnit[2]) < 0.9 ? [0, 0, 1] : [0, 1, 0];
  const tangentA: Vec3 = [
    radialUnit[1] * aid[2] - radialUnit[2] * aid[1],
    radialUnit[2] * aid[0] - radialUnit[0] * aid[2],
    radialUnit[0] * aid[1] - radialUnit[1] * aid[0],
  ];
  const tAn = norm(tangentA);
  const u: Vec3 = [tangentA[0] / tAn, tangentA[1] / tAn, tangentA[2] / tAn];
  const vAxis: Vec3 = [
    radialUnit[1] * u[2] - radialUnit[2] * u[1],
    radialUnit[2] * u[0] - radialUnit[0] * u[2],
    radialUnit[0] * u[1] - radialUnit[1] * u[0],
  ];

  const project = (p: Vec3): [number, number] => [
    (p[0] - mean[0]) * u[0] + (p[1] - mean[1]) * u[1] + (p[2] - mean[2]) * u[2],
    (p[0] - mean[0]) * vAxis[0] + (p[1] - mean[1]) * vAxis[1] + (p[2] - mean[2]) * vAxis[2],
  ];

  let sxx = 0;
  let syy = 0;
  let sxy = 0;
  for (const p of positions) {
    const [px, py] = project(p);
    sxx += px * px;
    syy += py * py;
    sxy += px * py;
  }
  const denom = positions.length - 1;
  sxx /= denom;
  syy /= denom;
  sxy /= denom;
  const trace = sxx + syy;
  const det = sxx * syy - sxy * sxy;
  const disc = Math.sqrt(Math.max(0, (trace * trace) / 4 - det));
  const lambda1 = trace / 2 + disc;
  const lambda2 = Math.max(0, trace / 2 - disc);
  const angle = (0.5 * Math.atan2(2 * sxy, sxx - syy) * 180) / Math.PI;

  let contained = 0;
  if (lambda1 > 1e-12 && lambda2 > 1e-12) {
    for (const p of positions) {
      const [px, py] = project(p);
      const m = (px * px) / lambda1 + (py * py) / lambda2;
      if (m <= 9) contained++;
    }
  }

  return {
    mean,
    stdDevKm: [Math.sqrt(cov[0][0]), Math.sqrt(cov[1][1]), Math.sqrt(cov[2][2])],
    ellipse: {
      center: mean,
      semiMajor3SigmaKm: 3 * Math.sqrt(lambda1),
      semiMinor3SigmaKm: 3 * Math.sqrt(lambda2),
      angleDeg: angle,
    },
    containedFraction: positions.length > 0 ? contained / positions.length : 0,
    samples: positions.slice(0, 120),
  };
}

export const monteCarloMeanMotion = (a: number): number => Math.sqrt(MU_EARTH / a ** 3);
