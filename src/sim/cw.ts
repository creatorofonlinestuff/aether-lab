import { MU_EARTH, R_EARTH } from './constants';
import type { Vec3 } from './vec';

/** Relative state in LVLH: x radial (R-bar), y along-track (V-bar), z cross-track. */
export type CwState = [number, number, number, number, number, number];

export const orbitalRate = (altitudeKm: number): number =>
  Math.sqrt(MU_EARTH / (R_EARTH + altitudeKm) ** 3);

/** Clohessy-Wiltshire / Hill relative motion state transition. */
export function cwPropagate(state: CwState, t: number, n: number): CwState {
  const [x0, y0, z0, vx0, vy0, vz0] = state;
  const c = Math.cos(n * t);
  const s = Math.sin(n * t);
  const nt = n * t;
  return [
    (4 - 3 * c) * x0 + (s / n) * vx0 + ((2 * (1 - c)) / n) * vy0,
    6 * (s - nt) * x0 + y0 + ((2 * (c - 1)) / n) * vx0 + ((4 * s - 3 * nt) / n) * vy0,
    z0 * c + (vz0 / n) * s,
    3 * n * s * x0 + c * vx0 + 2 * s * vy0,
    -6 * n * (1 - c) * x0 - 2 * s * vx0 + (4 * c - 3) * vy0,
    -n * z0 * s + vz0 * c,
  ];
}

const inverse3 = (m: number[][]): number[][] | null => {
  const [a, b, c] = m[0];
  const [d, e, f] = m[1];
  const [g, h, i] = m[2];
  const det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
  if (Math.abs(det) < 1e-12) return null;
  return [
    [(e * i - f * h) / det, (c * h - b * i) / det, (b * f - c * e) / det],
    [(f * g - d * i) / det, (a * i - c * g) / det, (c * d - a * f) / det],
    [(d * h - e * g) / det, (b * g - a * h) / det, (a * e - b * d) / det],
  ];
};

/** Initial velocity for a two-impulse rendezvous arriving at target after t seconds. */
export function cwRendezvousVelocity(r0: Vec3, target: Vec3, t: number, n: number): Vec3 | null {
  const c = Math.cos(n * t);
  const s = Math.sin(n * t);
  const phiRr = [
    [4 - 3 * c, 0, 0],
    [6 * (s - n * t), 1, 0],
    [0, 0, c],
  ];
  const phiRv = [
    [s / n, (2 * (1 - c)) / n, 0],
    [(2 * (c - 1)) / n, (4 * s - 3 * n * t) / n, 0],
    [0, 0, s / n],
  ];
  const inv = inverse3(phiRv);
  if (!inv) return null;
  const delta: Vec3 = [
    target[0] - (phiRr[0][0] * r0[0] + phiRr[0][1] * r0[1] + phiRr[0][2] * r0[2]),
    target[1] - (phiRr[1][0] * r0[0] + phiRr[1][1] * r0[1] + phiRr[1][2] * r0[2]),
    target[2] - (phiRr[2][0] * r0[0] + phiRr[2][1] * r0[1] + phiRr[2][2] * r0[2]),
  ];
  return [
    inv[0][0] * delta[0] + inv[0][1] * delta[1] + inv[0][2] * delta[2],
    inv[1][0] * delta[0] + inv[1][1] * delta[1] + inv[1][2] * delta[2],
    inv[2][0] * delta[0] + inv[2][1] * delta[1] + inv[2][2] * delta[2],
  ];
}

export interface DockingCriteria {
  closingRateMs: number;
  lateralM: number;
  angleDeg: number;
  angularRateDegS: number;
}

export interface DockingEvaluation {
  score: number;
  passed: boolean;
  notes: string[];
}

/** Precision docking gate: < 0.10 m/s closing, < 1.0 deg alignment. */
export function dockingScore(criteria: DockingCriteria): DockingEvaluation {
  const notes: string[] = [];
  const closing = Math.abs(criteria.closingRateMs);
  const lateral = Math.abs(criteria.lateralM);
  const angle = Math.abs(criteria.angleDeg);
  const rate = Math.abs(criteria.angularRateDegS);
  let penalty = 0;
  if (closing > 0.1) {
    penalty += Math.min(30, (closing - 0.1) * 200);
    notes.push('CLOSING RATE HIGH');
  }
  if (lateral > 0.5) {
    penalty += Math.min(25, (lateral - 0.5) * 20);
    notes.push('LATERAL OFFSET');
  }
  if (angle > 1) {
    penalty += Math.min(25, (angle - 1) * 15);
    notes.push('ALIGNMENT OFF-AXIS');
  }
  if (rate > 0.2) {
    penalty += Math.min(20, (rate - 0.2) * 50);
    notes.push('ANGULAR RATE HIGH');
  }
  const passed = closing <= 0.1 && lateral <= 0.5 && angle <= 1 && rate <= 0.2;
  return { score: Math.max(0, Math.round(100 - penalty)), passed, notes };
}
