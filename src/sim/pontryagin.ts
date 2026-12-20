export interface PhasePoint {
  x1: number;
  x2: number;
}

export interface BangBangSolution {
  points: PhasePoint[];
  controls: number[];
  switches: number;
  finalTime: number;
  finalError: number;
}

/** Switching curve x1 = -½ x2 |x2| for the min-time double integrator. */
export const switchingCurve = (x2: number): number => {
  const value = -0.5 * x2 * Math.abs(x2);
  return value === 0 ? 0 : value;
};

/** Switching function σ = x1 + ½ x2 |x2|; optimal control is u = -sign(σ). */
export const switchingFunction = (x1: number, x2: number): number => x1 + 0.5 * x2 * Math.abs(x2);

export const optimalControl = (x1: number, x2: number): number => -Math.sign(switchingFunction(x1, x2));

/** Minimum time from a point exactly on the switching curve. */
export const timeToGoOnCurve = (x2: number): number => Math.abs(x2);

/**
 * Closed-loop bang-bang simulation of ẋ1 = x2, ẋ2 = u, |u| ≤ 1
 * driving the state to the origin in minimum time.
 */
export function simulateBangBang(x1: number, x2: number, dt = 0.002, maxTime = 200): BangBangSolution {
  const points: PhasePoint[] = [{ x1, x2 }];
  const controls: number[] = [];
  let u = optimalControl(x1, x2);
  controls.push(u);
  let switches = 0;
  let t = 0;

  for (let k = 0; k < 400000 && t < maxTime; k++) {
    const prevX2 = x2;
    x2 += u * dt;
    x1 += ((prevX2 + x2) / 2) * dt;
    t += dt;
    points.push({ x1, x2 });

    const onCurve = Math.abs(x1 - switchingCurve(x2)) < Math.max(0.01, 2 * dt * Math.max(1, Math.abs(x2)));
    if (onCurve) {
      const finalU = -Math.sign(x2) || 1;
      if (finalU !== u) {
        switches++;
        controls.push(finalU);
      }
      const remaining = Math.abs(x2);
      const steps = 24;
      for (let s = 1; s <= steps; s++) {
        const frac = s / steps;
        const x2s = x2 * (1 - frac);
        points.push({ x1: switchingCurve(x2s), x2: x2s });
      }
      t += remaining;
      x1 = 0;
      x2 = 0;
      break;
    }

    const nextU = optimalControl(x1, x2);
    if (nextU !== u && Math.abs(switchingFunction(x1, x2)) > 0.01) {
      switches++;
      u = nextU;
      controls.push(u);
    }
  }

  return { points, controls, switches, finalTime: t, finalError: Math.hypot(x1, x2) };
}

/** Sample the switching parabola for the phase portrait. */
export function switchingCurveSamples(x2Max = 4, count = 61): PhasePoint[] {
  return Array.from({ length: count }, (_, k) => {
    const x2 = -x2Max + (2 * x2Max * k) / (count - 1);
    return { x1: switchingCurve(x2), x2 };
  });
}
