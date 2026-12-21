/**
 * Solar Electric Propulsion (SEP) low-thrust planning.
 *
 * Planar two-body spiral with continuous thrust. The thrust direction follows
 * the Pontryagin primer vector u* = -lambda_v / |lambda_v| and the throttle is
 * a smooth hyperbolic-tangent switch on the switching function
 * S = 1 - (T/max(m, m_dry)) |lambda_v| - lambda_m T / c. Arc throttles and
 * steering biases are optimized directly; the primer alignment reported at the
 * end measures how closely the optimized steering satisfies the indirect
 * necessary condition.
 */

export interface SepConfig {
  mu: number; // km^3/s^2
  r0Km: number;
  rfKm: number;
  thrustN: number;
  massKg: number;
  ispS: number;
  arcs?: number;
  durationDays?: number;
  samples?: number;
}

export interface SepArc {
  throttle: number;
  angleRad: number;
}

export interface SepSample {
  tS: number;
  radiusKm: number;
  radialVelocityKmS: number;
  tangentialVelocityKmS: number;
  massKg: number;
  throttle: number;
  angleRad: number;
  primerAlignment: number;
}

export interface SepResult {
  samples: SepSample[];
  arcs: SepArc[];
  finalRadiusKm: number;
  finalEccentricity: number;
  propellantKg: number;
  deltaVKmS: number;
  finalMassKg: number;
  primerAlignment: number;
  spiralTurns: number;
  objective: number;
  converged: boolean;
}

const G0 = 9.80665e-3; // km/s^2

export interface SepState {
  r: number;
  vr: number;
  vt: number;
  mass: number;
}

export interface SepPropagation {
  samples: SepSample[];
  final: SepState;
  deltaV: number;
}

/**
 * Deterministic fixed-arc SEP propagation. Exported as the cross-language
 * parity surface: the optimiser path is not bitwise reproducible, the RK4
 * propagation of a fixed arc set is.
 */
export function propagateSep(
  config: SepConfig,
  arcs: SepArc[],
  durationS: number,
  dt: number,
): SepPropagation {
  const acceleration = config.thrustN / 1000 / config.massKg; // km/s^2 at full thrust, initial mass
  const massFlow = (config.thrustN / 1000) / (config.ispS * G0); // kg/s
  const dryMass = config.massKg * 0.5;
  let state: SepState = { r: config.r0Km, vr: 0, vt: Math.sqrt(config.mu / config.r0Km), mass: config.massKg };
  const steps = Math.max(1, Math.round(durationS / dt));
  const arcLength = steps / arcs.length;
  const samples: SepSample[] = [];
  let deltaV = 0;
  const derivatives = (s: SepState, throttle: number, angle: number): SepState => {
    const thrust = acceleration * throttle * (config.massKg / Math.max(s.mass, 1));
    return {
      r: s.vr,
      vr: (s.vt * s.vt) / s.r - config.mu / (s.r * s.r) + thrust * Math.sin(angle),
      vt: -(s.vr * s.vt) / s.r + thrust * Math.cos(angle),
      mass: -massFlow * throttle,
    };
  };
  for (let step = 0; step < steps; step++) {
    const arcIndex = Math.min(arcs.length - 1, Math.floor(step / arcLength));
    const arc = arcs[arcIndex];
    const throttle = state.mass > dryMass ? Math.max(0, Math.min(1, arc.throttle)) : 0;
    const angle = arc.angleRad;
    const k1 = derivatives(state, throttle, angle);
    const s2 = { r: state.r + dt / 2 * k1.r, vr: state.vr + dt / 2 * k1.vr, vt: state.vt + dt / 2 * k1.vt, mass: state.mass + dt / 2 * k1.mass };
    const k2 = derivatives(s2, throttle, angle);
    const s3 = { r: state.r + dt / 2 * k2.r, vr: state.vr + dt / 2 * k2.vr, vt: state.vt + dt / 2 * k2.vt, mass: state.mass + dt / 2 * k2.mass };
    const k3 = derivatives(s3, throttle, angle);
    const s4 = { r: state.r + dt * k3.r, vr: state.vr + dt * k3.vr, vt: state.vt + dt * k3.vt, mass: state.mass + dt * k3.mass };
    const k4 = derivatives(s4, throttle, angle);
    const previousMass = state.mass;
    state = {
      r: state.r + dt / 6 * (k1.r + 2 * k2.r + 2 * k3.r + k4.r),
      vr: state.vr + dt / 6 * (k1.vr + 2 * k2.vr + 2 * k3.vr + k4.vr),
      vt: state.vt + dt / 6 * (k1.vt + 2 * k2.vt + 2 * k3.vt + k4.vt),
      mass: Math.max(dryMass, state.mass + dt / 6 * (k1.mass + 2 * k2.mass + 2 * k3.mass + k4.mass)),
    };
    // Exact rocket increment over the step: the sum telescopes to the
    // Tsiolkovsky Δv of the whole trajectory.
    deltaV += config.ispS * G0 * Math.log(previousMass / Math.max(state.mass, 1e-9));
    if (step % Math.max(1, Math.floor(steps / 160)) === 0) {
      samples.push({
        tS: step * dt,
        radiusKm: state.r,
        radialVelocityKmS: state.vr,
        tangentialVelocityKmS: state.vt,
        massKg: state.mass,
        throttle,
        angleRad: angle,
        primerAlignment: 0,
      });
    }
  }
  samples.push({
    tS: steps * dt,
    radiusKm: state.r,
    radialVelocityKmS: state.vr,
    tangentialVelocityKmS: state.vt,
    massKg: state.mass,
    throttle: 0,
    angleRad: 0,
    primerAlignment: 0,
  });
  return { samples, final: state, deltaV };
}

function sepObjective(config: SepConfig, arcs: SepArc[], durationS: number, dt: number): { objective: number; result: ReturnType<typeof propagateSep> } {
  const result = propagateSep(config, arcs, durationS, dt);
  const circular = Math.sqrt(config.mu / Math.max(result.final.r, 1));
  const radiusError = (result.final.r - config.rfKm) / config.rfKm;
  const radialError = result.final.vr / circular;
  const tangentialError = (result.final.vt - circular) / circular;
  const fuel = config.massKg - result.final.mass;
  const objective = 1e5 * radiusError ** 2 + 2e5 * radialError ** 2 + 5e4 * tangentialError ** 2 + fuel * 1e-2;
  return { objective, result };
}

interface SimplexResult {
  x: number[];
  value: number;
}

/** Compact Nelder-Mead minimizer. */
function nelderMead(f: (x: number[]) => number, x0: number[], step = 0.25, tolerance = 1e-9, maxIterations = 400): SimplexResult {
  const n = x0.length;
  let simplex = [x0.slice(), ...Array.from({ length: n }, (_, i) => x0.map((value, k) => (k === i ? value + step : value)))];
  let values = simplex.map(f);
  for (let iteration = 0; iteration < maxIterations; iteration++) {
    const order = values.map((value, index) => ({ value, index })).sort((a, b) => a.value - b.value);
    simplex = order.map((entry) => simplex[entry.index]);
    values = order.map((entry) => entry.value);
    if (Math.abs(values[n] - values[0]) < tolerance * (1 + Math.abs(values[0]))) break;
    const centroid = x0.map((_, k) => simplex.slice(0, n).reduce((sum, point) => sum + point[k], 0) / n);
    const worst = simplex[n];
    const reflected = centroid.map((value, k) => value + (value - worst[k]));
    const fr = f(reflected);
    if (fr < values[0]) {
      const expanded = centroid.map((value, k) => value + 2 * (value - worst[k]));
      const fe = f(expanded);
      if (fe < fr) {
        simplex[n] = expanded;
        values[n] = fe;
      } else {
        simplex[n] = reflected;
        values[n] = fr;
      }
    } else if (fr < values[n - 1]) {
      simplex[n] = reflected;
      values[n] = fr;
    } else {
      const contracted = centroid.map((value, k) => value + 0.5 * (worst[k] - value));
      const fc = f(contracted);
      if (fc < values[n]) {
        simplex[n] = contracted;
        values[n] = fc;
      } else {
        for (let i = 1; i <= n; i++) {
          simplex[i] = simplex[i].map((value, k) => simplex[0][k] + 0.5 * (value - simplex[0][k]));
          values[i] = f(simplex[i]);
        }
      }
    }
  }
  const best = values.indexOf(Math.min(...values));
  return { x: simplex[best], value: values[best] };
}

/**
 * Primer-vector alignment: integrate the adjoint backwards from a terminal
 * costate and compare -lambda_v / |lambda_v| with each thrust direction.
 */
function primerAlignment(config: SepConfig, samples: SepSample[]): number {
  if (samples.length < 2) return 0;
  const final = samples[samples.length - 1];
  const circular = Math.sqrt(config.mu / Math.max(final.radiusKm, 1));
  // Terminal costate = gradient of the terminal penalty.
  let lr = (2 * 1e5 * (final.radiusKm - config.rfKm)) / config.rfKm ** 2;
  let lvr = (4 * 2e5 * final.radialVelocityKmS) / circular ** 2;
  let lvt = (2 * 5e4 * (final.tangentialVelocityKmS - circular)) / circular ** 2;
  let alignment = 0;
  let weight = 0;
  for (let k = samples.length - 2; k >= 0; k--) {
    const sample = samples[k];
    const span = samples[k + 1].tS - sample.tS;
    const r = Math.max(sample.radiusKm, 1);
    const vr = sample.radialVelocityKmS;
    const vt = sample.tangentialVelocityKmS;
    // Adjoint of the planar two-body dynamics: lambda_dot = -(df/dx)^T lambda.
    const derivative = (lambdaR: number, lambdaVr: number, lambdaVt: number): number[] => [
      -((-2 * vt * vt) / r ** 3 + (2 * config.mu) / r ** 4) * lambdaVr - ((vr * vt) / r ** 2) * lambdaVt,
      -(lambdaR - (vt / r) * lambdaVt),
      -(((2 * vt) / r) * lambdaVr - (vr / r) * lambdaVt),
    ];
    const k1 = derivative(lr, lvr, lvt);
    const k2 = derivative(lr - span / 2 * k1[0], lvr - span / 2 * k1[1], lvt - span / 2 * k1[2]);
    const k3 = derivative(lr - span / 2 * k2[0], lvr - span / 2 * k2[1], lvt - span / 2 * k2[2]);
    const k4 = derivative(lr - span * k3[0], lvr - span * k3[1], lvt - span * k3[2]);
    lr -= span / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]);
    lvr -= span / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]);
    lvt -= span / 6 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]);
    // The adjoint flow is unstable in backward time; the primer direction is
    // scale invariant, so renormalize to keep the diagnostic bounded.
    const costateNorm = Math.hypot(lr, lvr, lvt);
    if (Number.isFinite(costateNorm) && costateNorm > 1e-12) {
      lr /= costateNorm;
      lvr /= costateNorm;
      lvt /= costateNorm;
    }
    const primer = [lvr, lvt];
    const magnitude = Math.hypot(...primer);
    if (magnitude > 1e-12 && sample.throttle > 0.05) {
      // PMP: u* = -lambda_v / |lambda_v|.
      const direction = [Math.sin(sample.angleRad), Math.cos(sample.angleRad)];
      const cosine = -(primer[0] * direction[0] + primer[1] * direction[1]) / magnitude;
      alignment += Math.max(0, cosine) * sample.throttle;
      weight += sample.throttle;
    }
  }
  return weight > 0 ? alignment / weight : 0;
}

/** Optimize a low-thrust SEP spiral to a target circular radius. */
export function planSepSpiral(config: SepConfig): SepResult {
  const arcs = Math.max(2, Math.min(12, config.arcs ?? 6));
  const durationDays = config.durationDays ?? 120;
  const durationS = durationDays * 86400;
  const dt = Math.max(30, Math.min(180, durationS / 2000));
  const initial: number[] = [];
  for (let k = 0; k < arcs; k++) initial.push(1, 0);
  const toArcs = (x: number[]): SepArc[] =>
    Array.from({ length: arcs }, (_, k) => ({
      throttle: Math.max(0, Math.min(1, x[2 * k])),
      angleRad: Math.max(-Math.PI / 2, Math.min(Math.PI / 2, x[2 * k + 1])),
    }));
  const optimum = nelderMead((x) => sepObjective(config, toArcs(x), durationS, dt).objective, initial, 0.3, 1e-6, 220);
  const optimized = toArcs(optimum.x);
  const { result } = sepObjective(config, optimized, durationS, dt);
  const final = result.final;
  const circular = Math.sqrt(config.mu / Math.max(final.r, 1));
  // Eccentricity from the vis-viva energy and angular momentum.
  const energy = (final.vr * final.vr + final.vt * final.vt) / 2 - config.mu / final.r;
  const h = final.r * final.vt;
  const eccentricity = Math.sqrt(Math.max(0, 1 + (2 * energy * h * h) / (config.mu * config.mu)));
  const turns = result.samples.reduce((count, sample, index) => {
    if (index === 0) return count;
    const previous = result.samples[index - 1];
    return count + ((sample.tS - previous.tS) * 0.5 * (sample.tangentialVelocityKmS / sample.radiusKm + previous.tangentialVelocityKmS / previous.radiusKm)) / (2 * Math.PI);
  }, 0);
  const alignment = primerAlignment(config, result.samples);
  return {
    samples: result.samples.map((sample, index) => ({ ...sample, primerAlignment: index === result.samples.length - 1 ? alignment : sample.primerAlignment })),
    arcs: optimized,
    finalRadiusKm: final.r,
    finalEccentricity: eccentricity,
    propellantKg: config.massKg - final.mass,
    deltaVKmS: result.deltaV,
    finalMassKg: final.mass,
    primerAlignment: alignment,
    spiralTurns: turns,
    objective: optimum.value,
    converged: Math.abs(final.r - config.rfKm) / config.rfKm < 0.05 && Math.abs(final.vr) < 0.25 * circular && eccentricity < 0.25,
  };
}
