import { MU_EARTH, R_EARTH } from './constants';
import { clamp } from './vec';

export const G0_KM_S2 = 0.00980665;
export const RHO_SEA_LEVEL = 1.225;
export const SCALE_HEIGHT_KM = 8.5;
export const ENTRY_INTERFACE_KM = 120;
export const SUTTON_GRAVES_K = 1.7415e-4;

/** Exponential atmosphere density in kg/m³ for an altitude in km. */
export const atmosphereDensity = (altitudeKm: number): number =>
  RHO_SEA_LEVEL * Math.exp(-Math.max(0, altitudeKm) / SCALE_HEIGHT_KM);

/**
 * Sutton-Graves convective stagnation heating in MW/m².
 * q̇ = K sqrt(ρ / R_n) v³  (SI inputs; v in km/s is converted internally)
 */
export function suttonGravesHeatFluxMW(rhoKgM3: number, velocityKmS: number, noseRadiusM: number): number {
  const v = Math.max(0, velocityKmS) * 1000;
  return (SUTTON_GRAVES_K * Math.sqrt(rhoKgM3 / Math.max(noseRadiusM, 1e-3)) * v ** 3) / 1e6;
}

export type EntryGuidance = 'manual' | 'heat' | 'gload';

export interface EntryInput {
  entryVelocityKmS: number;
  entryAngleDeg: number;
  ballisticCoeffKgM2: number;
  liftToDrag: number;
  bankAngleDeg: number;
  noseRadiusM: number;
  heatLimitMW: number;
  gLimit: number;
  guidance: EntryGuidance;
  maxTimeS?: number;
}

export const DEFAULT_ENTRY: EntryInput = {
  entryVelocityKmS: 11,
  entryAngleDeg: -6,
  ballisticCoeffKgM2: 110,
  liftToDrag: 0.32,
  bankAngleDeg: 45,
  noseRadiusM: 0.6,
  heatLimitMW: 25,
  gLimit: 12,
  guidance: 'manual',
};

export interface EntrySample {
  t: number;
  altitudeKm: number;
  velocityKmS: number;
  gammaDeg: number;
  heatFluxMW: number;
  gLoad: number;
  bankDeg: number;
}

export type EntryOutcome = 'CAPTURED' | 'SKIPPED' | 'IMPACT' | 'TIMEOUT';

export interface EntryResult {
  samples: EntrySample[];
  peakG: number;
  peakHeatMW: number;
  heatLoadMJ: number;
  outcome: EntryOutcome;
  captured: boolean;
  finalVelocityKmS: number;
  finalAltitudeKm: number;
  durationS: number;
}

interface EntryState {
  h: number;
  v: number;
  gamma: number;
  bank: number;
  heatLoad: number;
}

const heatFluxAt = (state: EntryState, noseRadiusM: number): number =>
  suttonGravesHeatFluxMW(atmosphereDensity(state.h), state.v, noseRadiusM);

function accelerations(state: EntryState, input: EntryInput): { drag: number; liftVertical: number; g: number } {
  const r = R_EARTH + Math.max(state.h, 0);
  const g = MU_EARTH / (r * r);
  const vMs = Math.max(state.v, 0) * 1000;
  const dragMs2 = (0.5 * atmosphereDensity(state.h) * vMs * vMs) / Math.max(input.ballisticCoeffKgM2, 1);
  const drag = dragMs2 / 1000;
  const lift = drag * input.liftToDrag;
  const liftVertical = lift * Math.cos((state.bank * Math.PI) / 180);
  return { drag, liftVertical, g };
}

function derivative(state: EntryState, input: EntryInput): EntryState {
  const { drag, liftVertical, g } = accelerations(state, input);
  const r = R_EARTH + Math.max(state.h, 0);
  const sinG = Math.sin(state.gamma);
  const cosG = Math.cos(state.gamma);
  const v = Math.max(state.v, 1e-6);
  return {
    h: v * sinG,
    v: -drag - g * sinG,
    gamma: liftVertical / v + (v / r - g / v) * cosG,
    bank: 0,
    heatLoad: heatFluxAt(state, input.noseRadiusM),
  };
}

/**
 * Planar lifting entry integrator (RK4) with bank-angle modulation.
 * Outcome is classified as captured, skipped, impact or timeout.
 */
export function simulateEntry(input: EntryInput, recordSamples = true): EntryResult {
  const dt = 0.2;
  const maxTime = input.maxTimeS ?? 2400;
  let state: EntryState = {
    h: ENTRY_INTERFACE_KM,
    v: input.entryVelocityKmS,
    gamma: (input.entryAngleDeg * Math.PI) / 180,
    bank: input.bankAngleDeg,
    heatLoad: 0,
  };
  const samples: EntrySample[] = [];
  let t = 0;
  let peakG = 0;
  let peakHeat = 0;
  let outcome: EntryOutcome = 'TIMEOUT';

  const pushSample = () => {
    const { drag, liftVertical } = accelerations(state, input);
    const gLoad = Math.hypot(drag, liftVertical) / G0_KM_S2;
    const heat = heatFluxAt(state, input.noseRadiusM);
    peakG = Math.max(peakG, gLoad);
    peakHeat = Math.max(peakHeat, heat);
    if (recordSamples) {
      samples.push({
        t,
        altitudeKm: state.h,
        velocityKmS: state.v,
        gammaDeg: (state.gamma * 180) / Math.PI,
        heatFluxMW: heat,
        gLoad,
        bankDeg: state.bank,
      });
    }
  };

  pushSample();
  let step = 0;
  while (t < maxTime) {
    if (input.guidance !== 'manual') {
      const heat = heatFluxAt(state, input.noseRadiusM);
      const { drag, liftVertical } = accelerations(state, input);
      const gLoad = Math.hypot(drag, liftVertical) / G0_KM_S2;
      if (input.guidance === 'heat') {
        const target = input.heatLimitMW * 0.85;
        if (heat > target) state.bank = Math.max(0, state.bank - (heat - target) * 1.2);
        else state.bank = Math.min(input.bankAngleDeg, state.bank + 0.2);
      } else {
        const target = input.gLimit * 0.85;
        if (gLoad > target) state.bank = Math.max(0, state.bank - (gLoad - target) * 0.8);
        else state.bank = Math.min(input.bankAngleDeg, state.bank + 0.2);
      }
      // Anti-skip guard: keep enough bank (downward lift bias) while fast, and
      // roll lift away from vertical if we start climbing out of the atmosphere.
      const bankFloor = clamp((state.v - 4.5) * 9, 0, 48);
      state.bank = Math.max(state.bank, bankFloor);
      if (state.h > 104 && state.gamma > 0) state.bank = Math.min(89, state.bank + 1.5);
    }

    const k1 = derivative(state, input);
    const s2: EntryState = {
      h: state.h + (dt / 2) * k1.h,
      v: state.v + (dt / 2) * k1.v,
      gamma: state.gamma + (dt / 2) * k1.gamma,
      bank: state.bank,
      heatLoad: state.heatLoad + (dt / 2) * k1.heatLoad,
    };
    const k2 = derivative(s2, input);
    const s3: EntryState = {
      h: state.h + (dt / 2) * k2.h,
      v: state.v + (dt / 2) * k2.v,
      gamma: state.gamma + (dt / 2) * k2.gamma,
      bank: state.bank,
      heatLoad: state.heatLoad + (dt / 2) * k2.heatLoad,
    };
    const k3 = derivative(s3, input);
    const s4: EntryState = {
      h: state.h + dt * k3.h,
      v: state.v + dt * k3.v,
      gamma: state.gamma + dt * k3.gamma,
      bank: state.bank,
      heatLoad: state.heatLoad + dt * k3.heatLoad,
    };
    const k4 = derivative(s4, input);
    state = {
      h: state.h + (dt / 6) * (k1.h + 2 * k2.h + 2 * k3.h + k4.h),
      v: state.v + (dt / 6) * (k1.v + 2 * k2.v + 2 * k3.v + k4.v),
      gamma: state.gamma + (dt / 6) * (k1.gamma + 2 * k2.gamma + 2 * k3.gamma + k4.gamma),
      bank: state.bank,
      heatLoad: state.heatLoad + (dt / 6) * (k1.heatLoad + 2 * k2.heatLoad + 2 * k3.heatLoad + k4.heatLoad),
    };
    t += dt;
    step++;
    if (step % 5 === 0) pushSample();

    if (state.h <= 0) {
      state.h = 0;
      outcome = 'IMPACT';
      break;
    }
    if (state.v <= 1.5) {
      outcome = 'CAPTURED';
      break;
    }
    if (t > 30 && state.h > ENTRY_INTERFACE_KM + 20 && state.gamma > 0 && state.v > 5) {
      outcome = 'SKIPPED';
      break;
    }    if (!Number.isFinite(state.v) || !Number.isFinite(state.gamma)) {
      outcome = 'TIMEOUT';
      break;
    }
  }
  pushSample();

  return {
    samples,
    peakG,
    peakHeatMW: peakHeat,
    heatLoadMJ: state.heatLoad,
    outcome,
    captured: outcome === 'CAPTURED',
    finalVelocityKmS: state.v,
    finalAltitudeKm: state.h,
    durationS: t,
  };
}

export interface CorridorBounds {
  shallowDeg: number;
  steepDeg: number;
  capturedCount: number;
  scanned: number;
}

/**
 * Chapman-style entry corridor: scan flight-path angles and keep the band
 * where the vehicle is captured without exceeding the G or heat limits.
 */
export function computeEntryCorridor(input: EntryInput, samples = 26): CorridorBounds | null {
  const shallowest = -0.4;
  const steepest = -14;
  const accepted: number[] = [];
  let capturedCount = 0;
  for (let k = 0; k < samples; k++) {
    const angle = steepest + ((shallowest - steepest) * k) / (samples - 1);
    const result = simulateEntry({ ...input, entryAngleDeg: angle, guidance: 'manual' }, false);
    if (result.outcome === 'CAPTURED') {
      capturedCount++;
      if (result.peakG <= input.gLimit && result.peakHeatMW <= input.heatLimitMW) accepted.push(angle);
    }
  }
  if (accepted.length === 0) return null;
  const shallowDeg = Math.max(...accepted);
  const steepDeg = Math.min(...accepted);
  return { shallowDeg, steepDeg, capturedCount, scanned: samples };
}
