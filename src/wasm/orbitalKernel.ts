import { setKeplerBackend } from '../sim/kepler';
import type { LunarLandingConfig } from '../sim/lunarLandingGnc';

export interface OrbitalKernel {
  memory: WebAssembly.Memory;
  aether_alloc_f64: (count: number) => number;
  aether_dealloc_f64: (ptr: number, count: number) => void;
  aether_solve_kepler: (meanAnomaly: number, eccentricity: number) => number;
  aether_j2_raan_rate: (a: number, e: number, i: number) => number;
  aether_j2_argp_rate: (a: number, e: number, i: number) => number;
  aether_drag_decay: (a: number) => number;
  aether_segment_occluded: (ax: number, ay: number, az: number, bx: number, by: number, bz: number, radius: number) => number;
  aether_solve_lunar_landing?: (params: number, timeOfFlightS: number, uOut: number, xOut: number) => number;
}

let kernel: OrbitalKernel | null = null;

export const getOrbitalKernel = (): OrbitalKernel | null => kernel;

export const isOrbitalKernelReady = (): boolean => kernel !== null;

/** Instantiate a pre-fetched kernel (also used by the Node parity suite). */
export async function initOrbitalKernelFromBuffer(buffer: ArrayBuffer): Promise<boolean> {
  try {
    const { instance } = await WebAssembly.instantiate(buffer, {});
    kernel = instance.exports as unknown as OrbitalKernel;
    setKeplerBackend(kernel.aether_solve_kepler);
    if (typeof window !== 'undefined') window.dispatchEvent(new Event('aether:wasm-ready'));
    return true;
  } catch {
    kernel = null;
    return false;
  }
}

/**
 * Load the Rust/Wasm physics kernel and hot-swap the Kepler solver.
 * Resolves false (keeping the deterministic TypeScript fallback) on any error.
 */
export async function initOrbitalKernel(): Promise<boolean> {
  try {
    const response = await fetch(`${import.meta.env.BASE_URL}wasm/aether_orbital.wasm`);
    if (!response.ok) return false;
    return initOrbitalKernelFromBuffer(await response.arrayBuffer());
  } catch {
    return false;
  }
}

export interface LunarSeedSolution {
  U: number[];
  X: number[];
}

/**
 * Run the Rust/Wasm fixed-time lunar landing seed solver.
 *
 * Returns null when the kernel is unavailable (or too old to expose the
 * export), so callers can fall back to the TypeScript LCvx solver.
 */
export function solveLunarLandingSeedWasm(
  config: LunarLandingConfig,
  timeOfFlightS: number,
): LunarSeedSolution | null {
  const active = kernel;
  if (!active || typeof active.aether_solve_lunar_landing !== 'function' || !active.memory) return null;
  const nodes = Math.max(2, Math.round(config.nodes ?? 40));
  const params = [
    config.initialState.positionM[0], config.initialState.positionM[1], config.initialState.positionM[2],
    config.initialState.velocityMS[0], config.initialState.velocityMS[1], config.initialState.velocityMS[2],
    config.initialState.massKg,
    config.dryMassKg,
    config.thrustMaxN,
    config.thrustMinN,
    config.ispS,
    config.gravityMS2 ?? 1.625,
    config.glideslopeFromVerticalDeg ?? 85,
    config.tiltDeg ?? 35,
    nodes,
    config.admmIterations ?? 400,
    config.rhoControl ?? 1,
    config.rhoPosition ?? 1,
  ];
  const paramPtr = active.aether_alloc_f64(params.length);
  const uPtr = active.aether_alloc_f64(4 * nodes);
  const xPtr = active.aether_alloc_f64(7 * (nodes + 1));
  try {
    new Float64Array(active.memory.buffer, paramPtr, params.length).set(params);
    const ok = active.aether_solve_lunar_landing!(paramPtr, timeOfFlightS, uPtr, xPtr);
    if (!ok) return null;
    // Re-create the views after the call: the Wasm memory may have grown.
    return {
      U: Array.from(new Float64Array(active.memory.buffer, uPtr, 4 * nodes)),
      X: Array.from(new Float64Array(active.memory.buffer, xPtr, 7 * (nodes + 1))),
    };
  } finally {
    active.aether_dealloc_f64(paramPtr, params.length);
    active.aether_dealloc_f64(uPtr, 4 * nodes);
    active.aether_dealloc_f64(xPtr, 7 * (nodes + 1));
  }
}
