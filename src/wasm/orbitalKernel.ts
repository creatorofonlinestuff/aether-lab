import { setKeplerBackend } from '../sim/kepler';

export interface OrbitalKernel {
  aether_solve_kepler: (meanAnomaly: number, eccentricity: number) => number;
  aether_j2_raan_rate: (a: number, e: number, i: number) => number;
  aether_j2_argp_rate: (a: number, e: number, i: number) => number;
  aether_drag_decay: (a: number) => number;
  aether_segment_occluded: (ax: number, ay: number, az: number, bx: number, by: number, bz: number, radius: number) => number;
}

let kernel: OrbitalKernel | null = null;

export const getOrbitalKernel = (): OrbitalKernel | null => kernel;

/**
 * Load the Rust/Wasm physics kernel and hot-swap the Kepler solver.
 * Resolves false (keeping the deterministic TypeScript fallback) on any error.
 */
export async function initOrbitalKernel(): Promise<boolean> {
  try {
    const response = await fetch(`${import.meta.env.BASE_URL}wasm/aether_orbital.wasm`);
    if (!response.ok) return false;
    const buffer = await response.arrayBuffer();
    const { instance } = await WebAssembly.instantiate(buffer, {});
    kernel = instance.exports as unknown as OrbitalKernel;
    setKeplerBackend(kernel.aether_solve_kepler);
    return true;
  } catch {
    return false;
  }
}
