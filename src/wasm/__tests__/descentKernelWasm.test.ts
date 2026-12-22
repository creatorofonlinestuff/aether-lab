import { readFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import { solveLunarLandingFixedTime, type LunarLandingConfig } from '../../sim/lunarLandingGnc';
import { solvePoweredDescent6Dof } from '../../sim/poweredDescent6dof';
import { DESCENT_6DOF_CONFIG } from '../../sim/__tests__/descentFixture';
import {
  initOrbitalKernelFromBuffer,
  isOrbitalKernelReady,
  solveLunarLandingSeedWasm,
} from '../orbitalKernel';

const SEED_CONFIG: LunarLandingConfig = {
  initialState: { positionM: [6000, 3000, 2200], velocityMS: [-45, -25, -30], massKg: 1500 },
  dryMassKg: 700,
  thrustMaxN: 16000,
  thrustMinN: 1000,
  ispS: 311,
  gravityMS2: 1.625,
  tiltDeg: 25,
  glideslopeFromVerticalDeg: 85,
  nodes: 10,
  admmIterations: 240,
  admmTolerance: 1e-3,
  rhoPosition: 10,
  polishIterations: 400,
};

describe('Rust/Wasm lunar guidance seed', () => {
  it('executes in Node and matches the TypeScript LCvx seed', async () => {
    const file = readFileSync(new URL('../../../public/wasm/aether_orbital.wasm', import.meta.url));
    const buffer = file.buffer.slice(file.byteOffset, file.byteOffset + file.byteLength) as ArrayBuffer;
    expect(await initOrbitalKernelFromBuffer(buffer)).toBe(true);
    expect(isOrbitalKernelReady()).toBe(true);
    const typescript = solveLunarLandingFixedTime(SEED_CONFIG, 240);
    const wasm = solveLunarLandingSeedWasm(SEED_CONFIG, 240);
    expect(wasm).not.toBeNull();
    const nodes = SEED_CONFIG.nodes!;
    // Both implementations are independent ADMM solvers, so the interior
    // iterate can differ by metres; the terminal state and the guidance
    // magnitude are what the 6-DOF seed consumes.
    const terminal = 7 * nodes;
    const terminalDelta = Math.hypot(
      wasm!.X[terminal] - typescript.X[terminal],
      wasm!.X[terminal + 1] - typescript.X[terminal + 1],
      wasm!.X[terminal + 2] - typescript.X[terminal + 2],
    );
    expect(terminalDelta).toBeLessThan(0.01);
    for (let k = 0; k < nodes; k++) {
      const difference = Math.hypot(
        wasm!.U[3 * k] - typescript.U[3 * k],
        wasm!.U[3 * k + 1] - typescript.U[3 * k + 1],
        wasm!.U[3 * k + 2] - typescript.U[3 * k + 2],
      );
      const scale = Math.max(
        1,
        Math.hypot(typescript.U[3 * k], typescript.U[3 * k + 1], typescript.U[3 * k + 2]),
        Math.hypot(wasm!.U[3 * k], wasm!.U[3 * k + 1], wasm!.U[3 * k + 2]),
      );
      expect(difference).toBeLessThan(0.25 * scale);
    }
  }, 120000);

  it('drives the 6-DOF pinpoint gate from the Wasm seed', async () => {
    const file = readFileSync(new URL('../../../public/wasm/aether_orbital.wasm', import.meta.url));
    const buffer = file.buffer.slice(file.byteOffset, file.byteOffset + file.byteLength) as ArrayBuffer;
    expect(await initOrbitalKernelFromBuffer(buffer)).toBe(true);
    const wasm = solveLunarLandingSeedWasm(SEED_CONFIG, 240);
    expect(wasm).not.toBeNull();
    const solution = solvePoweredDescent6Dof({ ...DESCENT_6DOF_CONFIG, seedU: wasm!.U, engine: 'rust-wasm' });
    console.log(`[wasm] miss=${solution.terminalMissCm.toFixed(3)}cm engine=${solution.engine} ms=${solution.solveTimeMs.toFixed(0)}`);
    expect(solution.engine).toBe('rust-wasm');
    expect(solution.terminalPositionErrorM).toBeLessThan(0.05);
    expect(solution.terminalVelocityMS).toBeLessThan(0.05);
    expect(solution.pinpointGatePassed).toBe(true);
  }, 180000);
});
