/**
 * Shared cross-language vector fixture.
 *
 * Run with GENERATE_ASTRO_VECTORS=1 to rewrite shared/astro-vectors.json from
 * the TypeScript implementations; the default run verifies the checked-in
 * fixture is exactly what TypeScript produces. Rust, Go and Python consume the
 * same file with a 1e-9 relative tolerance.
 */
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import { solveLambertMultiRev } from '../multiRevLambert';
import { propagateSep, type SepArc, type SepConfig } from '../lowThrustSep';
import { solveLunarLandingFixedTime, type LunarLandingConfig } from '../lunarLandingGnc';
import { linkBudget, relayDop, type LinkBudgetConfig, type RelaySite } from '../../lib/telemetry/lunarNavLink';

const MU = 398600.4418;

const lambertInputs = [
  { r1: [7000, 0, 0], r2: [-3000, 6000, 1000], tof: 9000, mu: MU, revolutions: 0, branch: 'right' as const },
  { r1: [7000, 0, 0], r2: [-3000, 6000, 1000], tof: 9000, mu: MU, revolutions: 1, branch: 'left' as const },
  { r1: [7000, 0, 0], r2: [-3000, 6000, 1000], tof: 9000, mu: MU, revolutions: 1, branch: 'right' as const },
  { r1: [8000, 1000, -500], r2: [-4000, 5000, 2000], tof: 20000, mu: MU, revolutions: 2, branch: 'right' as const },
];

const sepConfig: SepConfig = {
  mu: MU,
  r0Km: 6778,
  rfKm: 8000,
  thrustN: 2,
  massKg: 2000,
  ispS: 3000,
};
const sepArcs: SepArc[] = [
  { throttle: 1, angleRad: 0 },
  { throttle: 0.8, angleRad: 0.15 },
  { throttle: 0.6, angleRad: 0.3 },
  { throttle: 0.9, angleRad: 0.1 },
  { throttle: 0.5, angleRad: -0.1 },
];
const SEP_DURATION_S = 5 * 86400;
const SEP_DT_S = 300;

const lunarConfig: LunarLandingConfig = {
  initialState: { positionM: [6000, 3000, 2200], velocityMS: [-45, -25, -30], massKg: 1500 },
  dryMassKg: 700,
  thrustMaxN: 16000,
  thrustMinN: 1000,
  ispS: 311,
  nodes: 8,
  admmIterations: 120,
  admmTolerance: 1e-3,
  rhoPosition: 10,
  glideslopeFromVerticalDeg: 85,
  polishIterations: 0,
};
const LUNAR_TF_S = 300;

const SQRT3 = Math.sqrt(3);
const TETRAHEDRON: RelaySite[] = [
  { id: 'A', positionKm: [1000 / SQRT3, 1000 / SQRT3, 1000 / SQRT3] },
  { id: 'B', positionKm: [1000 / SQRT3, -1000 / SQRT3, -1000 / SQRT3] },
  { id: 'C', positionKm: [-1000 / SQRT3, 1000 / SQRT3, -1000 / SQRT3] },
  { id: 'D', positionKm: [-1000 / SQRT3, -1000 / SQRT3, 1000 / SQRT3] },
];

const LINK: LinkBudgetConfig = {
  transmitPowerDbW: 10,
  transmitGainDb: 38,
  receiveGainDb: 32,
  frequencyGHz: 26.5,
  rangeKm: 400_000,
  systemLossDb: 3,
  noiseFigureDb: 2.5,
  bandwidthHz: 2e6,
  dataRateBps: 64e3,
  requiredEbN0Db: 4.5,
  ldpcCodingGainDb: 6.2,
  implementationMarginDb: 1.5,
};

function buildFixture() {
  const multiRevLambert = lambertInputs.map((input) => {
    const solution = solveLambertMultiRev(input.r1 as [number, number, number], input.r2 as [number, number, number], input.tof, input.mu, {
      revolutions: input.revolutions,
      branch: input.branch,
    });
    if (!solution) throw new Error(`lambert case failed: ${JSON.stringify(input)}`);
    return {
      ...input,
      expected: {
        v1: solution.v1,
        v2: solution.v2,
        z: solution.z,
        tofDerivative: solution.tofDerivative,
        transferAngleRad: solution.transferAngleRad,
      },
    };
  });
  const sep = propagateSep(sepConfig, sepArcs, SEP_DURATION_S, SEP_DT_S);
  const lunar = solveLunarLandingFixedTime(lunarConfig, LUNAR_TF_S);
  return {
    version: 1,
    tolerance: 1e-9,
    multiRevLambert,
    sep: [
      {
        config: sepConfig,
        arcs: sepArcs,
        durationS: SEP_DURATION_S,
        dtS: SEP_DT_S,
        expected: { final: sep.final, deltaVKmS: sep.deltaV },
      },
    ],
    lunarLanding: [
      {
        config: lunarConfig,
        timeOfFlightS: LUNAR_TF_S,
        expected: {
          U: lunar.U,
          X: lunar.X,
          propellantKg: lunar.propellantKg,
          terminalPositionErrorM: lunar.terminalPositionErrorM,
          terminalVelocityMS: lunar.terminalVelocityMS,
          maxConeViolation: lunar.maxConeViolation,
          maxGlideslopeViolationM: lunar.maxGlideslopeViolationM,
        },
      },
    ],
    navLink: {
      dop: [
        {
          userKm: [0, 0, 0],
          relays: TETRAHEDRON,
          elevationMaskDeg: -90,
          expected: relayDop([0, 0, 0], TETRAHEDRON, -90),
        },
      ],
      link: [{ config: LINK, expected: linkBudget(LINK) }],
    },
  };
}

describe('shared astro-vectors fixture', () => {
  it('matches the TypeScript implementations exactly', () => {
    const fixture = buildFixture();
    if (process.env.GENERATE_ASTRO_VECTORS === '1') {
      mkdirSync('shared', { recursive: true });
      writeFileSync('shared/astro-vectors.json', `${JSON.stringify(fixture, null, 2)}\n`);
    }
    const stored = JSON.parse(readFileSync('shared/astro-vectors.json', 'utf8')) as unknown;
    expect(stored).toEqual(fixture);
  });
});
