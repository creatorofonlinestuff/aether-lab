import type { Descent6DofConfig } from '../poweredDescent6dof';

/** Shared 6-DOF powered-descent preset used by the unit, preset, Monte Carlo and Wasm parity suites. */
export const DESCENT_6DOF_CONFIG: Descent6DofConfig = {
  initialState: {
    positionM: [6000, 3000, 2200],
    velocityMS: [-45, -25, -30],
    attitude: [1, 0, 0, 0],
    angularVelocityRadS: [0, 0, 0],
    massKg: 1500,
    sloshM: [0, 0],
    sloshVelocityMS: [0, 0],
  },
  inertia: { dryMassKg: 700, inertiaKgM2: [2500, 2600, 1800], gimbalLeverM: 0.15, ispS: 311 },
  limits: { thrustMaxN: 16000, thrustMinN: 1000, gimbalMaxDeg: 12, tiltMaxDeg: 25, rateMaxDegS: 20, rcsTorqueMaxNm: 800 },
  slosh: { frequencyRadS: 1.9, dampingRatio: 0.08, massFraction: 0.15, leverM: 1.4, activeDampingGain: 120 },
  hazards: [
    { kind: 'cylinder', centerXy: [3200, 1600], radiusM: 520, topM: 1250 },
    { kind: 'cone', centerXy: [1600, 800], baseRadiusM: 260, heightM: 1400, slope: 0.28 },
  ],
  landingPadM: [0, 0, 0],
  nodes: 10,
  horizonS: 240,
  scpIterations: 8,
  admmIterations: 400,
  admmTolerance: 1e-4,
  rhoControl: 1,
  rhoPosition: 10,
  trustRegionInitialM: 500,
  hazardMarginM: 15,
  integrationSubsteps: 32,
  attitudeTimeConstantS: 6,
};
