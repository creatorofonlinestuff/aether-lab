import type { Descent6DofConfig } from './poweredDescent6dof';
import { LUNAR_SITES } from './lunarSites';

/** One selectable landing site with its complete 6-DOF configuration. */
export interface PlanetaryDescentSite {
  id: string;
  name: string;
  region: string;
  note: string;
  config: Descent6DofConfig;
}

export interface PlanetaryDescentBody {
  id: 'moon' | 'mars' | 'earth';
  name: string;
  tagline: string;
  sites: PlanetaryDescentSite[];
}

const MOON_BASE: Descent6DofConfig = {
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
  hazards: [],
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
  environment: { planet: 'moon', gravityMS2: 1.6249 },
};

const MARS_ENVIRONMENT: Descent6DofConfig['environment'] = {
  planet: 'mars',
  gravityMS2: 3.721,
  atmosphere: { densityKgM3: 0.02, scaleHeightM: 11100, speedOfSoundMS: 240 },
  aero: {
    dragCoefficient: 1.6,
    areaM2: 15,
    pitchMomentNmPa: 2e-4,
    gridFinAuthorityNmPa: 0,
    windMS: [6, 2, 0],
    gustAmplitudeMS: 3,
    gustFrequencyRadS: 0.15,
  },
};

const MARS_BASE: Descent6DofConfig = {
  initialState: {
    positionM: [7000, 3000, 6000],
    velocityMS: [-60, -25, -180],
    attitude: [1, 0, 0, 0],
    angularVelocityRadS: [0, 0, 0],
    massKg: 2400,
    sloshM: [0, 0],
    sloshVelocityMS: [0, 0],
  },
  inertia: { dryMassKg: 1400, inertiaKgM2: [5200, 5600, 3800], gimbalLeverM: 0.05, ispS: 320 },
  limits: { thrustMaxN: 32000, thrustMinN: 2000, gimbalMaxDeg: 12, tiltMaxDeg: 35, rateMaxDegS: 20, rcsTorqueMaxNm: 6000 },
  slosh: { frequencyRadS: 1.6, dampingRatio: 0.1, massFraction: 0.12, leverM: 1.8, activeDampingGain: 160 },
  hazards: [],
  landingPadM: [0, 0, 0],
  nodes: 10,
  horizonS: 240,
  scpIterations: 10,
  admmIterations: 400,
  admmTolerance: 1e-4,
  rhoControl: 1,
  rhoPosition: 10,
  trustRegionInitialM: 800,
  hazardMarginM: 20,
  integrationSubsteps: 32,
  attitudeTimeConstantS: 6,
  environment: MARS_ENVIRONMENT,
  terminalToleranceM: 0.15,
  terminalVelocityToleranceMS: 0.25,
};

const EARTH_ENVIRONMENT: Descent6DofConfig['environment'] = {
  planet: 'earth',
  gravityMS2: 9.80665,
  atmosphere: { densityKgM3: 1.225, scaleHeightM: 8500, speedOfSoundMS: 340 },
  aero: {
    dragCoefficient: 1.1,
    areaM2: 20,
    pitchMomentNmPa: 0.02,
    gridFinAuthorityNmPa: 10,
    windMS: [8, 3, 0],
    gustAmplitudeMS: 5,
    gustFrequencyRadS: 0.2,
  },
};

const EARTH_BASE: Descent6DofConfig = {
  initialState: {
    positionM: [4000, 1500, 2500],
    velocityMS: [-12, -6, -120],
    attitude: [1, 0, 0, 0],
    angularVelocityRadS: [0, 0, 0],
    massKg: 25000,
    sloshM: [0, 0],
    sloshVelocityMS: [0, 0],
  },
  inertia: { dryMassKg: 16000, inertiaKgM2: [1.2e6, 1.3e6, 0.9e6], gimbalLeverM: 0.15, ispS: 300 },
  limits: { thrustMaxN: 800000, thrustMinN: 150000, gimbalMaxDeg: 10, tiltMaxDeg: 20, rateMaxDegS: 20, rcsTorqueMaxNm: 120000 },
  slosh: { frequencyRadS: 1.2, dampingRatio: 0.1, massFraction: 0.1, leverM: 4, activeDampingGain: 800 },
  hazards: [],
  landingPadM: [0, 0, 0],
  nodes: 10,
  horizonS: 120,
  scpIterations: 10,
  admmIterations: 400,
  admmTolerance: 1e-4,
  rhoControl: 1,
  rhoPosition: 10,
  trustRegionInitialM: 600,
  hazardMarginM: 15,
  integrationSubsteps: 32,
  attitudeTimeConstantS: 6,
  environment: EARTH_ENVIRONMENT,
  terminalToleranceM: 0.15,
  terminalVelocityToleranceMS: 0.5,
};

const moonSites: PlanetaryDescentSite[] = LUNAR_SITES.map((site) => ({
  id: site.id,
  name: site.name,
  region: site.region,
  note: site.note,
  config: {
    ...MOON_BASE,
    gravityMS2: site.gravityMS2,
    hazards: site.hazards,
    initialState: {
      ...MOON_BASE.initialState,
      positionM: site.startPositionM,
      velocityMS: site.startVelocityMS,
    },
  },
}));

export const DESCENT_BODIES: PlanetaryDescentBody[] = [
  { id: 'moon', name: 'MOON', tagline: 'Vacuum powered descent · LCvx + 6-DOF SCvx', sites: moonSites },
  {
    id: 'mars',
    name: 'MARS EDL',
    tagline: 'CO₂ atmosphere · drag + retropropulsion transition',
    sites: [
      {
        id: 'jezero',
        name: 'Jezero Crater Delta',
        region: 'Mars · 18.44° N, 77.45° E · paleolake delta',
        note: 'Crater-rim scarp and delta boulders; supersonic retropropulsion through the terminal descent.',
        config: {
          ...MARS_BASE,
          hazards: [
            { kind: 'cone', centerXy: [3400, 3400], baseRadiusM: 620, heightM: 1600, slope: 0.32 },
            { kind: 'cylinder', centerXy: [1500, -900], radiusM: 320, topM: 900 },
          ],
        },
      },
      {
        id: 'olympus',
        name: 'Olympus Mensa',
        region: 'Mars · 18.65° N, 226.2° E · volcanic plateau',
        note: 'Lava-tube skylights and ejecta blocks; thin-air high-altitude approach.',
        config: {
          ...MARS_BASE,
          initialState: { ...MARS_BASE.initialState, positionM: [6400, 2800, 5200], velocityMS: [-50, -20, -160] },
          hazards: [
            { kind: 'cylinder', centerXy: [2800, -1400], radiusM: 520, topM: 1200 },
            { kind: 'cone', centerXy: [1300, 1500], baseRadiusM: 280, heightM: 1000, slope: 0.24 },
          ],
        },
      },
    ],
  },
  {
    id: 'earth',
    name: 'EARTH VTVL',
    tagline: 'Dense atmosphere · grid fins + wind gusts · ASDS hoverslam',
    sites: [
      {
        id: 'asds',
        name: 'ASDS Drone Ship',
        region: 'Earth · Atlantic recovery zone · sea-level atmosphere',
        note: 'Suicide-burn terminal guidance onto a moving drone ship with gusting crosswind.',
        config: {
          ...EARTH_BASE,
          hazards: [
            { kind: 'cylinder', centerXy: [900, -600], radiusM: 140, topM: 500 },
            { kind: 'cone', centerXy: [-400, -500], baseRadiusM: 180, heightM: 400, slope: 0.2 },
          ],
        },
      },
      {
        id: 'vtvl-pad',
        name: 'Cape VTVL Pad',
        region: 'Earth · Cape Canaveral · coastal landing zone',
        note: 'Concrete pad with a lightning tower and adjacent scrub hazard.',
        config: {
          ...EARTH_BASE,
          initialState: { ...EARTH_BASE.initialState, positionM: [3600, 1200, 2200], velocityMS: [-10, -4, -105] },
          hazards: [
            { kind: 'cylinder', centerXy: [-900, 500], radiusM: 120, topM: 600 },
            { kind: 'cone', centerXy: [-1400, -700], baseRadiusM: 220, heightM: 350, slope: 0.18 },
          ],
        },
      },
    ],
  },
];

export const findBody = (id: string): PlanetaryDescentBody =>
  DESCENT_BODIES.find((body) => body.id === id) ?? DESCENT_BODIES[0];
