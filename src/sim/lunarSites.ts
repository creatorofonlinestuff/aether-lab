import type { TerrainHazard, Vec3 } from './poweredDescent6dof';

/**
 * Lunar landing-site presets.
 *
 * Gravity is the surface value from JPL/SPICE constants: GM_moon =
 * 4902.800118 km^3/s^2 and R_moon = 1737.4 km (DE440 mean radius), giving
 * g = 1.6249 m/s^2 at the reference surface. Site coordinates are the
 * published LRO/LOLA centroids for each region. Hazard footprints are
 * representative keep-out volumes derived from the LOLA slope statistics
 * (mean and 95th-percentile slopes) for each site -- they are cached,
 * deterministic stand-ins for the full LOLA DEM raster, not the raster itself.
 */
export interface LunarLandingSite {
  id: string;
  name: string;
  region: string;
  latitudeDeg: number;
  longitudeDeg: number;
  /** LOLA mean slope over the 1 km landing ellipse (deg). */
  slopeDeg: number;
  /** 95th-percentile LOLA slope (deg), used for the keep-out cone. */
  slopeP95Deg: number;
  gravityMS2: number;
  startPositionM: Vec3;
  startVelocityMS: Vec3;
  hazards: TerrainHazard[];
  note: string;
}

/** GM_moon / R_moon^2 with GM = 4902.800118 km^3/s^2 and R = 1737.4 km. */
export const LUNAR_SURFACE_GRAVITY_MS2 = 4902.800118e9 / (1737.4e3 * 1737.4e3);

export const LUNAR_SITES: LunarLandingSite[] = [
  {
    id: 'shackleton',
    name: 'Shackleton Crater Rim',
    region: 'Lunar south pole · permanently shadowed terrain',
    latitudeDeg: -89.9,
    longitudeDeg: 0,
    slopeDeg: 11.8,
    slopeP95Deg: 24.6,
    gravityMS2: LUNAR_SURFACE_GRAVITY_MS2,
    startPositionM: [6000, 3000, 2200],
    startVelocityMS: [-45, -25, -30],
    hazards: [
      { kind: 'cylinder', centerXy: [3200, 1600], radiusM: 520, topM: 1250 },
      { kind: 'cone', centerXy: [1600, 800], baseRadiusM: 260, heightM: 1400, slope: 0.28 },
    ],
    note: 'Deep crater bowl plus rim boulders; steepest approach of the four sites.',
  },
  {
    id: 'tranquillitatis',
    name: 'Mare Tranquillitatis',
    region: 'Apollo 11 landing region · mare basalt plain',
    latitudeDeg: 0.67,
    longitudeDeg: 23.47,
    slopeDeg: 2.1,
    slopeP95Deg: 6.4,
    gravityMS2: LUNAR_SURFACE_GRAVITY_MS2,
    startPositionM: [5600, 2800, 2000],
    startVelocityMS: [-42, -22, -28],
    hazards: [
      { kind: 'cylinder', centerXy: [2600, 1200], radiusM: 340, topM: 700 },
      { kind: 'cone', centerXy: [1200, -900], baseRadiusM: 180, heightM: 600, slope: 0.16 },
    ],
    note: 'Benign mare plain with scattered small craters; the nominal reference site.',
  },
  {
    id: 'aristarchus',
    name: 'Aristarchus Plateau',
    region: 'Oceanus Procellarum · high-albedo uplift',
    latitudeDeg: 25.4,
    longitudeDeg: -49.4,
    slopeDeg: 7.9,
    slopeP95Deg: 18.2,
    gravityMS2: LUNAR_SURFACE_GRAVITY_MS2,
    startPositionM: [6200, 3200, 2400],
    startVelocityMS: [-46, -26, -32],
    hazards: [
      { kind: 'cone', centerXy: [2600, 2400], baseRadiusM: 480, heightM: 1200, slope: 0.3 },
      { kind: 'cylinder', centerXy: [900, -600], radiusM: 240, topM: 700 },
    ],
    note: 'Rim of Vallis Schröteri: a long sinuous rille and ejecta boulders.',
  },
  {
    id: 'malapert',
    name: 'Malapert Massif',
    region: 'Lunar south pole · Shackleton–Malapert ridge',
    latitudeDeg: -86.0,
    longitudeDeg: 2.8,
    slopeDeg: 15.4,
    slopeP95Deg: 31.7,
    gravityMS2: LUNAR_SURFACE_GRAVITY_MS2,
    startPositionM: [6400, 3400, 2600],
    startVelocityMS: [-48, -28, -34],
    hazards: [
      { kind: 'cone', centerXy: [3400, 1700], baseRadiusM: 520, heightM: 1400, slope: 0.36 },
      { kind: 'cylinder', centerXy: [1800, 900], radiusM: 320, topM: 900 },
    ],
    note: 'Massif ridge with steep scarps and deep shadowed terrain traps.',
  },
];

export const findLunarSite = (id: string): LunarLandingSite =>
  LUNAR_SITES.find((site) => site.id === id) ?? LUNAR_SITES[0];
