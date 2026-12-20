import { DEG } from './constants';
import { makeSat, navicConstellation, walkerDeltaConstellation, type MissionSat } from './constellations';

export type PresetId = 'navic' | 'leo-mesh' | 'hohmann' | 'kessler' | 'lunar';

export interface PresetConfig {
  id: PresetId;
  name: string;
  code: string;
  subtitle: string;
  description: string;
  accent: string;
  islRangeKm: number;
  routeChain: string[];
  cameraDistance: number;
  defaultWarp: number;
  build: (epoch: number) => MissionSat[];
}

function hohmannMission(epoch: number): MissionSat[] {
  return [
    makeSat('AETHER-T1', { a: 6778.1, e: 0.0008, i: 28.5 * DEG, raan: 40 * DEG, argp: 0, M: 0, epoch }, 'transfer', '#f5a742', 2400),
  ];
}

function kesslerMission(epoch: number): MissionSat[] {
  const shell = walkerDeltaConstellation(4, 15, 780, 86, epoch, '#ff5c7a').map((s) => ({ ...s, kind: 'kessler' as const }));
  const extra = walkerDeltaConstellation(2, 5, 1050, 99.2, epoch, '#ff8f6b').map((s) => ({ ...s, kind: 'kessler' as const }));
  return [...shell, ...extra];
}

export const PRESETS: PresetConfig[] = [
  {
    id: 'navic',
    name: 'NavIC / IRNSS',
    code: 'MISSION-01',
    subtitle: 'Regional navigation constellation',
    description: '3 geostationary + 4 inclined geosynchronous satellites delivering precision positioning over India.',
    accent: '#f5a742',
    islRangeKm: 50000,
    routeChain: ['sdsc', 'svalbard'],
    cameraDistance: 55,
    defaultWarp: 600,
    build: navicConstellation,
  },
  {
    id: 'leo-mesh',
    name: 'Global LEO Laser-Mesh',
    code: 'MISSION-02',
    subtitle: '120-satellite Walker Delta',
    description: 'Multi-plane LEO constellation routing intercontinental packets over optical inter-satellite links.',
    accent: '#4fd8ff',
    islRangeKm: 4200,
    routeChain: ['gurugram', 'newyork', 'tokyo'],
    cameraDistance: 17,
    defaultWarp: 120,
    build: (epoch) => walkerDeltaConstellation(6, 20, 550, 53, epoch),
  },
  {
    id: 'hohmann',
    name: 'Hohmann Transfer',
    code: 'MISSION-03',
    subtitle: 'GEO insertion burn planner',
    description: 'Interactive prograde / normal burn vectors morphing the transfer ellipse in real time.',
    accent: '#f5a742',
    islRangeKm: 6000,
    routeChain: ['sdsc', 'kourou'],
    cameraDistance: 30,
    defaultWarp: 120,
    build: hohmannMission,
  },
  {
    id: 'kessler',
    name: 'Kessler Cascade',
    code: 'MISSION-04',
    subtitle: 'Debris collision cascade',
    description: 'Trigger a hypervelocity breakup and watch fragments propagate, decay and trigger secondary collisions.',
    accent: '#ff5c7a',
    islRangeKm: 3500,
    routeChain: ['gurugram', 'tokyo'],
    cameraDistance: 18,
    defaultWarp: 600,
    build: kesslerMission,
  },
  {
    id: 'lunar',
    name: 'Lunar Free-Return',
    code: 'MISSION-05',
    subtitle: 'Chandrayaan CR3BP translunar',
    description: 'RK45-integrated Earth-Moon free return with lunar SOI entry, periselene, re-entry corridor, G-load and thermal metrics.',
    accent: '#c98a5e',
    islRangeKm: 1000,
    routeChain: [],
    cameraDistance: 45,
    defaultWarp: 7200,
    build: () => [],
  },
];

export const presetById = (id: PresetId): PresetConfig => PRESETS.find((p) => p.id === id) ?? PRESETS[0];
