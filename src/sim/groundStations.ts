import { DEG, R_EARTH } from './constants';
import type { Vec3 } from './vec';

export interface GroundStation {
  id: string;
  name: string;
  short: string;
  lat: number;
  lon: number;
  altKm: number;
  role: 'station' | 'endpoint';
  country: string;
}

export const GROUND_STATIONS: GroundStation[] = [
  { id: 'sdsc', name: 'SDSC SHAR, Sriharikota', short: 'SDSC', lat: 13.7199, lon: 80.2304, altKm: 0.03, role: 'station', country: 'IN' },
  { id: 'istrac', name: 'ISTRAC, Bengaluru', short: 'ISTRAC', lat: 12.9716, lon: 77.5946, altKm: 0.84, role: 'station', country: 'IN' },
  { id: 'kourou', name: 'Guiana Space Centre, Kourou', short: 'KOUROU', lat: 5.1597, lon: -52.6503, altKm: 0.01, role: 'station', country: 'GF' },
  { id: 'ccsfs', name: 'Cape Canaveral SFS', short: 'CCSFS', lat: 28.4918, lon: -80.5778, altKm: 0.003, role: 'station', country: 'US' },
  { id: 'svalbard', name: 'Svalbard Satellite Station', short: 'SVALSAT', lat: 78.2297, lon: 15.3897, altKm: 0.5, role: 'station', country: 'NO' },
  { id: 'gurugram', name: 'Gurugram Uplink', short: 'GUR', lat: 28.4595, lon: 77.0266, altKm: 0.22, role: 'endpoint', country: 'IN' },
  { id: 'newyork', name: 'New York Uplink', short: 'NYC', lat: 40.7128, lon: -74.006, altKm: 0.01, role: 'endpoint', country: 'US' },
  { id: 'tokyo', name: 'Tokyo Uplink', short: 'TYO', lat: 35.6762, lon: 139.6503, altKm: 0.04, role: 'endpoint', country: 'JP' },
];

export const stationById = (id: string): GroundStation | undefined =>
  GROUND_STATIONS.find((s) => s.id === id);

/** Earth-Centered Earth-Fixed position of a ground station (km). */
export function groundStationEcef(station: GroundStation, earthRadius = R_EARTH): Vec3 {
  const lat = station.lat * DEG;
  const lon = station.lon * DEG;
  const r = earthRadius + station.altKm;
  return [r * Math.cos(lat) * Math.cos(lon), r * Math.cos(lat) * Math.sin(lon), r * Math.sin(lat)];
}
