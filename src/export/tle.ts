import type { Orbit } from '../sim/orbit';
import { MU_EARTH, R_EARTH, RAD, DEG } from '../sim/constants';
import type { MissionSat } from '../sim/constellations';

export function tleChecksum(line: string): number {
  let sum = 0;
  for (const ch of line) {
    if (ch >= '0' && ch <= '9') sum += Number(ch);
    else if (ch === '-') sum += 1;
  }
  return sum % 10;
}

const pad = (value: number, width: number, decimals = 0): string =>
  value.toFixed(decimals).padStart(width, '0');

export interface TleOptions {
  noradId?: number;
  classification?: string;
  internationalDesignator?: string;
  epochYear?: number;
  epochDay?: number;
  elementNumber?: number;
  revolution?: number;
}

/** Format an osculating orbit as a NORAD two-line element set (69-char lines). */
export function orbitToTle(name: string, orbit: Orbit, options: TleOptions = {}): [string, string, string] {
  const norad = options.noradId ?? 90000;
  const intl = (options.internationalDesignator ?? '26001A  ').padEnd(8).slice(0, 8);
  const epochYear = options.epochYear ?? 26;
  const epochDay = options.epochDay ?? 1.0;
  const meanMotionRadS = Math.sqrt(398600.4418 / orbit.a ** 3);
  const meanMotionRevDay = (meanMotionRadS * 86400) / (2 * Math.PI);
  const incl = orbit.i * RAD;
  const raan = ((orbit.raan * RAD) % 360 + 360) % 360;
  const argp = ((orbit.argp * RAD) % 360 + 360) % 360;
  const meanAnomaly = ((orbit.M * RAD) % 360 + 360) % 360;
  const eccentricity = Math.min(0.9999999, Math.max(0, orbit.e));
  const eccDigits = Math.round(eccentricity * 1e7).toString().padStart(7, '0');

  const line1NoSum =
    `1 ${pad(norad, 5)}U ${intl} ${String(epochYear).padStart(2, '0')}${epochDay.toFixed(8).padStart(12, '0')}` +
    `  .00000000  00000-0  00000-0 0 ${pad(options.elementNumber ?? 999, 4)}`;
  const line1 = `${line1NoSum}${tleChecksum(line1NoSum)}`;

  const line2NoSum =
    `2 ${pad(norad, 5)} ${incl.toFixed(4).padStart(8)} ${raan.toFixed(4).padStart(8)} ` +
    `${eccDigits} ${argp.toFixed(4).padStart(8)} ${meanAnomaly.toFixed(4).padStart(8)} ` +
    `${meanMotionRevDay.toFixed(8).padStart(11)}${pad(options.revolution ?? 1, 5)}`;
  const line2 = `${line2NoSum}${tleChecksum(line2NoSum)}`;

  return [`0 ${name.slice(0, 24).toUpperCase().padEnd(24)}`, line1, line2];
}

export function constellationToTle(sats: MissionSat[], baseNorad = 90200): string {
  const lines: string[] = [];
  sats.forEach((sat, index) => {
    const [name, l1, l2] = orbitToTle(sat.name, sat.orbit, { noradId: baseNorad + index, elementNumber: index + 1 });
    lines.push(name, l1, l2);
  });
  return lines.join('\n');
}

export function exportMissionJson(data: unknown): string {
  return JSON.stringify(
    { format: 'aetherlab-mission', version: 2, exportedAt: new Date().toISOString(), earthRadiusKm: R_EARTH, data },
    null,
    2,
  );
}

export interface ParsedTle {
  name: string;
  noradId: number;
  orbit: Orbit;
}

/** Parse one or more NORAD two-line element sets back into osculating orbits. */
export function parseTle(text: string): ParsedTle[] {
  const lines = text
    .split(/\r?\n/)
    .map((line) => line.replace(/\s+$/, ''))
    .filter((line) => line.length > 0);
  const parsed: ParsedTle[] = [];
  let index = 0;
  while (index < lines.length) {
    let name = 'IMPORTED';
    if (!lines[index].startsWith('1 ') && !lines[index].startsWith('2 ')) {
      name = lines[index].replace(/^0\s+/, '').trim() || 'IMPORTED';
      index++;
    }
    if (index + 1 >= lines.length) break;
    const line1 = lines[index];
    const line2 = lines[index + 1];
    if (!line1.startsWith('1 ') || !line2.startsWith('2 ')) {
      index++;
      continue;
    }
    const noradId = Number.parseInt(line1.slice(2, 7), 10);
    const epochYear = Number.parseInt(line1.slice(18, 20), 10);
    const epochDay = Number.parseFloat(line1.slice(20, 32));
    const inclination = Number.parseFloat(line2.slice(8, 16)) * DEG;
    const raan = Number.parseFloat(line2.slice(17, 25)) * DEG;
    const eccentricity = Number.parseFloat(`0.${line2.slice(26, 33).trim()}`);
    const argp = Number.parseFloat(line2.slice(34, 42)) * DEG;
    const meanAnomaly = Number.parseFloat(line2.slice(43, 51)) * DEG;
    const meanMotionRevDay = Number.parseFloat(line2.slice(52, 63));
    const valid = [inclination, raan, eccentricity, argp, meanAnomaly, meanMotionRevDay].every(
      (value) => Number.isFinite(value),
    );
    if (valid && meanMotionRevDay > 0) {
      const n = (meanMotionRevDay * 2 * Math.PI) / 86400;
      const a = Math.cbrt(MU_EARTH / (n * n));
      if (a > R_EARTH) {
        const epoch =
          (Number.isFinite(epochYear) ? 2000 + epochYear - 2000 : 26) * 365.25 * 86400 +
          (Number.isFinite(epochDay) ? epochDay - 1 : 0) * 86400;
        parsed.push({
          name,
          noradId: Number.isFinite(noradId) ? noradId : 90000,
          orbit: { a, e: Math.min(eccentricity, 0.999), i: inclination, raan, argp, M: meanAnomaly, epoch },
        });
      }
    }
    index += 2;
  }
  return parsed;
}
