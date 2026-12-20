import { G0 } from './constants';

export interface CopilotInput {
  propellantKg: number;
  dryMassKg: number;
  ispSeconds: number;
  requiredDeltaVMs: number;
  thermalMarginC: number;
  linkMarginDb: number;
  batterySoc: number;
  clockSeconds: number;
}

export interface CopilotPatch {
  command: string;
  rationale: string;
}

export interface CopilotResult {
  status: 'GO' | 'CAUTION' | 'NO-GO';
  margins: Record<string, number | string>;
  patches: CopilotPatch[];
  summary: string;
}

export const deltaVBudget = (propellantKg: number, dryMassKg: number, ispSeconds: number): number => {
  if (propellantKg <= 0 || dryMassKg <= 0 || ispSeconds <= 0) return 0;
  return ispSeconds * G0 * Math.log((dryMassKg + propellantKg) / dryMassKg);
};

const statusOf = (value: number, watch: number, critical: number): string =>
  value < critical ? 'CRITICAL' : value < watch ? 'WATCH' : 'NOMINAL';

/** TypeScript fallback mirroring /api/py/gnc_copilot. */
export function analyzeMargins(input: CopilotInput): CopilotResult {
  const available = deltaVBudget(input.propellantKg, input.dryMassKg, input.ispSeconds);
  const dvMargin = available - input.requiredDeltaVMs;
  const thermal = statusOf(input.thermalMarginC, 30, 10);
  const link = statusOf(input.linkMarginDb, 6, 3);
  const power = input.batterySoc < 0.2 ? 'CRITICAL' : input.batterySoc < 0.35 ? 'WATCH' : 'NOMINAL';
  const prop = dvMargin < 0 ? 'CRITICAL' : dvMargin < 25 ? 'WATCH' : 'NOMINAL';
  const statuses = [prop, thermal, link, power];
  const status = statuses.includes('CRITICAL') ? 'NO-GO' : statuses.includes('WATCH') ? 'CAUTION' : 'GO';
  const clock = Math.max(0, Math.floor(input.clockSeconds));
  const patches: CopilotPatch[] = [];
  if (dvMargin < 0) {
    patches.push({
      command: `AT T+${String(clock).padStart(5, '0')}s BURN PROGRADE ${Math.max(0, input.requiredDeltaVMs + dvMargin).toFixed(1)} m/s;`,
      rationale: `Trim the planned burn to the ${available.toFixed(0)} m/s the tank can deliver.`,
    });
  }
  if (link !== 'NOMINAL') {
    const trim = Math.min(30, Math.max(2, (6 - input.linkMarginDb) * 2));
    patches.push({
      command: `AT T+${String(clock + 60).padStart(5, '0')}s BURN NORMAL ${trim.toFixed(1)} m/s;`,
      rationale: 'Nudge the orbital plane toward the tracking station to recover link margin.',
    });
  }
  if (thermal !== 'NOMINAL') {
    const trim = Math.min(15, Math.max(1, (30 - input.thermalMarginC) * 0.8));
    patches.push({
      command: `AT T+${String(clock + 120).padStart(5, '0')}s BURN RETROGRADE ${trim.toFixed(1)} m/s;`,
      rationale: 'Lower the orbit slightly to shorten solar exposure and cool the bus.',
    });
  }
  if (power !== 'NOMINAL') {
    patches.push({
      command: `AT T+${String(clock + 180).padStart(5, '0')}s BURN RETROGRADE ${Math.min(10, Math.max(1, (0.35 - input.batterySoc) * 40)).toFixed(1)} m/s;`,
      rationale: 'Reduce duty-cycle demand by lowering the operational orbit.',
    });
  }
  return {
    status,
    margins: {
      deltaVAvailableMs: available,
      deltaVMarginMs: dvMargin,
      thermalMarginC: input.thermalMarginC,
      linkMarginDb: input.linkMarginDb,
      batterySoc: input.batterySoc,
      propellantStatus: prop,
      thermalStatus: thermal,
      linkStatus: link,
      powerStatus: power,
    },
    patches,
    summary: `${status}: propellant ${prop.toLowerCase()}, thermal ${thermal.toLowerCase()}, link ${link.toLowerCase()}, power ${power.toLowerCase()}.`,
  };
}
