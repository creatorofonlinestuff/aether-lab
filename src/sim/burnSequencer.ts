import { add, cross, normalize, scale } from './vec';
import { elementsAtTime, stateFromElements, stateToElements } from './orbit';
import type { MissionSat } from './constellations';

export type BurnDirection = 'prograde' | 'retrograde' | 'normal';

export interface BurnCommand {
  id: number;
  at: number;
  kind: 'burn';
  direction: BurnDirection;
  dv: number;
  executed: boolean;
  raw: string;
}

export interface DeployCommand {
  id: number;
  at: number;
  kind: 'deploy';
  payloadName: string;
  executed: boolean;
  raw: string;
}

export type ScriptCommand = BurnCommand | DeployCommand;

export interface ParseResult {
  commands: ScriptCommand[];
  errors: string[];
}

function parseTimestamp(token: string): number | null {
  const raw = token.toUpperCase().replace(/^T\+/, '').replace(/S$/, '');
  if (/^\d+(\.\d+)?$/.test(raw)) return parseFloat(raw);
  const parts = raw.split(':').map((p) => Number(p));
  if (parts.some((p) => !Number.isFinite(p) || p < 0)) return null;
  if (parts.length === 2) return parts[0] * 60 + parts[1];
  if (parts.length === 3) return parts[0] * 3600 + parts[1] * 60 + parts[2];
  return null;
}

/**
 * Maneuver DSL.
 *   AT T+00:14:20 BURN PROGRADE 420.5 m/s;
 *   AT T+00:20:00 BURN NORMAL -120 m/s;
 *   DEPLOY PAYLOAD "AETHER-1";
 * Statements without an AT marker inherit the previous timestamp.
 */
export function parseBurnScript(source: string, startId = 1): ParseResult {
  const commands: ScriptCommand[] = [];
  const errors: string[] = [];
  const statements = source
    .split(/[\n;]+/)
    .map((s) => s.trim())
    .filter(Boolean);
  let lastAt = 0;
  let id = startId;

  statements.forEach((statement, index) => {
    const tokens = statement.split(/\s+/);
    let cursor = 0;
    let at = lastAt;
    if (tokens[cursor]?.toUpperCase() === 'AT') {
      const timeToken = tokens[cursor + 1] ?? '';
      const parsed = parseTimestamp(timeToken);
      if (parsed === null) {
        errors.push(`Statement ${index + 1}: invalid timestamp "${timeToken}"`);
        return;
      }
      at = parsed;
      lastAt = at;
      cursor += 2;
    }
    const verb = tokens[cursor]?.toUpperCase();
    if (verb === 'BURN') {
      const direction = tokens[cursor + 1]?.toLowerCase() as BurnDirection;
      if (!['prograde', 'retrograde', 'normal'].includes(direction)) {
        errors.push(`Statement ${index + 1}: unknown burn direction "${tokens[cursor + 1] ?? ''}"`);
        return;
      }
      const dv = Number(tokens[cursor + 2]?.replace(/M\/S$/i, ''));
      if (!Number.isFinite(dv)) {
        errors.push(`Statement ${index + 1}: invalid delta-v`);
        return;
      }
      if (direction !== 'normal' && dv <= 0) {
        errors.push(`Statement ${index + 1}: prograde/retrograde delta-v must be > 0`);
        return;
      }
      if (direction === 'normal' && dv === 0) {
        errors.push(`Statement ${index + 1}: normal delta-v must be non-zero`);
        return;
      }
      commands.push({ id: id++, at, kind: 'burn', direction, dv, executed: false, raw: statement });
    } else if (verb === 'DEPLOY') {
      const rest = tokens.slice(cursor + 1);
      const filtered = rest.filter((t) => !/^PAYLOAD$/i.test(t));
      const name = filtered.join(' ').replace(/^["']|["']$/g, '') || 'PAYLOAD';
      commands.push({ id: id++, at, kind: 'deploy', payloadName: name, executed: false, raw: statement });
    } else {
      errors.push(`Statement ${index + 1}: expected BURN or DEPLOY`);
    }
  });

  return { commands, errors };
}

export interface BurnContext {
  time: number;
  sats: MissionSat[];
  selectedId: string;
  deploy: (parent: MissionSat, name: string, t: number) => void;
  log: (message: string, level: 'info' | 'burn' | 'warn' | 'danger') => void;
}

/** Apply all due, unexecuted commands to the selected satellite. */
export function executeDueCommands(commands: ScriptCommand[], ctx: BurnContext): number {
  const sat = ctx.sats.find((s) => s.id === ctx.selectedId && s.alive);
  if (!sat) return 0;
  let executed = 0;
  for (const command of commands) {
    if (command.executed || command.at > ctx.time) continue;
    if (command.kind === 'burn') {
      const el = elementsAtTime(sat.orbit, ctx.time);
      const { r, v } = stateFromElements(el);
      const speed = Math.hypot(v[0], v[1], v[2]);
      const dvKmS = command.dv / 1000;
      let dvVector;
      if (command.direction === 'prograde') dvVector = scale(normalize(v), dvKmS);
      else if (command.direction === 'retrograde') dvVector = scale(normalize(v), -dvKmS);
      else dvVector = scale(normalize(cross(r, v)), dvKmS);
      const newV = add(v, dvVector);
      sat.orbit = stateToElements(r, newV, ctx.time);
      command.executed = true;
      executed++;
      const newSpeed = Math.hypot(newV[0], newV[1], newV[2]);
      ctx.log(
        `BURN ${command.direction.toUpperCase()} ${command.dv.toFixed(1)} m/s :: ${sat.name} |v| ${speed.toFixed(3)} -> ${newSpeed.toFixed(3)} km/s`,
        'burn',
      );
    } else {
      ctx.deploy(sat, command.payloadName, ctx.time);
      command.executed = true;
      executed++;
      ctx.log(`DEPLOY ${command.payloadName} from ${sat.name}`, 'info');
    }
  }
  return executed;
}

export function formatMissionTime(seconds: number): string {
  const s = Math.max(0, Math.floor(seconds));
  const h = Math.floor(s / 3600);
  const m = Math.floor((s % 3600) / 60);
  const sec = s % 60;
  return `T+${String(h).padStart(2, '0')}:${String(m).padStart(2, '0')}:${String(sec).padStart(2, '0')}`;
}
