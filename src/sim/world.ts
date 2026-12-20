import { RAD, R_EARTH } from './constants';
import {
  apogeePerigee,
  eciToEcef,
  elementsAtTime,
  orbitalPeriod,
  stateFromElements,
  stateToElements,
  type Orbit,
} from './orbit';
import { groundStationEcef, stationById } from './groundStations';
import { makeSat, samplePath, type MissionSat } from './constellations';
import { presetById, type PresetId } from './presets';
import { hasLineOfSight, routeBetween, type RouteResult } from './meshRouter';
import { executeDueCommands, parseBurnScript, type ScriptCommand } from './burnSequencer';
import { generateBreakup, propagateDebris, type DebrisBody } from './kessler';
import { add, clamp, cross, norm, scale, sub, type Vec3 } from './vec';
import { sunDirectionAt } from './sun';
import { eclipseFactor, initialPower, stepPower, type PowerTelemetry } from './doppler';
import {
  FREE_RETURN_TLI_VY_KM_S,
  simulateLunarFreeReturn,
  type LunarMetrics,
  type LunarMission,
} from './lunar';

export type EventKind = 'info' | 'burn' | 'warn' | 'danger' | 'route' | 'system';

export interface SimEvent {
  id: number;
  t: number;
  kind: EventKind;
  message: string;
}

export interface IslLink {
  a: string;
  b: string;
  distanceKm: number;
  latencyMs: number;
}

export interface SatTelemetry {
  id: string;
  name: string;
  kind: string;
  color: string;
  alive: boolean;
  altitudeKm: number;
  speedKmS: number;
  aKm: number;
  e: number;
  inclinationDeg: number;
  raanDeg: number;
  argpDeg: number;
  periodMin: number;
  apogeeKm: number;
  perigeeKm: number;
  latDeg: number;
  lonDeg: number;
  power: PowerTelemetry | null;
}

export interface SatBrief {
  id: string;
  name: string;
  kind: string;
  color: string;
  alive: boolean;
}

export interface Snapshot {
  presetId: PresetId;
  presetName: string;
  clock: number;
  warp: number;
  running: boolean;
  sats: SatBrief[];
  selected: SatTelemetry | null;
  debrisTotal: number;
  debrisAlive: number;
  debrisDecayed: number;
  collisions: number;
  islLinks: number;
  routes: RouteResult[];
  events: SimEvent[];
  commands: ScriptCommand[];
  burnErrors: string[];
  lunarMetrics: LunarMetrics | null;
  lunarTliVyKmS: number;
  lunarPhase: string;
  kesslerCascade: boolean;
}

let eventId = 0;

export class MissionWorld {
  presetId: PresetId = 'navic';
  clock = 0;
  warp = 120;
  running = true;
  sats: MissionSat[] = [];
  debris: DebrisBody[] = [];
  selectedId = '';
  islRangeKm = 4200;
  routeChain: string[] = [];
  meshLinks: IslLink[] = [];
  routes: RouteResult[] = [];
  events: SimEvent[] = [];
  commands: ScriptCommand[] = [];
  burnErrors: string[] = [];
  previewOrbit: Orbit | null = null;
  collisions = 0;
  debrisCap = 4000;
  kesslerCascade = false;
  lunar: LunarMission | null = null;
  lunarVersion = 0;
  powerStates = new Map<string, PowerTelemetry>();

  private lastMeshReal = 0;
  private lastCollisionReal = 0;
  private lastPowerReal = 0;
  private lastPowerClock = 0;

  constructor(presetId: PresetId = 'navic') {
    this.loadPreset(presetId);
  }

  loadPreset(id: PresetId): void {
    const preset = presetById(id);
    this.presetId = id;
    this.clock = 0;
    this.warp = preset.defaultWarp;
    this.sats = preset.build(this.clock);
    this.debris = [];
    this.islRangeKm = preset.islRangeKm;
    this.routeChain = preset.routeChain;
    this.commands = [];
    this.burnErrors = [];
    this.previewOrbit = null;
    this.routes = [];
    this.meshLinks = [];
    this.collisions = 0;
    this.events = [];
    this.lunar = null;
    this.lunarVersion++;
    this.powerStates.clear();
    this.lastPowerClock = 0;
    this.selectedId = this.sats[0]?.id ?? '';
    if (id === 'lunar') this.buildLunarMission(FREE_RETURN_TLI_VY_KM_S, false);
    this.log(`MISSION LOADED :: ${preset.name}`, 'system');
    this.log(
      `${this.sats.length} spacecraft tracked · ISL range ${this.islRangeKm.toLocaleString()} km`,
      'info',
    );
    this.updateMesh(performance.now(), true);
  }

  /** Re-solve the CR3BP free return for a translunar injection speed. */
  buildLunarMission(vyKmS: number, logIt = true): void {
    this.lunar = simulateLunarFreeReturn(vyKmS, 1e-8);
    this.lunarVersion++;
    if (!this.lunar) {
      this.sats = [];
      return;
    }
    const first = this.lunar.points[0];
    const sat = makeSat(
      'CHANDRAYAAN-FR',
      stateToElements(first.r, first.v, 0),
      'lunar',
      '#c98a5e',
      2400,
    );
    sat.path = this.lunar.points.map((p) => ({ t: p.t, r: p.r, v: p.v }));
    this.sats = [sat];
    this.selectedId = sat.id;
    if (logIt) {
      this.log(
        `FREE-RETURN RE-SOLVED :: TLI ${vyKmS.toFixed(4)} km/s · periselene ${this.lunar.metrics.periseleneKm.toFixed(0)} km`,
        'system',
      );
    }
  }

  setLunarTli(vyKmS: number): void {
    if (this.presetId !== 'lunar') return;
    const keepClock = this.clock;
    this.buildLunarMission(vyKmS);
    this.clock = keepClock;
    this.powerStates.clear();
    this.lastPowerClock = keepClock;
  }

  private lunarPhase(): string {
    const mission = this.lunar;
    if (!mission || mission.points.length === 0) return '';
    let closest = mission.points[0];
    for (const p of mission.points) if (p.moonDistanceKm < closest.moonDistanceKm) closest = p;
    if (this.clock < closest.t - 3600) return 'OUTBOUND';
    if (this.clock < closest.t + 3600) return 'LUNAR ENCOUNTER';
    return 'RETURN COAST';
  }

  log(message: string, kind: EventKind = 'info'): void {
    this.events.unshift({ id: ++eventId, t: this.clock, kind, message });
    if (this.events.length > 120) this.events.length = 120;
  }

  setWarp(warp: number): void {
    this.warp = warp;
    this.log(`TIME WARP SET x${warp}`, 'system');
  }

  toggleRunning(): void {
    this.running = !this.running;
  }

  select(id: string): void {
    this.selectedId = id;
  }

  setPreviewOrbit(orbit: Orbit | null): void {
    this.previewOrbit = orbit;
  }

  satPositions(t: number): Map<string, Vec3> {
    const map = new Map<string, Vec3>();
    for (const sat of this.sats) {
      if (!sat.alive) continue;
      if (sat.path && sat.path.length > 0) {
        map.set(sat.id, samplePath(sat.path, t).r);
        continue;
      }
      const el = elementsAtTime(sat.orbit, t, { j2: true });
      map.set(sat.id, stateFromElements(el).r);
    }
    return map;
  }

  tick(dtRealSeconds: number): void {
    if (this.running) this.clock += dtRealSeconds * this.warp;
    this.executeCommands();
    const now = performance.now();
    if (this.running && now - this.lastMeshReal > 180) {
      this.updateMesh(now);
    }
    if ((this.presetId === 'kessler' || this.kesslerCascade) && this.running && now - this.lastCollisionReal > 400) {
      this.checkCollisions();
      this.lastCollisionReal = now;
    }
    if (this.running && now - this.lastPowerReal > 250) {
      this.updatePower();
      this.lastPowerReal = now;
    }
  }

  private updatePower(): void {
    if (this.sats.length === 0) {
      this.lastPowerClock = this.clock;
      return;
    }
    const dtSim = clamp(this.clock - this.lastPowerClock, 1, 900);
    this.lastPowerClock = this.clock;
    const sun = sunDirectionAt(this.clock);
    const positions = this.satPositions(this.clock);
    for (const sat of this.sats) {
      if (!sat.alive) continue;
      const pos = positions.get(sat.id);
      if (!pos) continue;
      const eclipse = eclipseFactor(pos, sun);
      const previous = this.powerStates.get(sat.id) ?? initialPower();
      this.powerStates.set(sat.id, stepPower(previous, dtSim, eclipse));
    }
  }

  private executeCommands(): void {
    if (this.commands.length === 0) return;
    executeDueCommands(this.commands, {
      time: this.clock,
      sats: this.sats,
      selectedId: this.selectedId,
      deploy: (parent, name, t) => this.deployPayload(parent, name, t),
      log: (message, level) => this.log(message, level),
    });
  }

  private deployPayload(parent: MissionSat, name: string, t: number): void {    const el = elementsAtTime(parent.orbit, t);
    const child: MissionSat = {
      id: `PAY-${this.sats.length + 1}-${Math.floor(t)}`,
      name,
      kind: 'payload',
      color: '#34d399',
      massKg: 120,
      alive: true,
      orbit: {
        ...el,
        a: el.a + 0.5,
        e: Math.min(0.01, el.e + 0.0008),
        i: el.i + 0.02,
        M: el.M + 0.15,
        epoch: t,
      },
    };
    this.sats.push(child);
  }

  /** Merge imported TLE objects into the active constellation. */
  addImportedSatellites(imported: { name: string; orbit: Orbit }[]): number {
    if (imported.length === 0) return 0;
    const created = imported.map((entry) =>
      makeSat(entry.name, entry.orbit, 'payload', '#34d399', 400),
    );
    this.sats.push(...created);
    this.selectedId = created[0].id;
    this.log(`TLE IMPORT :: ${created.length} object(s) merged into ${this.presetId.toUpperCase()}`, 'system');
    this.updateMesh(performance.now(), true);
    return created.length;
  }

  scheduleScript(source: string): { ok: boolean; errors: string[] } {
    const startId = this.commands.reduce((max, c) => Math.max(max, c.id), 0) + 1;
    const result = parseBurnScript(source, startId);
    this.burnErrors = result.errors;
    if (result.commands.length > 0) {
      this.commands.push(...result.commands);
      this.log(`${result.commands.length} maneuver(s) armed on the flight computer`, 'burn');
    }
    if (result.errors.length > 0) {
      this.log(`FLIGHT COMPUTER REJECTED ${result.errors.length} statement(s)`, 'warn');
    }
    return { ok: result.errors.length === 0, errors: result.errors };
  }

  applyPlannedBurn(dvProgradeMs: number, dvNormalMs: number): void {
    const sat = this.sats.find((s) => s.id === this.selectedId && s.alive);
    if (!sat) return;
    const el = elementsAtTime(sat.orbit, this.clock);
    const { r, v } = stateFromElements(el);
    const dvP = scale(v, dvProgradeMs / 1000 / norm(v));
    const hHat = scale(cross(r, v), 1 / norm(cross(r, v)));
    const dvN = scale(hHat, dvNormalMs / 1000);
    const newV = add(v, add(dvP, dvN));
    sat.orbit = stateToElements(r, newV, this.clock);
    this.log(
      `MANEUVER EXECUTED :: prograde ${dvProgradeMs.toFixed(0)} m/s · normal ${dvNormalMs.toFixed(0)} m/s on ${sat.name}`,
      'burn',
    );
  }

  setKesslerCascade(enabled: boolean): void {
    this.kesslerCascade = enabled;
    this.log(`KESSLER CASCADE ${enabled ? 'ARMED' : 'DISARMED'} :: conjunction screening ${enabled ? 'active' : 'standby'}`, enabled ? 'warn' : 'system');
  }

  /** Replace the live constellation with a designed shell. */
  loadConstellation(sats: MissionSat[], label = 'WALKER SHELL'): void {
    if (sats.length === 0) return;
    this.sats = sats;
    this.selectedId = sats[0].id;
    this.debris = [];
    this.collisions = 0;
    this.previewOrbit = null;
    this.powerStates.clear();
    this.log(`CONSTELLATION LOADED :: ${label} · ${sats.length} spacecraft`, 'system');
    this.updateMesh(performance.now(), true);
  }

  triggerKesslerBreakup(): boolean {
    if (this.presetId !== 'kessler') return false;
    return this.injectBreakup();
  }

  /** Fragment the selected vehicle regardless of the active preset. */
  injectBreakup(targetId?: string): boolean {
    const target =
      this.sats.find((s) => s.id === (targetId ?? this.selectedId) && s.alive) ?? this.sats.find((s) => s.alive);
    if (!target) return false;
    const { r, v } = stateFromElements(elementsAtTime(target.orbit, this.clock));
    const fragments = generateBreakup(target.id, r, v, this.clock, 1400, Date.now() % 100000, 'primary');
    target.alive = false;
    this.debris.push(...fragments.slice(0, Math.max(0, this.debrisCap - this.debris.length)));
    this.log(`HYPERVELOCITY BREAKUP :: ${target.name} fragmented into ${fragments.length} tracked objects`, 'danger');
    this.log('KESSLER CASCADE ARMED :: propagating debris field', 'warn');
    this.checkCollisions();
    return true;
  }

  private checkCollisions(): void {
    if (this.debris.length === 0) return;
    const satPositions = this.satPositions(this.clock);
    const debrisPositions: { d: DebrisBody; p: Vec3 }[] = [];
    for (const d of this.debris) {
      if (!d.alive) continue;
      const p = propagateDebris(d, this.clock);
      if (!p) {
        d.alive = false;
        d.decayed = true;
        continue;
      }
      if (d.orbit.a * (1 - d.orbit.e) < R_EARTH + 70) {
        d.alive = false;
        d.decayed = true;
        continue;
      }
      debrisPositions.push({ d, p });
    }
    const hitRadiusKm = 60;
    let triggered = 0;
    for (const sat of this.sats) {
      if (!sat.alive || triggered >= 2) continue;
      const sp = satPositions.get(sat.id);
      if (!sp) continue;
      const hit = debrisPositions.find(
        ({ d, p }) => d.alive && Math.hypot(p[0] - sp[0], p[1] - sp[1], p[2] - sp[2]) < hitRadiusKm,
      );
      if (!hit) continue;
      sat.alive = false;
      hit.d.alive = false;
      triggered++;
      this.collisions++;
      const el = elementsAtTime(sat.orbit, this.clock);
      const { r, v } = stateFromElements(el);
      const secondary = generateBreakup(
        sat.id,
        r,
        v,
        this.clock + 1e-3,
        180,
        (Date.now() + this.collisions * 97) % 100000,
        'secondary',
      );
      this.debris.push(...secondary.slice(0, Math.max(0, this.debrisCap - this.debris.length)));
      this.log(`SECONDARY IMPACT :: debris struck ${sat.name} · ${secondary.length} new fragments`, 'danger');
    }
    if (triggered > 0) {
      this.log(`CASCADE STATE :: ${this.debris.filter((d) => d.alive).length} objects still tracked`, 'warn');
    }
  }

  updateMesh(now: number, force = false): void {
    if (!force && now - this.lastMeshReal < 180) return;
    this.lastMeshReal = now;
    const positions = this.satPositions(this.clock);
    const entries = [...positions.entries()].map(([id, pos]) => ({ id, pos }));

    const links: IslLink[] = [];
    for (let i = 0; i < entries.length; i++) {
      for (let j = i + 1; j < entries.length; j++) {
        const a = entries[i];
        const b = entries[j];
        const d = norm(sub(b.pos, a.pos));
        if (d > this.islRangeKm) continue;
        if (!hasLineOfSight(a.pos, b.pos)) continue;
        links.push({ a: a.id, b: b.id, distanceKm: d, latencyMs: (d / 299792.458) * 1000 });
      }
    }
    this.meshLinks = links;

    const ecefSats = this.sats
      .filter((s) => s.alive)
      .map((s) => ({ id: s.id, pos: eciToEcef(positions.get(s.id) ?? [0, 0, 0], this.clock) }));

    const routes: RouteResult[] = [];
    for (let k = 0; k < this.routeChain.length - 1; k++) {
      const from = stationById(this.routeChain[k]);
      const to = stationById(this.routeChain[k + 1]);
      if (!from || !to) continue;
      routes.push(
        routeBetween(
          { id: from.short, pos: groundStationEcef(from) },
          { id: to.short, pos: groundStationEcef(to) },
          ecefSats,
          { maxRangeKm: this.islRangeKm },
        ),
      );
    }
    this.routes = routes;
  }

  selectedTelemetry(): SatTelemetry | null {
    const sat = this.sats.find((s) => s.id === this.selectedId);
    if (!sat) return null;
    let el: Orbit;
    let r: Vec3;
    let v: Vec3;
    if (sat.path && sat.path.length > 0) {
      const sample = samplePath(sat.path, this.clock);
      r = sample.r;
      v = sample.v;
      el = stateToElements(r, v, this.clock);
    } else {
      el = elementsAtTime(sat.orbit, this.clock, { j2: true });
      const state = stateFromElements(el);
      r = state.r;
      v = state.v;
    }
    const ecef = eciToEcef(r, this.clock);
    const lat = Math.asin(ecef[2] / norm(ecef)) * RAD;
    const lon = Math.atan2(ecef[1], ecef[0]) * RAD;
    const { apogee, perigee } = apogeePerigee(el.a, el.e);
    return {
      id: sat.id,
      name: sat.name,
      kind: sat.kind,
      color: sat.color,
      alive: sat.alive,
      altitudeKm: norm(r) - R_EARTH,
      speedKmS: norm(v),
      aKm: el.a,
      e: el.e,
      inclinationDeg: el.i * RAD,
      raanDeg: el.raan * RAD,
      argpDeg: el.argp * RAD,
      periodMin: orbitalPeriod(el.a) / 60,
      apogeeKm: apogee,
      perigeeKm: perigee,
      latDeg: lat,
      lonDeg: lon,
      power: this.powerStates.get(sat.id) ?? null,
    };
  }

  snapshot(): Snapshot {
    const preset = presetById(this.presetId);
    return {
      presetId: this.presetId,
      presetName: preset.name,
      clock: this.clock,
      warp: this.warp,
      running: this.running,
      sats: this.sats.map((s) => ({ id: s.id, name: s.name, kind: s.kind, color: s.color, alive: s.alive })),
      selected: this.selectedTelemetry(),
      debrisTotal: this.debris.length,
      debrisAlive: this.debris.filter((d) => d.alive).length,
      debrisDecayed: this.debris.filter((d) => d.decayed).length,
      collisions: this.collisions,
      islLinks: this.meshLinks.length,
      routes: this.routes,
      events: this.events,
      commands: this.commands,
      burnErrors: this.burnErrors,
      lunarMetrics: this.lunar?.metrics ?? null,
      lunarTliVyKmS: this.lunar?.initialVyKmS ?? FREE_RETURN_TLI_VY_KM_S,
      lunarPhase: this.lunarPhase(),
      kesslerCascade: this.kesslerCascade,
    };
  }
}
