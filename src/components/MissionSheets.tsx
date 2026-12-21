import type { ReactNode } from 'react';
import type { MissionWorld, Snapshot } from '../sim/world';
import type { PresetId } from '../sim/presets';
import { PRESETS } from '../sim/presets';
import type { UiMode, VaultData } from '../state/vault';
import { GROUND_STATIONS } from '../sim/groundStations';
import { fmtDeg, fmtKm, fmtLat, fmtLon } from '../ui/format';
import { R_EARTH } from '../sim/constants';
import { Badge } from './ui/badge';
import { Sheet, SheetBody, SheetContent, SheetDescription, SheetHeader, SheetTitle } from './ui/sheet';
import { Tabs, TabsContent, TabsList, TabsTrigger } from './ui/tabs';
import { Table, TableBody, TableCell, TableHead, TableHeader, TableRow } from './ui/table';
import { TelemetryPanel } from './TelemetryPanel';
import { BurnConsole } from './BurnConsole';
import { MeshPanel } from './MeshPanel';
import { MathLab } from './MathLab';
import { PorkchopPanel } from './PorkchopPanel';
import { EntryPanel } from './EntryPanel';
import { FaultInjectionPanel } from './FaultInjectionPanel';
import { GncCopilotPanel } from './GncCopilotPanel';
import { AudioConsole } from './AudioConsole';
import { VaultPanel } from './VaultPanel';
import { LunarPanel } from './LunarPanel';
import { HohmannPanel, KesslerPanel, LaunchPanel } from './PlannerPanels';
import { DockingHud } from './DockingHud';
import { ConstellationDesigner } from './ConstellationDesigner';
import { CislunarPanel } from './CislunarPanel';
import { CrisisDrillPanel } from './CrisisDrillPanel';
import { AnomalyRecoveryConsole } from './AnomalyRecoveryConsole';
import type { DirectorSheetId } from './FlightDirectorConsole';
import type { LinkFrameReport } from '../crypto/link';

interface MissionSheetsProps {
  world: MissionWorld;
  snapshot: Snapshot;
  mode: UiMode;
  active: DirectorSheetId | null;
  onOpenChange: (id: DirectorSheetId | null) => void;
  onSelectPreset: (id: PresetId) => void;
  onSelectSat: (id: string) => void;
  burnScript: string;
  onBurnScriptChange: (script: string) => void;
  onBurnArmed: (script: string) => void;
  onInsertPatch: (command: string) => void;
  onDockingScore: (score: number, note: string) => void;
  vault: VaultData;
  onSaveVault: () => void;
  onExportTle: () => void;
  onExportJson: () => void;
  onImportTle: (text: string) => void;
  linkReports: LinkFrameReport[];
  replayResult: string;
  onExportSignedTle: () => void;
  onExportSignedDockingLog: () => void;
  onReplayCommand: () => void;
}

const KIND_LABEL: Record<string, string> = {
  navic: 'NAVIC',
  leo: 'LEO',
  transfer: 'XFER',
  kessler: 'SHELL',
  payload: 'PAYLOAD',
  lunar: 'LUNAR',
};

function DirectorSheet({
  id,
  active,
  onOpenChange,
  title,
  subtitle,
  badge,
  width = 'md',
  children,
}: {
  id: DirectorSheetId;
  active: DirectorSheetId | null;
  onOpenChange: (id: DirectorSheetId | null) => void;
  title: string;
  subtitle: string;
  badge: string;
  width?: 'md' | 'wide';
  children: ReactNode;
}) {
  return (
    <Sheet open={active === id} onOpenChange={(open) => onOpenChange(open ? id : null)}>
      <SheetContent side="right" width={width} className="director-sheet">
        <SheetHeader>
          <div className="director-sheet-heading">
            <SheetTitle>{title}</SheetTitle>
            <SheetDescription>{subtitle}</SheetDescription>
          </div>
          <Badge variant="cyan">{badge}</Badge>
        </SheetHeader>
        <SheetBody>{children}</SheetBody>
      </SheetContent>
    </Sheet>
  );
}

export function MissionSheets({
  world,
  snapshot,
  mode,
  active,
  onOpenChange,
  onSelectPreset,
  onSelectSat,
  burnScript,
  onBurnScriptChange,
  onBurnArmed,
  onInsertPatch,
  onDockingScore,
  vault,
  onSaveVault,
  onExportTle,
  onExportJson,
  onImportTle,
  linkReports,
  replayResult,
  onExportSignedTle,
  onExportSignedDockingLog,
  onReplayCommand,
}: MissionSheetsProps) {
  return (
    <>
      <DirectorSheet
        id="orbit"
        active={active}
        onOpenChange={onOpenChange}
        title="Orbit & Burn Planner"
        subtitle="Vehicle state, constellation, transfer design and the flight computer"
        badge={`${snapshot.sats.filter((s) => s.alive).length} VEHICLES`}
      >
        <Tabs defaultValue="vehicle">
          <TabsList>
            <TabsTrigger value="vehicle">VEHICLE</TabsTrigger>
            <TabsTrigger value="plan">PLAN</TabsTrigger>
            <TabsTrigger value="burn">BURN</TabsTrigger>
          </TabsList>
          <TabsContent value="vehicle">
            <TelemetryPanel snapshot={snapshot} />
            <section className="panel">
              <div className="panel-head">
                <span className="panel-title">Constellation</span>
                <span className="panel-meta">{snapshot.sats.filter((s) => s.alive).length}/{snapshot.sats.length} ACTIVE</span>
              </div>
              <div className="panel-body">
                <div className="sat-list">
                  {snapshot.sats.map((sat) => (
                    <button
                      key={sat.id}
                      className={`sat-row ${snapshot.selected?.id === sat.id ? 'is-selected' : ''} ${sat.alive ? '' : 'is-dead'}`}
                      onClick={() => onSelectSat(sat.id)}
                    >
                      <span className="sat-dot" style={{ background: sat.color }} />
                      <span className="sat-name">{sat.name}</span>
                      <span className="sat-kind">{KIND_LABEL[sat.kind] ?? sat.kind.toUpperCase()}</span>
                      <span className="sat-status">{sat.alive ? '●' : '×'}</span>
                    </button>
                  ))}
                </div>
              </div>
            </section>
            {mode !== 'observer' && (
              <section className="panel">
                <div className="panel-head">
                  <span className="panel-title">Ground Segment</span>
                  <span className="panel-meta">{GROUND_STATIONS.length} NODES</span>
                </div>
                <div className="panel-body">
                  <div className="station-list">
                    {GROUND_STATIONS.map((station) => (
                      <div key={station.id} className="station-row">
                        <span className={`station-badge ${station.role === 'endpoint' ? 'is-endpoint' : ''}`}>
                          {station.role === 'endpoint' ? 'UPLINK' : 'TRACK'}
                        </span>
                        <div className="station-text">
                          <span className="station-name">{station.name}</span>
                          <span className="station-coords">
                            {fmtLat(station.lat)} · {fmtLon(station.lon)} · {station.country}
                          </span>
                        </div>
                      </div>
                    ))}
                  </div>
                </div>
              </section>
            )}
          </TabsContent>
          <TabsContent value="plan">
            <section className="panel">
              <div className="panel-head">
                <span className="panel-title">Mission Presets</span>
                <span className="panel-meta">{PRESETS.length} LOADED</span>
              </div>
              <div className="panel-body">
                <div className="preset-list">
                  {PRESETS.map((preset) => (
                    <button
                      key={preset.id}
                      className={`preset-card ${snapshot.presetId === preset.id ? 'is-active' : ''}`}
                      style={{ ['--accent' as string]: preset.accent }}
                      onClick={() => onSelectPreset(preset.id)}
                    >
                      <span className="preset-code">{preset.code}</span>
                      <span className="preset-name">{preset.name}</span>
                      <span className="preset-sub">{preset.subtitle}</span>
                    </button>
                  ))}
                </div>
              </div>
            </section>
            {snapshot.presetId === 'lunar' && <LunarPanel world={world} snapshot={snapshot} />}
            {snapshot.presetId === 'hohmann' && <HohmannPanel world={world} snapshot={snapshot} />}
            {snapshot.presetId === 'kessler' && <KesslerPanel world={world} snapshot={snapshot} />}
            {snapshot.presetId === 'hohmann' && <LaunchPanel />}
          </TabsContent>
          <TabsContent value="burn">
            {mode !== 'observer' ? (
              <>
                <BurnConsole
                  world={world}
                  snapshot={snapshot}
                  script={burnScript}
                  onScriptChange={onBurnScriptChange}
                  onArmed={onBurnArmed}
                />
                <MeshPanel world={world} snapshot={snapshot} />
              </>
            ) : (
              <div className="empty-note">OBSERVER MODE · SWITCH TO FLIGHT PLANNER OR GNC LAB TO ARM MANEUVERS</div>
            )}
          </TabsContent>
        </Tabs>
      </DirectorSheet>

      <DirectorSheet
        id="docking"
        active={active}
        onOpenChange={onOpenChange}
        title="6-DOF Docking"
        subtitle="CW relative motion in LVLH · translation and attitude hand controller"
        badge="PROX OPS"
        width="wide"
      >
        <DockingHud onScore={onDockingScore} />
      </DirectorSheet>

      <DirectorSheet
        id="gnc"
        active={active}
        onOpenChange={onOpenChange}
        title="GNC & Kalman Lab"
        subtitle="Six live models, entry corridor, fault injection and advisory copilot"
        badge="GUIDANCE"
        width="wide"
      >
        <Tabs defaultValue="models">
          <TabsList>
            <TabsTrigger value="models">SIX MODELS</TabsTrigger>
            <TabsTrigger value="entry">ENTRY</TabsTrigger>
            <TabsTrigger value="faults">FAULTS</TabsTrigger>
            <TabsTrigger value="copilot">CO-PILOT</TabsTrigger>
            <TabsTrigger value="audio">AUDIO</TabsTrigger>
          </TabsList>
          <TabsContent value="models">
            <MathLab />
          </TabsContent>
          <TabsContent value="entry">
            <EntryPanel />
          </TabsContent>
          <TabsContent value="faults">
            <FaultInjectionPanel />
          </TabsContent>
          <TabsContent value="copilot">
            <GncCopilotPanel world={world} snapshot={snapshot} onInsertPatch={onInsertPatch} />
          </TabsContent>
          <TabsContent value="audio">
            <AudioConsole world={world} snapshot={snapshot} />
          </TabsContent>
        </Tabs>
      </DirectorSheet>

      <DirectorSheet
        id="porkchop"
        active={active}
        onOpenChange={onOpenChange}
        title="Porkchop Window"
        subtitle="Lambert grid across departure and arrival epochs with Δv contours"
        badge="TARGETING"
        width="wide"
      >
        <PorkchopPanel onInsertPatch={onInsertPatch} />
      </DirectorSheet>

      <DirectorSheet
        id="swarm"
        active={active}
        onOpenChange={onOpenChange}
        title="Constellation Designer"
        subtitle="Walker-Delta shell, ground-station cones, laser crosslinks and the Kessler cascade"
        badge="SWARM"
        width="wide"
      >
        <ConstellationDesigner world={world} snapshot={snapshot} />
      </DirectorSheet>

      <DirectorSheet
        id="cislunar"
        active={active}
        onOpenChange={onOpenChange}
        title="Cislunar Station-Keeping"
        subtitle="NRHO and Sun-Earth L2 halo, manifold tubes and impulse scheduling"
        badge="CR3BP"
        width="wide"
      >
        <CislunarPanel onInsertPatch={onInsertPatch} />
      </DirectorSheet>

      <DirectorSheet
        id="drills"
        active={active}
        onOpenChange={onOpenChange}
        title="Flight Director Drills"
        subtitle="Four crisis scenarios scored on Δv, thermal margin and EKF convergence"
        badge="TRAINING"
        width="wide"
      >
        <CrisisDrillPanel />
        <AnomalyRecoveryConsole />
      </DirectorSheet>

      <DirectorSheet
        id="vault"
        active={active}
        onOpenChange={onOpenChange}
        title="NORAD TLE & Vault"
        subtitle="Catalog elements, mission exports and persisted local state"
        badge="ARCHIVE"
      >
        <section className="panel">
          <div className="panel-head">
            <span className="panel-title">NORAD Catalog</span>
            <span className="panel-meta">{snapshot.sats.length} OBJECTS</span>
          </div>
          <div className="panel-body">
            <Table>
              <TableHeader>
                <TableRow>
                  <TableHead>OBJECT</TableHead>
                  <TableHead>TYPE</TableHead>
                  <TableHead className="is-num">ALT</TableHead>
                  <TableHead className="is-num">INC</TableHead>
                  <TableHead>STATE</TableHead>
                </TableRow>
              </TableHeader>
              <TableBody>
                {snapshot.sats.map((sat) => {
                  const entry = world.sats.find((s) => s.id === sat.id);
                  const altitude = entry ? entry.orbit.a - R_EARTH : null;
                  const inclination = entry ? (entry.orbit.i * 180) / Math.PI : null;
                  return (
                    <TableRow key={sat.id}>
                      <TableCell className="is-mono">{sat.name}</TableCell>
                      <TableCell>{KIND_LABEL[sat.kind] ?? sat.kind.toUpperCase()}</TableCell>
                      <TableCell className="is-num">{altitude === null ? '--' : fmtKm(altitude)}</TableCell>
                      <TableCell className="is-num">{inclination === null ? '--' : fmtDeg(inclination)}</TableCell>
                      <TableCell>
                        <Badge variant={sat.alive ? 'ok' : 'danger'}>{sat.alive ? 'ACTIVE' : 'LOST'}</Badge>
                      </TableCell>
                    </TableRow>
                  );
                })}
              </TableBody>
            </Table>
            <div className="hint-note">
              TWO-LINE ELEMENT SETS ARE PARSED LOCALLY · IMPORT ADDS VEHICLES TO THE LIVE CONSTELLATION · EXPORT USES THE
              CURRENT OSCULATING STATE
            </div>
          </div>
        </section>
        <VaultPanel
          vault={vault}
          snapshot={snapshot}
          onSave={onSaveVault}
          onExportTle={onExportTle}
          onExportJson={onExportJson}
          onImportTle={onImportTle}
          linkReports={linkReports}
          replayResult={replayResult}
          onExportSignedTle={onExportSignedTle}
          onExportSignedDockingLog={onExportSignedDockingLog}
          onReplayCommand={onReplayCommand}
        />
      </DirectorSheet>
    </>
  );
}
