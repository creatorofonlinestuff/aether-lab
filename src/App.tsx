import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { MissionWorld, type Snapshot } from './sim/world';
import type { PresetId } from './sim/presets';
import { TopBar } from './components/TopBar';
import { SceneView } from './components/SceneView';
import { HudOverlay } from './components/HudOverlay';
import { EventTicker } from './components/EventTicker';
import { GroundTrackMap } from './components/GroundTrackMap';
import { FlightDirectorConsole, type DirectorSheetId } from './components/FlightDirectorConsole';
import { MissionSheets } from './components/MissionSheets';
import { TooltipProvider } from './components/ui/tooltip';
import { initOrbitalKernel } from './wasm/orbitalKernel';
import { loadVault, saveVault, type ThemeId, type UiMode, type VaultData } from './state/vault';
import { constellationToTle, exportMissionJson, parseTle } from './export/tle';
import { downloadText } from './ui/download';
import { SpaceLink, type LinkFrameReport } from './crypto/link';
import { createDualKeyPair, signDocument, verifyDocument, type DualKeyPair, type SignedKind } from './crypto/signer';
import { randomBytes } from './crypto/random';

const DEFAULT_BURN_SCRIPT = `AT T+00:01:00 BURN PROGRADE 250 m/s;
AT T+00:03:00 BURN NORMAL -40 m/s;
DEPLOY PAYLOAD "AETHER-1";`;

const SHEET_KEYS: Record<string, DirectorSheetId> = {
  o: 'orbit',
  d: 'docking',
  g: 'gnc',
  p: 'porkchop',
  s: 'swarm',
  c: 'cislunar',
  x: 'drills',
  v: 'vault',
};

export default function App() {
  const [world] = useState(() => new MissionWorld('navic'));
  const [vault, setVault] = useState<VaultData>(() => loadVault());
  const [theme, setTheme] = useState<ThemeId>(vault.theme);
  const [mode, setMode] = useState<UiMode>(vault.mode);
  const [burnScript, setBurnScript] = useState<string>(vault.burnScripts[0] ?? DEFAULT_BURN_SCRIPT);
  const [activeSheet, setActiveSheet] = useState<DirectorSheetId | null>(null);
  const [groundTrackOpen, setGroundTrackOpen] = useState(false);
  const [snapshot, setSnapshot] = useState<Snapshot>(() => world.snapshot());
  const [linkReports, setLinkReports] = useState<LinkFrameReport[]>([]);
  const [replayResult, setReplayResult] = useState('');
  const linkRef = useRef<SpaceLink | null>(null);
  const keysRef = useRef<DualKeyPair | null>(null);

  const getLink = useCallback((): SpaceLink => (linkRef.current ??= new SpaceLink(randomBytes(32))), []);
  const getKeys = useCallback((): DualKeyPair => (keysRef.current ??= createDualKeyPair()), []);
  const recordLinkReports = useCallback((reports: LinkFrameReport[]) => {
    setLinkReports((prev) => [...prev, ...reports].slice(-6));
  }, []);

  const sync = useCallback(() => setSnapshot(world.snapshot()), [world]);

  useEffect(() => {
    const id = window.setInterval(sync, 150);
    return () => window.clearInterval(id);
  }, [sync]);

  useEffect(() => {
    document.documentElement.dataset.theme = theme;
  }, [theme]);

  useEffect(() => {
    let cancelled = false;
    void initOrbitalKernel().then((ok) => {
      if (!cancelled && ok) {
        world.log('RUST/WASM ORBITAL KERNEL ONLINE :: Kepler solver offloaded', 'system');
      }
    });
    return () => {
      cancelled = true;
    };
  }, [world]);

  useEffect(() => {
    const onKey = (event: KeyboardEvent) => {
      const target = event.target as HTMLElement | null;
      if (target && ['INPUT', 'TEXTAREA', 'SELECT'].includes(target.tagName)) return;
      if (event.metaKey || event.ctrlKey || event.altKey) return;
      const sheet = SHEET_KEYS[event.key.toLowerCase()];
      if (!sheet) return;
      event.preventDefault();
      setActiveSheet((current) => (current === sheet ? null : sheet));
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, []);

  const changeTheme = (next: ThemeId) => {
    setTheme(next);
    setVault(saveVault({ theme: next }));
  };

  const changeMode = (next: UiMode) => {
    setMode(next);
    setVault(saveVault({ mode: next }));
  };

  const selectPreset = (id: PresetId) => {
    world.loadPreset(id);
    sync();
  };

  const selectSat = (id: string) => {
    world.select(id);
    sync();
  };

  const setWarp = (warp: number) => {
    world.setWarp(warp);
    sync();
  };

  const toggleRun = () => {
    world.toggleRunning();
    sync();
  };

  const insertPatch = (command: string) => {
    setBurnScript((script) => `${script.trimEnd()}\n${command}`);
  };

  const armScript = (script: string) => {
    setVault(
      saveVault({
        theme,
        mode,
        burnScripts: [script, ...vault.burnScripts.filter((s) => s !== script)].slice(0, 20),
      }),
    );
    const link = getLink();
    const commands = script
      .split(/\n|;/)
      .map((line) => line.trim())
      .filter(Boolean)
      .slice(0, 4);
    recordLinkReports(commands.map((command) => link.sendCommand(command, Date.now())));
    setReplayResult('');
  };

  const recordDockingScore = (score: number, note: string) => {
    setVault(
      saveVault({
        dockingScores: [...vault.dockingScores, { score, note, at: Date.now() }].slice(-20),
      }),
    );
  };

  const exportTle = () => {
    downloadText('aether-lab-constellation.tle', constellationToTle(world.sats));
  };

  const exportJson = () => {
    downloadText(
      'aether-lab-mission.json',
      exportMissionJson({
        preset: world.presetId,
        clock: world.clock,
        satellites: world.sats,
        commands: world.commands,
        routes: world.routes,
        lunarMetrics: world.lunar?.metrics ?? null,
        theme,
        mode,
      }),
      'application/json',
    );
  };

  const importTle = (text: string) => {
    const parsed = parseTle(text);
    const added = world.addImportedSatellites(parsed.map((entry) => ({ name: entry.name, orbit: entry.orbit })));
    if (added === 0) world.log('TLE IMPORT :: no valid elements found', 'warn');
    sync();
  };

  const saveSnapshotToVault = () => {
    setVault(
      saveVault({
        theme,
        mode,
        burnScripts: [burnScript, ...vault.burnScripts.filter((s) => s !== burnScript)].slice(0, 20),
      }),
    );
    recordLinkReports([
      getLink().sendTelemetry({
        preset: world.presetId,
        clock: world.clock,
        sats: world.sats.length,
        commands: world.commands.length,
      }),
    ]);
    world.log('MISSION VAULT :: snapshot persisted to localStorage', 'system');
  };

  const exportSigned = (kind: SignedKind, filename: string, payload: string) => {
    const doc = signDocument(kind, payload, getKeys());
    const check = verifyDocument(doc);
    downloadText(filename, JSON.stringify(doc, null, 2), 'application/json');
    world.log(
      `DUAL-SIGNED EXPORT :: ${kind.toUpperCase()} :: ${check.valid ? 'VERIFIED' : 'REJECTED'} (Ed25519 + ML-DSA-65)`,
      check.valid ? 'system' : 'warn',
    );
  };

  const exportSignedTle = () => exportSigned('tle', 'aether-lab-constellation.signed.json', constellationToTle(world.sats));

  const exportSignedDockingLog = () => {
    const log = vault.dockingScores.map((entry) => ({ ...entry, iso: new Date(entry.at).toISOString() }));
    exportSigned('docking-log', 'aether-lab-docking.signed.json', JSON.stringify(log, null, 2));
  };

  const replayCommand = () => {
    const result = getLink().replayLastCommand();
    setReplayResult(result.accepted ? 'ACCEPTED' : `REJECTED :: ${(result.reason ?? 'unknown').toUpperCase()}`);
  };

  const tickerEvents = useMemo(() => snapshot.events, [snapshot.events]);
  const alertCount = useMemo(
    () => snapshot.events.filter((event) => event.kind === 'warn' || event.kind === 'danger').slice(0, 5).length,
    [snapshot.events],
  );

  return (
    <TooltipProvider delayDuration={240}>
      <div className="app" data-mode={mode} data-theme={theme}>
        <TopBar
          snapshot={snapshot}
          onWarp={setWarp}
          onToggleRun={toggleRun}
          theme={theme}
          onTheme={changeTheme}
          mode={mode}
          onMode={changeMode}
        />
        <main className="workspace">
          <section className="viewport-shell">
            <SceneView world={world} />
            <HudOverlay snapshot={snapshot} />
            <FlightDirectorConsole
              active={activeSheet}
              onOpen={(id) => setActiveSheet((current) => (current === id ? null : id))}
              mapOpen={groundTrackOpen}
              onToggleMap={() => setGroundTrackOpen((open) => !open)}
              alertCount={alertCount}
            />
            {groundTrackOpen && mode !== 'observer' && (
              <GroundTrackMap world={world} snapshot={snapshot} onClose={() => setGroundTrackOpen(false)} />
            )}
            <MissionSheets
              world={world}
              snapshot={snapshot}
              mode={mode}
              active={activeSheet}
              onOpenChange={setActiveSheet}
              onSelectPreset={selectPreset}
              onSelectSat={selectSat}
              burnScript={burnScript}
              onBurnScriptChange={setBurnScript}
              onBurnArmed={armScript}
              onInsertPatch={insertPatch}
              onDockingScore={recordDockingScore}
              vault={vault}
              onSaveVault={saveSnapshotToVault}
              onExportTle={exportTle}
              onExportJson={exportJson}
              onImportTle={importTle}
              linkReports={linkReports}
              replayResult={replayResult}
              onExportSignedTle={exportSignedTle}
              onExportSignedDockingLog={exportSignedDockingLog}
              onReplayCommand={replayCommand}
            />
          </section>
        </main>
        <EventTicker events={tickerEvents} />
      </div>
    </TooltipProvider>
  );
}
