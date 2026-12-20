import { useCallback, useEffect, useMemo, useState } from 'react';
import { MissionWorld, type Snapshot } from './sim/world';
import type { PresetId } from './sim/presets';
import { TopBar } from './components/TopBar';
import { LeftRail } from './components/LeftRail';
import { RightRail } from './components/RightRail';
import { SceneView } from './components/SceneView';
import { HudOverlay } from './components/HudOverlay';
import { EventTicker } from './components/EventTicker';
import { DockingHud } from './components/DockingHud';
import { GroundTrackMap } from './components/GroundTrackMap';
import { initOrbitalKernel } from './wasm/orbitalKernel';
import { loadVault, saveVault, type ThemeId, type UiMode, type VaultData } from './state/vault';
import { constellationToTle, exportMissionJson, parseTle } from './export/tle';
import { downloadText } from './ui/download';

const DEFAULT_BURN_SCRIPT = `AT T+00:01:00 BURN PROGRADE 250 m/s;
AT T+00:03:00 BURN NORMAL -40 m/s;
DEPLOY PAYLOAD "AETHER-1";`;

export default function App() {
  const [world] = useState(() => new MissionWorld('navic'));
  const [vault, setVault] = useState<VaultData>(() => loadVault());
  const [theme, setTheme] = useState<ThemeId>(vault.theme);
  const [mode, setMode] = useState<UiMode>(vault.mode);
  const [burnScript, setBurnScript] = useState<string>(vault.burnScripts[0] ?? DEFAULT_BURN_SCRIPT);
  const [dockingOpen, setDockingOpen] = useState(false);
  const [groundTrackOpen, setGroundTrackOpen] = useState(true);
  const [snapshot, setSnapshot] = useState<Snapshot>(() => world.snapshot());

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
      if (event.key.toLowerCase() === 'd') {
        event.preventDefault();
        setDockingOpen((open) => !open);
      }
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
    world.log('MISSION VAULT :: snapshot persisted to localStorage', 'system');
  };

  const tickerEvents = useMemo(() => snapshot.events, [snapshot.events]);

  return (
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
        <LeftRail snapshot={snapshot} mode={mode} onSelectPreset={selectPreset} onSelectSat={selectSat} />
        <section className="viewport-shell">
          <SceneView world={world} />
          <HudOverlay
            snapshot={snapshot}
            groundTrackOpen={groundTrackOpen}
            dockingOpen={dockingOpen}
            onToggleGroundTrack={() => setGroundTrackOpen((open) => !open)}
            onToggleDocking={() => setDockingOpen((open) => !open)}
          />
          {groundTrackOpen && mode !== 'observer' && (
            <GroundTrackMap world={world} snapshot={snapshot} onClose={() => setGroundTrackOpen(false)} />
          )}
          <DockingHud open={dockingOpen} onClose={() => setDockingOpen(false)} onScore={recordDockingScore} />
        </section>
        <RightRail
          world={world}
          snapshot={snapshot}
          mode={mode}
          burnScript={burnScript}
          onBurnScriptChange={setBurnScript}
          onBurnArmed={armScript}
          onInsertPatch={insertPatch}
          vault={vault}
          onSaveVault={saveSnapshotToVault}
          onExportTle={exportTle}
          onExportJson={exportJson}
          onImportTle={importTle}
        />
      </main>
      <EventTicker events={tickerEvents} />
    </div>
  );
}
