import { useCallback, useEffect, useState } from 'react';
import { MissionWorld, type Snapshot } from './sim/world';
import type { PresetId } from './sim/presets';
import { TopBar } from './components/TopBar';
import { LeftRail } from './components/LeftRail';
import { RightRail } from './components/RightRail';
import { SceneView } from './components/SceneView';
import { HudOverlay } from './components/HudOverlay';
import { EventTicker } from './components/EventTicker';
import { initOrbitalKernel } from './wasm/orbitalKernel';

export default function App() {
  const [world] = useState(() => new MissionWorld('navic'));
  const [snapshot, setSnapshot] = useState<Snapshot>(() => world.snapshot());

  const sync = useCallback(() => setSnapshot(world.snapshot()), [world]);

  useEffect(() => {
    const id = window.setInterval(sync, 150);
    return () => window.clearInterval(id);
  }, [sync]);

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

  return (
    <div className="app">
      <TopBar snapshot={snapshot} onWarp={setWarp} onToggleRun={toggleRun} />
      <main className="workspace">
        <LeftRail snapshot={snapshot} onSelectPreset={selectPreset} onSelectSat={selectSat} />
        <section className="viewport-shell">
          <SceneView world={world} />
          <HudOverlay snapshot={snapshot} />
        </section>
        <RightRail world={world} snapshot={snapshot} />
      </main>
      <EventTicker events={snapshot.events} />
    </div>
  );
}
