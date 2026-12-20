import type { MissionWorld, Snapshot } from '../sim/world';
import type { UiMode, VaultData } from '../state/vault';
import { AudioConsole } from './AudioConsole';
import { BurnConsole } from './BurnConsole';
import { GncCopilotPanel } from './GncCopilotPanel';
import { LunarPanel } from './LunarPanel';
import { MathLab } from './MathLab';
import { MeshPanel } from './MeshPanel';
import { HohmannPanel, KesslerPanel, LaunchPanel } from './PlannerPanels';
import { TelemetryPanel } from './TelemetryPanel';
import { VaultPanel } from './VaultPanel';

interface RightRailProps {
  world: MissionWorld;
  snapshot: Snapshot;
  mode: UiMode;
  burnScript: string;
  onBurnScriptChange: (script: string) => void;
  onBurnArmed: (script: string) => void;
  onInsertPatch: (command: string) => void;
  vault: VaultData;
  onSaveVault: () => void;
  onExportTle: () => void;
  onExportJson: () => void;
}

export function RightRail({
  world,
  snapshot,
  mode,
  burnScript,
  onBurnScriptChange,
  onBurnArmed,
  onInsertPatch,
  vault,
  onSaveVault,
  onExportTle,
  onExportJson,
}: RightRailProps) {
  return (
    <aside className="right-rail">
      <TelemetryPanel snapshot={snapshot} />
      {snapshot.presetId === 'lunar' && <LunarPanel world={world} snapshot={snapshot} />}
      {snapshot.presetId === 'hohmann' && <HohmannPanel world={world} snapshot={snapshot} />}
      {snapshot.presetId === 'kessler' && <KesslerPanel world={world} snapshot={snapshot} />}
      {mode !== 'observer' && <MeshPanel world={world} snapshot={snapshot} />}
      {mode !== 'observer' && (
        <BurnConsole
          world={world}
          snapshot={snapshot}
          script={burnScript}
          onScriptChange={onBurnScriptChange}
          onArmed={onBurnArmed}
        />
      )}
      {mode === 'gnc' && (
        <GncCopilotPanel world={world} snapshot={snapshot} onInsertPatch={onInsertPatch} />
      )}
      {mode === 'gnc' && <MathLab />}
      {mode === 'gnc' && <AudioConsole world={world} snapshot={snapshot} />}
      {mode === 'gnc' && (
        <VaultPanel
          vault={vault}
          snapshot={snapshot}
          onSave={onSaveVault}
          onExportTle={onExportTle}
          onExportJson={onExportJson}
        />
      )}
      {snapshot.presetId === 'hohmann' && <LaunchPanel />}
    </aside>
  );
}
