import type { MissionWorld, Snapshot } from '../sim/world';
import { BurnConsole } from './BurnConsole';
import { MeshPanel } from './MeshPanel';
import { HohmannPanel, KesslerPanel, LaunchPanel } from './PlannerPanels';
import { TelemetryPanel } from './TelemetryPanel';

interface RightRailProps {
  world: MissionWorld;
  snapshot: Snapshot;
}

export function RightRail({ world, snapshot }: RightRailProps) {
  return (
    <aside className="right-rail">
      <TelemetryPanel snapshot={snapshot} />
      {snapshot.presetId === 'hohmann' && <HohmannPanel world={world} snapshot={snapshot} />}
      {snapshot.presetId === 'kessler' && <KesslerPanel world={world} snapshot={snapshot} />}
      <MeshPanel world={world} snapshot={snapshot} />
      <BurnConsole world={world} snapshot={snapshot} />
      {snapshot.presetId === 'hohmann' && <LaunchPanel />}
    </aside>
  );
}
