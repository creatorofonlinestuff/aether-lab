import type { Snapshot } from '../sim/world';

interface HudOverlayProps {
  snapshot: Snapshot;
  groundTrackOpen: boolean;
  dockingOpen: boolean;
  onToggleGroundTrack: () => void;
  onToggleDocking: () => void;
}

export function HudOverlay({
  snapshot,
  groundTrackOpen,
  dockingOpen,
  onToggleGroundTrack,
  onToggleDocking,
}: HudOverlayProps) {
  return (
    <div className="hud" aria-hidden="true">
      <span className="hud-corner is-tl" />
      <span className="hud-corner is-tr" />
      <span className="hud-corner is-bl" />
      <span className="hud-corner is-br" />
      <div className="hud-top">
        <span className="hud-chip">ORBITAL VIEW · ECI</span>
        <span className="hud-chip">{snapshot.presetName.toUpperCase()}</span>
        <span className="hud-chip is-accent">ISL {snapshot.islLinks}</span>
        {snapshot.debrisAlive > 0 && <span className="hud-chip is-danger">DEBRIS {snapshot.debrisAlive}</span>}
        {snapshot.lunarMetrics && <span className="hud-chip">LUNAR {snapshot.lunarPhase}</span>}
      </div>
      <div className="hud-actions" style={{ pointerEvents: 'auto' }}>
        <button className={`hud-action ${groundTrackOpen ? 'is-active' : ''}`} onClick={onToggleGroundTrack}>
          2D MAP
        </button>
        <button className={`hud-action ${dockingOpen ? 'is-active' : ''}`} onClick={onToggleDocking}>
          DOCKING [D]
        </button>
      </div>
      <div className="hud-reticle">
        <span className="reticle-ring" />
        <span className="reticle-tick is-n" />
        <span className="reticle-tick is-s" />
        <span className="reticle-tick is-e" />
        <span className="reticle-tick is-w" />
      </div>
      <div className="hud-bottom">
        <span className="hud-readout">SEL · {snapshot.selected?.name ?? '--'}</span>
        <span className="hud-readout">DRAG ROTATE · SCROLL ZOOM</span>
        <span className="hud-readout">1 UNIT = 1000 KM</span>
      </div>
    </div>
  );
}
