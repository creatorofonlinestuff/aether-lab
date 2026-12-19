import type { Snapshot } from '../sim/world';
import { formatMissionTime } from '../sim/burnSequencer';

interface TopBarProps {
  snapshot: Snapshot;
  onWarp: (warp: number) => void;
  onToggleRun: () => void;
}

const WARPS = [1, 10, 60, 120, 300, 600];

export function TopBar({ snapshot, onWarp, onToggleRun }: TopBarProps) {
  return (
    <header className="topbar">
      <div className="brand">
        <div className="brand-mark" aria-hidden="true">
          <span />
          <span />
          <span />
        </div>
        <div>
          <div className="brand-name">AETHERLAB</div>
          <div className="brand-sub">ORBITAL MESH SIMULATOR · ECI J2000</div>
        </div>
      </div>

      <div className="topbar-clock">
        <span className="label">MET</span>
        <span className="clock-value">{formatMissionTime(snapshot.clock)}</span>
        <span className={`run-dot ${snapshot.running ? 'is-live' : 'is-hold'}`} />
        <span className="clock-state">{snapshot.running ? 'EXEC' : 'HOLD'}</span>
      </div>

      <div className="topbar-controls">
        <div className="warp-group" role="group" aria-label="Time warp">
          {WARPS.map((warp) => (
            <button
              key={warp}
              className={`warp-btn ${snapshot.warp === warp ? 'is-active' : ''}`}
              onClick={() => onWarp(warp)}
            >
              ×{warp}
            </button>
          ))}
        </div>
        <button className={`run-btn ${snapshot.running ? 'is-running' : ''}`} onClick={onToggleRun}>
          {snapshot.running ? 'HOLD' : 'EXEC'}
        </button>
      </div>

      <div className="topbar-status">
        <span className="status-chip is-ok">RENDER: WEBGL</span>
        <span className="status-chip is-ok">PHYSICS: TS/WASM</span>
        <span className="status-chip">ROUTER: GO EDGE</span>
      </div>
    </header>
  );
}
