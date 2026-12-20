import type { Snapshot } from '../sim/world';
import { formatMissionTime } from '../sim/burnSequencer';
import type { ThemeId, UiMode } from '../state/vault';

interface TopBarProps {
  snapshot: Snapshot;
  onWarp: (warp: number) => void;
  onToggleRun: () => void;
  theme: ThemeId;
  onTheme: (theme: ThemeId) => void;
  mode: UiMode;
  onMode: (mode: UiMode) => void;
}

const WARPS = [1, 10, 60, 120, 600, 1800, 7200, 14400];
const MODES: { id: UiMode; label: string }[] = [
  { id: 'observer', label: 'Observer' },
  { id: 'planner', label: 'Flight Planner' },
  { id: 'gnc', label: 'GNC Lab' },
];

export function TopBar({ snapshot, onWarp, onToggleRun, theme, onTheme, mode, onMode }: TopBarProps) {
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
          <div className="brand-sub">Orbital Mesh Simulator · ECI J2000</div>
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
              ×{warp >= 1000 ? `${warp / 1000}k` : warp}
            </button>
          ))}
        </div>
        <button className={`run-btn ${snapshot.running ? 'is-running' : ''}`} onClick={onToggleRun}>
          {snapshot.running ? 'HOLD' : 'EXEC'}
        </button>
      </div>

      <div className="mode-bar" role="group" aria-label="Interface mode">
        {MODES.map((entry) => (
          <button
            key={entry.id}
            className={`mode-btn ${mode === entry.id ? 'is-active' : ''}`}
            onClick={() => onMode(entry.id)}
          >
            {entry.label}
          </button>
        ))}
      </div>

      <div className="topbar-status">
        <span className="status-chip is-ok">WEBGL</span>
        <span className="status-chip is-ok">WASM</span>
        <button
          className="theme-toggle"
          onClick={() => onTheme(theme === 'midnight' ? 'parchment' : 'midnight')}
          title={theme === 'midnight' ? 'Switch to Archival Parchment' : 'Switch to Velvet Midnight'}
          aria-label="Toggle theme"
        >
          {theme === 'midnight' ? '☀' : '☾'}
        </button>
      </div>
    </header>
  );
}
