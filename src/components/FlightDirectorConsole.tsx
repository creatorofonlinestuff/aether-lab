import { useState } from 'react';
import {
  Activity,
  AlertTriangle,
  ChevronLeft,
  ChevronRight,
  Compass,
  Crosshair,
  Database,
  HelpCircle,
  Map,
  Network,
  Orbit,
  Radar,
} from 'lucide-react';
import { Badge } from './ui/badge';
import { Popover, PopoverContent, PopoverTrigger } from './ui/popover';
import { Tooltip, TooltipContent, TooltipTrigger } from './ui/tooltip';

export type DirectorSheetId = 'orbit' | 'docking' | 'gnc' | 'porkchop' | 'vault' | 'swarm' | 'cislunar' | 'drills';

interface ConsoleEntry {
  id: DirectorSheetId;
  label: string;
  hint: string;
  hotkey: string;
  icon: typeof Orbit;
}

interface ConsoleGroup {
  id: string;
  label: string;
  accent: 'cyan' | 'amber';
  entries: ConsoleEntry[];
}

const GROUPS: ConsoleGroup[] = [
  {
    id: 'orbit-ops',
    label: 'ORBIT & PORKCHOP',
    accent: 'cyan',
    entries: [
      { id: 'orbit', label: 'Orbit & Burn Planner', hint: 'Vehicle state, presets, transfer design, flight computer', hotkey: 'O', icon: Orbit },
      { id: 'porkchop', label: 'Porkchop Windows', hint: 'Lambert departure/arrival grid and Δv contours', hotkey: 'P', icon: Radar },
    ],
  },
  {
    id: 'prox-ops',
    label: '6-DOF DOCKING',
    accent: 'cyan',
    entries: [
      { id: 'docking', label: 'Proximity Operations', hint: 'CW relative motion, R-bar / V-bar approach, scored runs', hotkey: 'D', icon: Crosshair },
    ],
  },
  {
    id: 'gnc-lab',
    label: 'GNC & KALMAN LAB',
    accent: 'cyan',
    entries: [
      { id: 'gnc', label: 'Guidance & Estimation', hint: 'Six live math models, entry corridor, faults, co-pilot', hotkey: 'G', icon: Activity },
      { id: 'swarm', label: 'Swarm Designer', hint: 'Walker-Delta shell, coverage, crosslinks, Kessler cascade', hotkey: 'S', icon: Network },
      { id: 'cislunar', label: 'Cislunar Station-Keeping', hint: 'NRHO, L1/L2 halos, manifold tubes, impulse scheduling', hotkey: 'C', icon: Compass },
    ],
  },
  {
    id: 'training',
    label: 'CRISIS DRILLS',
    accent: 'amber',
    entries: [
      { id: 'drills', label: 'Mission Control Anomalies', hint: 'Four scored Apollo-13 / Starliner-style drills', hotkey: 'X', icon: AlertTriangle },
    ],
  },
  {
    id: 'archive',
    label: 'TLE & VAULT',
    accent: 'cyan',
    entries: [
      { id: 'vault', label: 'Catalog & Mission Vault', hint: 'NORAD element sets, exports, persisted state', hotkey: 'V', icon: Database },
    ],
  },
];

interface FlightDirectorConsoleProps {
  active: DirectorSheetId | null;
  onOpen: (id: DirectorSheetId) => void;
  mapOpen: boolean;
  onToggleMap: () => void;
  alertCount: number;
}

export function FlightDirectorConsole({ active, onOpen, mapOpen, onToggleMap, alertCount }: FlightDirectorConsoleProps) {
  const [collapsed, setCollapsed] = useState(false);

  return (
    <nav className={`fd-console ${collapsed ? 'is-collapsed' : ''}`} aria-label="Flight Director Console">
      <div className="fd-console-head">
        <span className="fd-console-mark">FD</span>
        {!collapsed && (
          <div className="fd-console-heading">
            <b>FLIGHT DIRECTOR</b>
            <small>MISSION CONSOLE</small>
          </div>
        )}
        <span className={`fd-console-live ${alertCount > 0 ? 'is-alert' : ''}`} aria-label={alertCount > 0 ? 'alerts active' : 'nominal'} />
        <button
          className="fd-console-collapse"
          onClick={() => setCollapsed((value) => !value)}
          aria-label={collapsed ? 'Expand Flight Director Console' : 'Collapse Flight Director Console'}
          aria-expanded={!collapsed}
        >
          {collapsed ? <ChevronRight size={11} /> : <ChevronLeft size={11} />}
        </button>
      </div>

      <div className="fd-console-groups">
        {GROUPS.map((group) => (
          <section key={group.id} className={`fd-group fd-group--${group.accent}`}>
            {!collapsed && (
              <div className="fd-group-label">
                <span>{group.label}</span>
                <i />
              </div>
            )}
            <div className="fd-group-entries">
              {group.entries.map((entry) => {
                const Icon = entry.icon;
                return (
                  <Tooltip key={entry.id}>
                    <TooltipTrigger asChild>
                      <button
                        className={`fd-entry ${active === entry.id ? 'is-active' : ''}`}
                        onClick={() => onOpen(entry.id)}
                        aria-pressed={active === entry.id}
                      >
                        <Icon size={13} strokeWidth={1.7} />
                        {!collapsed && <span className="fd-entry-label">{entry.label}</span>}
                        {!collapsed && <kbd className="fd-entry-key">{entry.hotkey}</kbd>}
                      </button>
                    </TooltipTrigger>
                    <TooltipContent side="right">
                      <span className="tt-title">{entry.label}</span>
                      <span className="tt-sub">{entry.hint}</span>
                    </TooltipContent>
                  </Tooltip>
                );
              })}
            </div>
          </section>
        ))}
      </div>

      <div className="fd-console-foot">
        <Tooltip>
          <TooltipTrigger asChild>
            <button className={`fd-entry fd-entry--map ${mapOpen ? 'is-active' : ''}`} onClick={onToggleMap} aria-pressed={mapOpen}>
              <Map size={12} strokeWidth={1.7} />
              {!collapsed && <span className="fd-entry-label">2D Ground Track</span>}
            </button>
          </TooltipTrigger>
          <TooltipContent side="right">
            <span className="tt-title">GROUND TRACK</span>
            <span className="tt-sub">Mercator projection with station coverage</span>
          </TooltipContent>
        </Tooltip>
        <Popover>
          <PopoverTrigger asChild>
            <button className="fd-console-info" aria-label="Console shortcuts">
              <HelpCircle size={11} />
            </button>
          </PopoverTrigger>
          <PopoverContent className="fd-help" align="start" side="right">
            <div className="how-head">
              <span className="how-title">Console Shortcuts</span>
              <span className="how-tag">KEYS</span>
            </div>
            <div className="fd-help-grid">
              {GROUPS.flatMap((group) => group.entries).map((entry) => (
                <span key={entry.id}>
                  <kbd>{entry.hotkey}</kbd>
                  {entry.label}
                </span>
              ))}
              <span>
                <kbd>ESC</kbd>
                Close a sheet
              </span>
            </div>
          </PopoverContent>
        </Popover>
        {alertCount > 0 && <Badge variant="amber">{alertCount}</Badge>}
      </div>
    </nav>
  );
}
