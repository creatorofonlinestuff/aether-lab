import { Activity, AlertTriangle, Compass, Crosshair, Database, Map, Network, Orbit, Radar } from 'lucide-react';
import { Badge } from './ui/badge';
import { Tooltip, TooltipContent, TooltipTrigger } from './ui/tooltip';

export type DirectorSheetId = 'orbit' | 'docking' | 'gnc' | 'porkchop' | 'vault' | 'swarm' | 'cislunar' | 'drills';

interface RailEntry {
  id: DirectorSheetId;
  label: string;
  hint: string;
  hotkey: string;
  icon: typeof Orbit;
}

const ENTRIES: RailEntry[] = [
  { id: 'orbit', label: 'ORBIT & BURN', hint: 'Presets, vehicle state, transfer planner, flight computer', hotkey: 'O', icon: Orbit },
  { id: 'docking', label: '6-DOF DOCK', hint: 'R-bar / V-bar approach with propellant margins', hotkey: 'D', icon: Crosshair },
  { id: 'gnc', label: 'GNC & KALMAN', hint: 'Six live math models, entry corridor, fault injection', hotkey: 'G', icon: Activity },
  { id: 'porkchop', label: 'PORKCHOP', hint: 'Launch window contour map and multi-burn sequence', hotkey: 'P', icon: Radar },
  { id: 'swarm', label: 'SWARM', hint: 'Walker-Delta designer, station coverage, crosslinks and Kessler cascade', hotkey: 'S', icon: Network },
  { id: 'cislunar', label: 'CISLUNAR', hint: 'NRHO and Sun-Earth L2 halo, manifold tubes and station-keeping', hotkey: 'C', icon: Compass },
  { id: 'drills', label: 'CRISIS', hint: 'Four flight-director anomaly drills with scored debriefs', hotkey: 'X', icon: AlertTriangle },
  { id: 'vault', label: 'TLE & VAULT', hint: 'NORAD element sets, exports and persisted mission state', hotkey: 'V', icon: Database },
];

interface FlightDirectorRailProps {
  active: DirectorSheetId | null;
  onOpen: (id: DirectorSheetId) => void;
  mapOpen: boolean;
  onToggleMap: () => void;
  alertCount: number;
}

export function FlightDirectorRail({ active, onOpen, mapOpen, onToggleMap, alertCount }: FlightDirectorRailProps) {
  return (
    <nav className="director-rail" aria-label="Flight Director Rail">
      <div className="director-rail-head">
        <span className="director-rail-title">FD</span>
        <span className={`director-rail-live ${alertCount > 0 ? 'is-alert' : ''}`} />
      </div>
      <div className="director-rail-entries">
        {ENTRIES.map((entry) => {
          const Icon = entry.icon;
          return (
            <Tooltip key={entry.id}>
              <TooltipTrigger asChild>
                <button
                  className={`director-entry ${active === entry.id ? 'is-active' : ''}`}
                  onClick={() => onOpen(entry.id)}
                  aria-pressed={active === entry.id}
                >
                  <Icon size={15} strokeWidth={1.6} />
                  <span className="director-entry-label">{entry.label}</span>
                  <kbd className="director-entry-key">{entry.hotkey}</kbd>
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
      <div className="director-rail-foot">
        <Tooltip>
          <TooltipTrigger asChild>
            <button
              className={`director-entry director-entry--map ${mapOpen ? 'is-active' : ''}`}
              onClick={onToggleMap}
              aria-pressed={mapOpen}
            >
              <Map size={14} strokeWidth={1.6} />
              <span className="director-entry-label">2D MAP</span>
            </button>
          </TooltipTrigger>
          <TooltipContent side="right">
            <span className="tt-title">GROUND TRACK</span>
            <span className="tt-sub">Mercator projection with station coverage</span>
          </TooltipContent>
        </Tooltip>
        {alertCount > 0 && <Badge variant="amber">{alertCount}</Badge>}
      </div>
    </nav>
  );
}
