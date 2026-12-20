import { GROUND_STATIONS } from '../sim/groundStations';
import { PRESETS, type PresetId } from '../sim/presets';
import type { Snapshot } from '../sim/world';
import type { UiMode } from '../state/vault';
import { fmtLat, fmtLon } from '../ui/format';
import { Panel } from './Panel';

interface LeftRailProps {
  snapshot: Snapshot;
  mode: UiMode;
  onSelectPreset: (id: PresetId) => void;
  onSelectSat: (id: string) => void;
}

const KIND_LABEL: Record<string, string> = {
  navic: 'NAVIC',
  leo: 'LEO',
  transfer: 'XFER',
  kessler: 'SHELL',
  payload: 'PAYLOAD',
  lunar: 'LUNAR',
};

export function LeftRail({ snapshot, mode, onSelectPreset, onSelectSat }: LeftRailProps) {
  return (
    <aside className="left-rail">
      <Panel title="Mission Presets" meta={`${PRESETS.length} LOADED`}>
        <div className="preset-list">
          {PRESETS.map((preset) => (
            <button
              key={preset.id}
              className={`preset-card ${snapshot.presetId === preset.id ? 'is-active' : ''}`}
              style={{ ['--accent' as string]: preset.accent }}
              onClick={() => onSelectPreset(preset.id)}
            >
              <span className="preset-code">{preset.code}</span>
              <span className="preset-name">{preset.name}</span>
              <span className="preset-sub">{preset.subtitle}</span>
            </button>
          ))}
        </div>
      </Panel>

      <Panel title="Constellation" meta={`${snapshot.sats.filter((s) => s.alive).length}/${snapshot.sats.length} ACTIVE`}>
        <div className="sat-list">
          {snapshot.sats.map((sat) => (
            <button
              key={sat.id}
              className={`sat-row ${snapshot.selected?.id === sat.id ? 'is-selected' : ''} ${sat.alive ? '' : 'is-dead'}`}
              onClick={() => onSelectSat(sat.id)}
            >
              <span className="sat-dot" style={{ background: sat.color }} />
              <span className="sat-name">{sat.name}</span>
              <span className="sat-kind">{KIND_LABEL[sat.kind] ?? sat.kind.toUpperCase()}</span>
              <span className="sat-status">{sat.alive ? '●' : '×'}</span>
            </button>
          ))}
        </div>
      </Panel>

      {mode !== 'observer' && (
        <Panel title="Ground Segment" meta={`${GROUND_STATIONS.length} NODES`}>
          <div className="station-list">
            {GROUND_STATIONS.map((station) => (
              <div key={station.id} className="station-row">
                <span className={`station-badge ${station.role === 'endpoint' ? 'is-endpoint' : ''}`}>
                  {station.role === 'endpoint' ? 'UPLINK' : 'TRACK'}
                </span>
                <div className="station-text">
                  <span className="station-name">{station.name}</span>
                  <span className="station-coords">
                    {fmtLat(station.lat)} · {fmtLon(station.lon)} · {station.country}
                  </span>
                </div>
              </div>
            ))}
          </div>
        </Panel>
      )}
    </aside>
  );
}
