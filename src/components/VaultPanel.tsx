import type { Snapshot } from '../sim/world';
import type { VaultData } from '../state/vault';

interface VaultPanelProps {
  vault: VaultData;
  snapshot: Snapshot;
  onSave: () => void;
  onExportTle: () => void;
  onExportJson: () => void;
  onImportTle: (text: string) => void;
}

export function VaultPanel({ vault, snapshot, onSave, onExportTle, onExportJson, onImportTle }: VaultPanelProps) {
  return (
    <section className="panel">
      <div className="panel-head">
        <span className="panel-title">Mission Vault</span>
        <span className="panel-meta">SCHEMA v{vault.schemaVersion} · LOCAL</span>
      </div>
      <div className="panel-body">
        <div className="vault-actions">
          <button className="primary-btn" onClick={onSave}>SAVE SNAPSHOT</button>
          <button className="ghost-btn" onClick={onExportTle}>EXPORT TLE</button>
          <button className="ghost-btn" onClick={onExportJson}>EXPORT JSON</button>
          <label className="ghost-btn" style={{ cursor: 'pointer' }}>
            IMPORT TLE
            <input
              type="file"
              accept=".tle,.txt"
              style={{ display: 'none' }}
              onChange={async (event) => {
                const file = event.target.files?.[0];
                if (!file) return;
                onImportTle(await file.text());
                event.target.value = '';
              }}
            />
          </label>
        </div>
        <div className="vault-note">
          SELF-HEALING LOCALSTORAGE · CORRUPT DOCUMENTS RECOVER TO DEFAULTS · {vault.burnScripts.length} SCRIPTS · {vault.dockingScores.length} DOCKING SCORES
        </div>
        {vault.dockingScores.length > 0 && (
          <div className="score-list">
            {vault.dockingScores
              .slice()
              .reverse()
              .slice(0, 5)
              .map((entry, index) => (
                <div key={`${entry.at}-${index}`} className="score-row">
                  <span>{entry.note || 'APPROACH'}</span>
                  <b>{entry.score}</b>
                </div>
              ))}
          </div>
        )}
        {vault.burnScripts.length > 0 && (
          <div className="score-list">
            {vault.burnScripts.slice(0, 3).map((script, index) => (
              <div key={`${index}-${script.slice(0, 12)}`} className="score-row">
                <span>{script.replace(/\s+/g, ' ').slice(0, 34)}</span>
                <b>{index === 0 ? 'LATEST' : `#${index + 1}`}</b>
              </div>
            ))}
          </div>
        )}
        <div className="vault-note">PRESET {snapshot.presetName.toUpperCase()} · {snapshot.sats.length} OBJECTS · {snapshot.commands.length} COMMANDS</div>
      </div>
    </section>
  );
}
