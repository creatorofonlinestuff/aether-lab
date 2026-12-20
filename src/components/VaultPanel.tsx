import type { Snapshot } from '../sim/world';
import type { VaultData } from '../state/vault';
import type { LinkFrameReport } from '../crypto/link';
import { Badge } from './ui/badge';

interface VaultPanelProps {
  vault: VaultData;
  snapshot: Snapshot;
  onSave: () => void;
  onExportTle: () => void;
  onExportJson: () => void;
  onImportTle: (text: string) => void;
  linkReports?: LinkFrameReport[];
  replayResult?: string;
  onExportSignedTle?: () => void;
  onExportSignedDockingLog?: () => void;
  onReplayCommand?: () => void;
}

export function VaultPanel({
  vault,
  snapshot,
  onSave,
  onExportTle,
  onExportJson,
  onImportTle,
  linkReports = [],
  replayResult = '',
  onExportSignedTle,
  onExportSignedDockingLog,
  onReplayCommand,
}: VaultPanelProps) {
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
        {onExportSignedTle && (
          <div className="vault-actions">
            <button className="ghost-btn" onClick={onExportSignedTle}>SIGNED TLE</button>
            {onExportSignedDockingLog && (
              <button className="ghost-btn" onClick={onExportSignedDockingLog}>SIGNED DOCKING LOG</button>
            )}
          </div>
        )}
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
        <div className="panel-head sub-head">
          <span className="panel-title">Authenticated Space Link</span>
          <span className="panel-meta">ASCON-128a · BLAKE3 MAC</span>
        </div>
        {linkReports.length === 0 ? (
          <div className="vault-note">ARM A BURN OR SAVE A SNAPSHOT TO SEAL SEQUENCED UPLINK / DOWNLINK FRAMES.</div>
        ) : (
          <div className="score-list">
            {linkReports
              .slice()
              .reverse()
              .map((report) => (
                <div key={`${report.direction}-${report.sequence}-${report.at}`} className="score-row">
                  <span>
                    <Badge variant={report.verified ? 'ok' : 'danger'}>{report.direction === 'uplink' ? 'UP' : 'DOWN'}</Badge>{' '}
                    SEQ {report.sequence} · MAC {report.macPrefix}
                  </span>
                  <b>{report.verified ? 'VERIFIED' : 'REJECTED'}</b>
                </div>
              ))}
          </div>
        )}
        {onReplayCommand && (
          <div className="vault-actions">
            <button className="ghost-btn" onClick={onReplayCommand}>REPLAY TEST</button>
            {replayResult && <Badge variant={replayResult === 'ACCEPTED' ? 'danger' : 'ok'}>{replayResult}</Badge>}
          </div>
        )}
        <div className="vault-note">
          DUAL-SIGNED EXPORTS :: ML-DSA-65 + ED25519 · REPLAY WINDOW 64 FRAMES
        </div>
        <div className="vault-note">PRESET {snapshot.presetName.toUpperCase()} · {snapshot.sats.length} OBJECTS · {snapshot.commands.length} COMMANDS</div>
      </div>
    </section>
  );
}
