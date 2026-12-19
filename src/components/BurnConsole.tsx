import { useState } from 'react';
import { formatMissionTime } from '../sim/burnSequencer';
import type { MissionWorld, Snapshot } from '../sim/world';
import { Panel } from './Panel';

interface BurnConsoleProps {
  world: MissionWorld;
  snapshot: Snapshot;
}

const DEFAULT_SCRIPT = `AT T+00:01:00 BURN PROGRADE 250 m/s;
AT T+00:03:00 BURN NORMAL -40 m/s;
DEPLOY PAYLOAD "AETHER-1";`;

const CHIPS = [
  'AT T+00:01:00 BURN PROGRADE 250 m/s;',
  'AT T+00:02:30 BURN RETROGRADE 120 m/s;',
  'AT T+00:04:00 BURN NORMAL -40 m/s;',
  'DEPLOY PAYLOAD "AETHER-2";',
];

export function BurnConsole({ world, snapshot }: BurnConsoleProps) {
  const [script, setScript] = useState(DEFAULT_SCRIPT);
  const [errors, setErrors] = useState<string[]>([]);

  const arm = () => {
    const result = world.scheduleScript(script);
    setErrors(result.errors);
  };

  const queue = snapshot.commands.slice(-8).reverse();

  return (
    <Panel title="Flight Computer" meta={`${snapshot.commands.filter((c) => !c.executed).length} ARMED`} className="burn-console">
      <div className="console-target">
        TARGET <b>{snapshot.selected?.name ?? 'NONE'}</b> · DSL BURN SEQUENCER
      </div>
      <textarea
        className="burn-input"
        value={script}
        onChange={(e) => setScript(e.target.value)}
        spellCheck={false}
        rows={4}
        aria-label="Maneuver script"
      />
      <div className="chip-row">
        {CHIPS.map((chip) => (
          <button key={chip} className="chip" onClick={() => setScript((prev) => `${prev.trimEnd()}\n${chip}`)}>
            {chip.replace(/^(AT\s+)?T\+?/, '').slice(0, 22)}
          </button>
        ))}
      </div>
      <div className="console-actions">
        <button className="primary-btn" onClick={arm}>ARM SEQUENCE</button>
        <button className="ghost-btn" onClick={() => setScript('')}>CLEAR</button>
      </div>
      {errors.length > 0 && (
        <div className="console-errors">
          {errors.map((error) => (
            <div key={error} className="console-error">! {error}</div>
          ))}
        </div>
      )}
      <div className="command-queue">
        {queue.length === 0 && <div className="empty-note">NO MANEUVERS QUEUED</div>}
        {queue.map((command) => {
          const delta = command.at - snapshot.clock;
          return (
            <div key={command.id} className={`command-row ${command.executed ? 'is-done' : ''}`}>
              <span className="cmd-time">{formatMissionTime(command.at)}</span>
              <span className="cmd-text">
                {command.kind === 'burn'
                  ? `BURN ${command.direction.toUpperCase()} ${command.dv.toFixed(1)} m/s`
                  : `DEPLOY ${command.payloadName}`}
              </span>
              <span className={`cmd-state ${command.executed ? 'is-done' : delta <= 0 ? 'is-due' : ''}`}>
                {command.executed ? 'EXEC' : delta <= 0 ? 'DUE' : `T-${Math.ceil(delta)}s`}
              </span>
            </div>
          );
        })}
      </div>
    </Panel>
  );
}
