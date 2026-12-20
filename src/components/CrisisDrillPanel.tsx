import { useMemo, useState } from 'react';
import { AlertTriangle, Gauge, RotateCcw } from 'lucide-react';
import {
  DRILLS,
  applyDrillAction,
  drillById,
  drillGrade,
  startDrill,
  type DrillId,
  type DrillState,
} from '../sim/crisisDrills';
import { Badge } from './ui/badge';
import { Table, TableBody, TableCell, TableHead, TableHeader, TableRow } from './ui/table';
import { HowPopover } from './viz/HowPopover';
import { Panel } from './Panel';

const QUALITY_VARIANT: Record<string, 'ok' | 'amber' | 'danger'> = {
  optimal: 'ok',
  acceptable: 'amber',
  poor: 'danger',
};

function MetricBar({ label, value, max, display, tone }: { label: string; value: number; max: number; display: string; tone: string }) {
  const pct = Math.max(0, Math.min(100, (value / max) * 100));
  return (
    <div className="drill-metric">
      <div className="drill-metric-head">
        <span>{label}</span>
        <b>{display}</b>
      </div>
      <div className="drill-meter">
        <span style={{ width: `${pct}%`, background: tone }} />
      </div>
    </div>
  );
}

export function CrisisDrillPanel() {
  const [drillId, setDrillId] = useState<DrillId>('lox-rupture');
  const [state, setState] = useState<DrillState>(() => startDrill('lox-rupture'));
  const [best, setBest] = useState<Partial<Record<DrillId, number>>>({});

  const scenario = useMemo(() => drillById(drillId), [drillId]);
  const step = scenario.steps[state.stepIndex];

  const chooseDrill = (id: DrillId) => {
    setDrillId(id);
    setState(startDrill(id));
  };

  const chooseAction = (actionId: string) => {
    const next = applyDrillAction(state, actionId);
    setState(next);
    if (next.status === 'complete') {
      setBest((current) => ({ ...current, [drillId]: Math.max(current[drillId] ?? 0, next.score) }));
    }
  };

  return (
    <>
      <Panel title="Mission Control Crisis Drills" meta={`${DRILLS.length} SCENARIOS`}>
        <div className="preset-list">
          {DRILLS.map((drill) => (
            <button
              key={drill.id}
              className={`preset-card ${drill.id === drillId ? 'is-active' : ''}`}
              style={{ ['--accent' as string]: drill.difficulty === 'CRITICAL' ? '#ff6b6b' : '#f5b453' }}
              onClick={() => chooseDrill(drill.id)}
            >
              <span className="preset-code">{drill.difficulty} · BEST {best[drill.id] ?? '--'}</span>
              <span className="preset-name">{drill.title}</span>
              <span className="preset-sub">{drill.subtitle}</span>
            </button>
          ))}
        </div>
      </Panel>

      <Panel title={scenario.title} meta={state.status === 'complete' ? 'DEBRIEF' : `STEP ${state.stepIndex + 1}/${scenario.steps.length}`}>
        <div className="drill-metrics">
          <MetricBar label="Δv SPENT" value={state.metrics.deltaVMs} max={300} display={`${state.metrics.deltaVMs.toFixed(1)} m/s`} tone="#f5b453" />
          <MetricBar
            label="THERMAL MARGIN"
            value={state.metrics.thermalMarginC + 20}
            max={80}
            display={`${state.metrics.thermalMarginC.toFixed(0)} °C`}
            tone={state.metrics.thermalMarginC < 10 ? '#ff6b6b' : '#63d6a3'}
          />
          <MetricBar label="EKF CONVERGENCE" value={state.metrics.ekfConvergence} max={100} display={`${state.metrics.ekfConvergence.toFixed(0)} %`} tone="#62d9ef" />
        </div>
        <div className="hint-flex">
          <HowPopover
            title="Drill score"
            formula={'S = 0.34 (100 - dv/2.5) + 0.33 (100 T/40) + 0.33 E\nclamp S, dv >= 0, T in [-20, 60], E in [0, 100]'}
            steps={[
              'Every decision applies deterministic deltas to dv, thermal margin T and EKF convergence E.',
              'The three sub-scores are normalized to 0-100 and weighted almost equally.',
              'A poor branch can burn margin or diverge the filter, lowering the final grade.',
              'The debrief grades the run and the best score per scenario is kept for the session.',
            ]}
          />
        </div>

        {state.status === 'active' && step ? (
          <>
            <div className="drill-prompt">
              <AlertTriangle size={13} />
              <span>{step.prompt}</span>
            </div>
            <div className="drill-telemetry">
              {step.telemetry.map((line) => (
                <span key={line}>{line}</span>
              ))}
            </div>
            <div className="drill-actions">
              {step.actions.map((action) => (
                <button key={action.id} className="drill-action" onClick={() => chooseAction(action.id)}>
                  <b>{action.label}</b>
                  <small>{action.detail}</small>
                </button>
              ))}
            </div>
          </>
        ) : (
          <div className="drill-debrief">
            <div className="drill-score">
              <Gauge size={16} />
              <span className="drill-score-value">{state.score}</span>
              <span className="drill-score-grade">{drillGrade(state.score)}</span>
            </div>
            <div className="drill-outcome">
              {state.log.map((entry) => (
                <div key={entry.step} className="drill-outcome-row">
                  <Badge variant={QUALITY_VARIANT[entry.quality]}>{entry.quality.toUpperCase()}</Badge>
                  <span>{entry.outcome}</span>
                </div>
              ))}
            </div>
            <div className="console-actions">
              <button className="primary-btn" onClick={() => setState(startDrill(drillId))}>
                <RotateCcw size={11} /> FLY IT AGAIN
              </button>
              <button className="ghost-btn" onClick={() => chooseDrill(DRILLS[(DRILLS.findIndex((d) => d.id === drillId) + 1) % DRILLS.length].id)}>
                NEXT SCENARIO
              </button>
            </div>
          </div>
        )}
      </Panel>

      {state.log.length > 0 && (
        <Panel title="Flight Log" meta={`${state.log.length} DECISIONS`}>
          <Table>
            <TableHeader>
              <TableRow>
                <TableHead>#</TableHead>
                <TableHead>ACTION</TableHead>
                <TableHead>VERDICT</TableHead>
              </TableRow>
            </TableHeader>
            <TableBody>
              {state.log.map((entry) => (
                <TableRow key={entry.step}>
                  <TableCell className="is-mono">{entry.step}</TableCell>
                  <TableCell>{entry.action}</TableCell>
                  <TableCell>
                    <Badge variant={QUALITY_VARIANT[entry.quality]}>{entry.quality.toUpperCase()}</Badge>
                  </TableCell>
                </TableRow>
              ))}
            </TableBody>
          </Table>
          <div className="hint-note">
            SCORE = 34% Δv EFFICIENCY + 33% THERMAL MARGIN + 33% EKF CONVERGENCE
          </div>
        </Panel>
      )}
    </>
  );
}
