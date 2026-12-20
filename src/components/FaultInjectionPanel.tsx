import { useMemo, useState } from 'react';
import { DEFAULT_FAULTS, runFaultScenario, type FaultConfig } from '../sim/faultGnc';
import { useCanvas } from '../ui/useLiveCanvas';
import { drawText, plotSeries } from '../ui/canvas';
import { Panel } from './Panel';

interface FaultToggleProps {
  label: string;
  active: boolean;
  onToggle: () => void;
}

const FaultToggle = ({ label, active, onToggle }: FaultToggleProps) => (
  <button className={`audio-btn ${active ? 'is-on' : ''}`} onClick={onToggle}>
    {label}
  </button>
);

export function FaultInjectionPanel() {
  const [config, setConfig] = useState<FaultConfig>(DEFAULT_FAULTS);
  const result = useMemo(() => runFaultScenario(config), [config]);

  const toggle = (key: 'starTrackerBlinded' | 'gyroBias' | 'thrusterStuck') =>
    setConfig((prev) => ({ ...prev, [key]: !prev[key] }));

  const canvasRef = useCanvas(
    (ctx, w, h) => {
      const pad = 7;
      const duration = config.durationS;
      const maxError = Math.max(result.naivePeakDeg, result.ftPeakDeg, 1);
      const xOf = (t: number) => pad + (t / duration) * (w - pad * 2);

      if (config.starTrackerBlinded) {
        ctx.fillStyle = 'rgba(217, 160, 91, 0.10)';
        ctx.fillRect(xOf(config.blindStartS), pad, xOf(config.blindEndS) - xOf(config.blindStartS), h - pad * 2);
        drawText(ctx, 'ST BLIND', xOf(config.blindStartS) + 3, 11, 'rgba(217,160,91,0.8)');
      }
      if (config.thrusterStuck) {
        ctx.strokeStyle = 'rgba(194, 91, 82, 0.5)';
        ctx.setLineDash([3, 3]);
        ctx.beginPath();
        ctx.moveTo(xOf(config.stuckStartS), pad);
        ctx.lineTo(xOf(config.stuckStartS), h - pad);
        ctx.stroke();
        ctx.setLineDash([]);
        drawText(ctx, 'THR', xOf(config.stuckStartS) + 3, h - 10, 'rgba(194,91,82,0.8)');
      }

      plotSeries(
        ctx,
        w,
        h,
        [
          { data: result.points.map((p) => p.naiveErrorDeg), color: '#c25b52', width: 1.2 },
          { data: result.points.map((p) => p.ftErrorDeg), color: '#7da88a', width: 1.4 },
        ],
        { min: 0, max: maxError, padding: pad, grid: false },
      );
      drawText(ctx, 'POINTING ERROR °', 8, 11, 'rgba(220,210,195,0.6)');
      drawText(ctx, 'NAIVE', w - 46, 11, '#c25b52');
      drawText(ctx, 'FT GNC', w - 46, 21, '#7da88a');
    },
    [result, config],
  );

  return (
    <Panel title="GNC Fault Injection" meta={config.starTrackerBlinded || config.gyroBias || config.thrusterStuck ? 'FAULTS ARMED' : 'CLEAN'}>
      <div className="audio-controls">
        <FaultToggle label="STAR-TRACKER BLIND" active={config.starTrackerBlinded} onToggle={() => toggle('starTrackerBlinded')} />
        <FaultToggle label="IMU GYRO BIAS" active={config.gyroBias} onToggle={() => toggle('gyroBias')} />
        <FaultToggle label="THRUSTER STUCK" active={config.thrusterStuck} onToggle={() => toggle('thrusterStuck')} />
      </div>
      <canvas ref={canvasRef} className="math-canvas" style={{ marginTop: 9 }} />
      <div className="plan-grid">
        <div><span>NAIVE PEAK</span><b className="is-red">{result.naivePeakDeg.toFixed(2)}°</b></div>
        <div><span>FT PEAK</span><b className="is-green">{result.ftPeakDeg.toFixed(2)}°</b></div>
        <div><span>FT STEADY</span><b>{result.ftSteadyErrorDeg.toFixed(2)}°</b></div>
        <div><span>BIAS EST</span><b>{result.biasFinalDegS.toFixed(3)}°/s</b></div>
        <div><span>BIAS TRUTH</span><b>{result.biasTruthDegS.toFixed(3)}°/s</b></div>
        <div><span>STUCK DETECT</span><b>{result.stuckDetectedAtS === null ? '--' : `${result.stuckDetectedAtS.toFixed(1)} s`}</b></div>
        <div><span>ST REJECTED</span><b>{result.blindRejected}</b></div>
        <div><span>NAIVE STEADY</span><b>{result.naiveSteadyErrorDeg.toFixed(2)}°</b></div>
        <div><span>RECOVERY</span><b className={result.ftSteadyErrorDeg < 1 ? 'is-green' : 'is-red'}>{result.ftSteadyErrorDeg < 1 ? 'STABLE' : 'DEGRADED'}</b></div>
      </div>
      <div className="hint-note">
        INNOVATION GATING REJECTS THE SUN-LOCKED STAR TRACKER · GYRO BIAS IS ESTIMATED IN THE FILTER · A DISTURBANCE OBSERVER DETECTS, ISOLATES AND RECONFIGURES AROUND THE STUCK THRUSTER
      </div>
    </Panel>
  );
}
