import { useEffect, useState } from 'react';
import type { MissionWorld, Snapshot } from '../sim/world';
import { CORRIDOR_TOLERANCE_DEG, NOMINAL_CORRIDOR_DEG } from '../sim/lunar';
import { Panel } from './Panel';

interface LunarPanelProps {
  world: MissionWorld;
  snapshot: Snapshot;
}

export function LunarPanel({ world, snapshot }: LunarPanelProps) {
  const [tli, setTli] = useState(snapshot.lunarTliVyKmS);
  const [solving, setSolving] = useState(false);

  useEffect(() => {
    setTli(snapshot.lunarTliVyKmS);
  }, [snapshot.lunarTliVyKmS]);

  useEffect(() => {
    const id = window.setTimeout(() => {
      if (Math.abs(tli - snapshot.lunarTliVyKmS) > 1e-6) {
        setSolving(true);
        world.setLunarTli(tli);
        setSolving(false);
      }
    }, 280);
    return () => window.clearTimeout(id);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [tli]);

  const metrics = snapshot.lunarMetrics;
  const corridorOk = metrics ? Math.abs(metrics.corridorDeg - NOMINAL_CORRIDOR_DEG) <= CORRIDOR_TOLERANCE_DEG : false;

  return (
    <Panel title="Lunar Free-Return" meta={solving ? 'RE-SOLVING…' : snapshot.lunarPhase || 'CR3BP'}>
      {!metrics ? (
        <div className="empty-note">NO FREE-RETURN SOLUTION FOR THIS TLI · ADJUST THE INJECTION SPEED</div>
      ) : (
        <>
          <div className="plan-grid">
            <div><span>PERISELENE</span><b>{metrics.periseleneKm.toFixed(0)} km</b></div>
            <div><span>LUNAR SOI</span><b className={metrics.soiEntry ? 'is-green' : ''}>{metrics.soiEntry ? 'ENTERED' : 'MISSED'}</b></div>
            <div><span>CORRIDOR</span><b className={corridorOk ? 'is-green' : 'is-red'}>{metrics.corridorDeg.toFixed(2)}°</b></div>
            <div><span>PEAK G</span><b className={metrics.peakG > 12 ? 'is-red' : ''}>{metrics.peakG.toFixed(1)} g</b></div>
            <div><span>HEAT FLUX</span><b>{metrics.peakHeatFluxMW.toFixed(1)} MW/m²</b></div>
            <div><span>THERMAL LOAD</span><b>{metrics.thermalLoadMJ.toFixed(0)} MJ</b></div>
            <div><span>DURATION</span><b>{(metrics.durationS / 86400).toFixed(2)} d</b></div>
            <div><span>RETURN</span><b className={metrics.returned ? 'is-green' : ''}>{metrics.returned ? 'EARTH' : 'COAST'}</b></div>
            <div><span>TLI</span><b>{snapshot.lunarTliVyKmS.toFixed(4)} km/s</b></div>
          </div>
          <div className="slider-row" style={{ marginTop: 10 }}>
            <div className="slider-head">
              <span>TRANSLUNAR INJECTION SPEED</span>
              <b>{tli.toFixed(4)} km/s</b>
            </div>
            <input
              type="range"
              min={10.5936}
              max={11.1936}
              step={0.0002}
              value={tli}
              onChange={(e) => setTli(Number(e.target.value))}
            />
          </div>
          <div className="hint-note">
            RE-INTEGRATES THE CR3BP WITH ADAPTIVE RK45 · NOMINAL CORRIDOR {NOMINAL_CORRIDOR_DEG.toFixed(1)}° ± {CORRIDOR_TOLERANCE_DEG.toFixed(1)}° ·
            EARTH–MOON FRAME · PERISELENE ABOVE THE LUNAR SURFACE
          </div>
          <div className="console-actions">
            <button className="ghost-btn" onClick={() => { world.clock = 0; }}>REPLAY FROM TLI</button>
            <span className="edge-source">MOON SOI 66,183 km</span>
          </div>
        </>
      )}
    </Panel>
  );
}
