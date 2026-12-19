import type { Snapshot } from '../sim/world';
import { fmt, fmtKm, fmtLat, fmtLon } from '../ui/format';
import { Panel } from './Panel';

interface TelemetryPanelProps {
  snapshot: Snapshot;
}

function Row({ label, value, accent }: { label: string; value: string; accent?: boolean }) {
  return (
    <div className="tel-row">
      <span className="tel-label">{label}</span>
      <span className={`tel-value ${accent ? 'is-accent' : ''}`}>{value}</span>
    </div>
  );
}

export function TelemetryPanel({ snapshot }: TelemetryPanelProps) {
  const sat = snapshot.selected;
  return (
    <Panel
      title="Spacecraft Telemetry"
      meta={sat ? sat.kind.toUpperCase() : 'NO SELECTION'}
      className="telemetry-panel"
    >
      {!sat ? (
        <div className="empty-note">SELECT A VEHICLE FROM THE CONSTELLATION</div>
      ) : (
        <>
          <div className="tel-hero">
            <span className="tel-hero-dot" style={{ background: sat.color }} />
            <span className="tel-hero-name">{sat.name}</span>
            <span className={`tel-hero-state ${sat.alive ? 'is-ok' : 'is-dead'}`}>
              {sat.alive ? 'NOMINAL' : 'LOST'}
            </span>
          </div>
          <div className="tel-section">
            <div className="tel-section-label">STATE VECTOR</div>
            <Row label="ALTITUDE" value={fmtKm(sat.altitudeKm)} accent />
            <Row label="VELOCITY" value={`${sat.speedKmS.toFixed(3)} km/s`} accent />
            <Row label="LAT / LON" value={`${fmtLat(sat.latDeg)} ${fmtLon(sat.lonDeg)}`} />
          </div>
          <div className="tel-section">
            <div className="tel-section-label">OSCULATING ELEMENTS</div>
            <Row label="SEMI-MAJOR" value={fmtKm(sat.aKm, 1)} />
            <Row label="ECCENTRICITY" value={sat.e.toFixed(6)} />
            <Row label="INCLINATION" value={`${sat.inclinationDeg.toFixed(3)}°`} />
            <Row label="RAAN" value={`${sat.raanDeg.toFixed(3)}°`} />
            <Row label="ARGP" value={`${sat.argpDeg.toFixed(3)}°`} />
            <Row label="PERIOD" value={`${sat.periodMin.toFixed(2)} min`} />
          </div>
          <div className="tel-section">
            <div className="tel-section-label">APSIDES</div>
            <div className="apsis-bar">
              <span className="apsis-peri" />
              <span className="apsis-track">
                <span className="apsis-marker" style={{ left: `${Math.max(4, Math.min(96, sat.e * 400))}%` }} />
              </span>
              <span className="apsis-apo" />
            </div>
            <Row label="PERIGEE" value={fmtKm(sat.perigeeKm)} />
            <Row label="APOGEE" value={fmtKm(sat.apogeeKm)} />
          </div>
        </>
      )}
      {snapshot.debrisTotal > 0 && (
        <div className="tel-section">
          <div className="tel-section-label">DEBRIS FIELD</div>
          <div className="stat-grid">
            <div className="stat-cell"><span className="stat-value">{fmt(snapshot.debrisTotal)}</span><span className="stat-label">TRACKED</span></div>
            <div className="stat-cell"><span className="stat-value">{fmt(snapshot.debrisAlive)}</span><span className="stat-label">PROPAGATING</span></div>
            <div className="stat-cell"><span className="stat-value">{fmt(snapshot.debrisDecayed)}</span><span className="stat-label">DECAYED</span></div>
            <div className="stat-cell"><span className="stat-value">{fmt(snapshot.collisions)}</span><span className="stat-label">IMPACTS</span></div>
          </div>
        </div>
      )}
    </Panel>
  );
}
