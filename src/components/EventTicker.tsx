import type { SimEvent } from '../sim/world';
import { formatMissionTime } from '../sim/burnSequencer';

interface EventTickerProps {
  events: SimEvent[];
}

export function EventTicker({ events }: EventTickerProps) {
  const latest = events.slice(0, 5);
  return (
    <footer className="event-ticker">
      <span className="ticker-label">EVENT LOG</span>
      <div className="ticker-items">
        {latest.length === 0 && <span className="ticker-item is-info">AWAITING TELEMETRY…</span>}
        {latest.map((event) => (
          <span key={event.id} className={`ticker-item is-${event.kind}`}>
            <span className="ticker-time">{formatMissionTime(event.t)}</span>
            {event.message}
          </span>
        ))}
      </div>
    </footer>
  );
}
