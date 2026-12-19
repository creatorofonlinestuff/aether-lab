import { useState } from 'react';
import type { MissionWorld, Snapshot } from '../sim/world';
import { routeViaGoMesh } from '../api/remote';
import { eciToEcef } from '../sim/orbit';
import { groundStationEcef, stationById } from '../sim/groundStations';
import { routeBetween, type RouteResult } from '../sim/meshRouter';
import { Panel } from './Panel';

interface MeshPanelProps {
  world: MissionWorld;
  snapshot: Snapshot;
}

interface EdgeResult {
  route: RouteResult;
  source: 'GO EDGE' | 'TS FALLBACK';
  at: number;
}

export function MeshPanel({ world, snapshot }: MeshPanelProps) {
  const [edge, setEdge] = useState<EdgeResult | null>(null);
  const [pending, setPending] = useState(false);

  const pingEdge = async () => {
    const from = stationById(world.routeChain[0]);
    const to = stationById(world.routeChain[1]);
    if (!from || !to) return;
    setPending(true);
    const positions = world.satPositions(world.clock);
    const satellites = world.sats
      .filter((s) => s.alive)
      .map((s) => ({ id: s.id, pos: eciToEcef(positions.get(s.id) ?? [0, 0, 0], world.clock) }));
    const fromEp = { id: from.short, pos: groundStationEcef(from) };
    const toEp = { id: to.short, pos: groundStationEcef(to) };
    const remote = await routeViaGoMesh(fromEp, toEp, satellites, world.islRangeKm);
    if (remote) {
      setEdge({ route: remote, source: 'GO EDGE', at: world.clock });
    } else {
      const local = routeBetween(fromEp, toEp, satellites, { maxRangeKm: world.islRangeKm });
      setEdge({ route: local, source: 'TS FALLBACK', at: world.clock });
    }
    setPending(false);
  };

  return (
    <Panel title="Laser Mesh Routing" meta={`${snapshot.islLinks} ISL`} className="mesh-panel">
      <div className="route-chain">
        {world.routeChain.map((id, index) => (
          <span key={`${id}-${index}`} className="route-chain-node">
            {stationById(id)?.short ?? id.toUpperCase()}
            {index < world.routeChain.length - 1 && <span className="route-chain-arrow">→</span>}
          </span>
        ))}
      </div>
      <div className="route-list">
        {snapshot.routes.length === 0 && <div className="empty-note">NO ROUTE PAIR CONFIGURED</div>}
        {snapshot.routes.map((route) => (
          <div key={`${route.from}-${route.to}`} className={`route-card ${route.reachable ? 'is-ok' : 'is-fail'}`}>
            <div className="route-head">
              <span className="route-pair">{route.from} → {route.to}</span>
              <span className={`route-state ${route.reachable ? 'is-ok' : 'is-fail'}`}>
                {route.reachable ? 'LINKED' : 'NO PATH'}
              </span>
            </div>
            <div className="route-metrics">
              <span><b>{route.reachable ? route.latencyMs.toFixed(2) : '--'}</b> ms one-way</span>
              <span><b>{route.reachable ? (route.latencyMs * 2).toFixed(2) : '--'}</b> ms rtt</span>
              <span><b>{route.reachable ? route.path.length - 1 : '--'}</b> hops</span>
              <span><b>{route.reachable ? route.totalKm.toFixed(0) : '--'}</b> km</span>
            </div>
            {route.reachable && (
              <div className="route-path" title={route.path.join(' → ')}>
                {route.path.join(' · ')}
              </div>
            )}
          </div>
        ))}
      </div>
      <div className="edge-actions">
        <button className="ghost-btn" onClick={pingEdge} disabled={pending}>
          {pending ? 'PINGING…' : 'PING GO EDGE ROUTER'}
        </button>
        {edge && (
          <div className={`edge-result ${edge.source === 'GO EDGE' ? 'is-go' : 'is-fallback'}`}>
            <span className="edge-source">[{edge.source}]</span>
            <span>{edge.route.reachable ? `${edge.route.latencyMs.toFixed(2)} ms · ${edge.route.path.length - 1} hops` : 'UNREACHABLE'}</span>
            <span className="edge-at">T+{edge.at.toFixed(0)}s</span>
          </div>
        )}
      </div>
    </Panel>
  );
}
