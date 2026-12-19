import { useEffect, useRef } from 'react';
import { AetherScene } from '../render/AetherScene';
import type { MissionWorld } from '../sim/world';

interface SceneViewProps {
  world: MissionWorld;
}

export function SceneView({ world }: SceneViewProps) {
  const containerRef = useRef<HTMLDivElement>(null);

  useEffect(() => {
    const container = containerRef.current;
    if (!container) return;
    const scene = new AetherScene(container, world);
    return () => scene.dispose();
  }, [world]);

  return <div ref={containerRef} className="scene-view" />;
}
