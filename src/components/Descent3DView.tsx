import { useEffect, useMemo, useRef, useState } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { dragAccelerationAt, type AeroModel, type AtmosphereModel, type Descent6DofSolution, type TerrainHazard } from '../sim/poweredDescent6dof';

interface Descent3DViewProps {
  solution: Descent6DofSolution;
  hazards: TerrainHazard[];
  /** Atmosphere for the live drag-force readout, when the site has one. */
  atmosphere?: AtmosphereModel;
  aero?: AeroModel;
  /** Tilt safety wall drawn as a cone around the local vertical. */
  tiltMaxDeg?: number;
}

interface SceneHandles {
  renderer: THREE.WebGLRenderer;
  scene: THREE.Scene;
  camera: THREE.PerspectiveCamera;
  controls: OrbitControls;
  vehicle: THREE.Group;
  plume: THREE.Mesh;
  thrustArrow: THREE.ArrowHelper;
  rcs: THREE.Mesh[];
  slosh: THREE.Mesh;
  tiltCone: THREE.Mesh;
  frame: number;
  dispose: () => void;
}

/** Pad-relative lunar DEM: gentle maria undulation with crater bowls, flat at the pad. */
function terrainHeight(x: number, z: number): number {
  const flatten = Math.min(1, Math.hypot(x, z) / 700);
  const undulation = 28 * Math.sin(x / 850) * Math.cos(z / 1100) + 14 * Math.sin((x + z) / 1600);
  const crater = -55 * Math.exp(-((x - 2600) ** 2 + (z + 1800) ** 2) / (2 * 900 ** 2));
  return (undulation + crater) * flatten;
}

/** ENU (x east, y north, z up) -> Three world (x east, y up, z south). */
function toWorld(vector: readonly [number, number, number]): THREE.Vector3 {
  return new THREE.Vector3(vector[0], vector[2], -vector[1]);
}

const ENU_TO_WORLD = new THREE.Quaternion(-Math.SQRT1_2, 0, 0, Math.SQRT1_2);

export function Descent3DView({ solution, hazards, atmosphere, aero, tiltMaxDeg = 25 }: Descent3DViewProps) {
  const mountRef = useRef<HTMLDivElement | null>(null);
  const handlesRef = useRef<SceneHandles | null>(null);
  const [index, setIndex] = useState(0);
  const [playing, setPlaying] = useState(false);
  const [speed, setSpeed] = useState(1);
  const lastIndex = solution.nodes.length - 1;
  const indexRef = useRef(index);

  const node = solution.nodes[Math.min(lastIndex, Math.max(0, Math.round(index)))];

  useEffect(() => {
    indexRef.current = index;
  }, [index]);

  // Build the Three.js scene once per solution / hazard field.
  useEffect(() => {
    const mount = mountRef.current;
    if (!mount) return;
    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setSize(mount.clientWidth || 640, mount.clientHeight || 320);
    renderer.setClearColor(0x05080d, 1);
    mount.appendChild(renderer.domElement);

    const scene = new THREE.Scene();
    scene.fog = new THREE.Fog(0x05080d, 12000, 32000);
    const camera = new THREE.PerspectiveCamera(48, (mount.clientWidth || 640) / (mount.clientHeight || 320), 10, 60000);
    const trajectoryPoints = solution.nodes.map((trajectoryNode) => toWorld(trajectoryNode.positionM));
    const bounds = new THREE.Box3().setFromPoints([...trajectoryPoints, new THREE.Vector3(0, 0, 0)]);
    const center = bounds.getCenter(new THREE.Vector3());
    const extent = bounds.getSize(new THREE.Vector3());
    const span = Math.max(extent.x, extent.y, extent.z, 2000);
    camera.position.set(center.x + span * 0.85, center.y + span * 0.75, center.z + span * 1.1);
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.target.copy(center);
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;
    controls.maxPolarAngle = Math.PI * 0.49;
    controls.update();

    scene.add(new THREE.HemisphereLight(0x9fb4d0, 0x0a0d12, 0.9));
    const sun = new THREE.DirectionalLight(0xfff2df, 1.5);
    sun.position.set(-6000, 9000, 4000);
    scene.add(sun);

    const terrainGeometry = new THREE.PlaneGeometry(18000, 18000, 90, 90);
    terrainGeometry.rotateX(-Math.PI / 2);
    const positions = terrainGeometry.attributes.position as THREE.BufferAttribute;
    for (let i = 0; i < positions.count; i++) {
      positions.setY(i, terrainHeight(positions.getX(i), positions.getZ(i)));
    }
    terrainGeometry.computeVertexNormals();
    const terrain = new THREE.Mesh(
      terrainGeometry,
      new THREE.MeshStandardMaterial({ color: 0x2b313a, roughness: 1, metalness: 0.02 }),
    );
    scene.add(terrain);

    const grid = new THREE.PolarGridHelper(9000, 12, 10, 64, 0x1c2a36, 0x121c25);
    grid.position.y = 4;
    scene.add(grid);

    // Hazard keep-out volumes, drawn as translucent wireframes.
    for (const hazard of hazards) {
      const isCylinder = hazard.kind === 'cylinder';
      const height = isCylinder ? hazard.topM : hazard.heightM;
      const radius = isCylinder ? hazard.radiusM : hazard.baseRadiusM;
      const geometry = isCylinder
        ? new THREE.CylinderGeometry(radius, radius, height, 28, 1, true)
        : new THREE.ConeGeometry(radius, height, 28, 1, true);
      const material = new THREE.MeshBasicMaterial({
        color: isCylinder ? 0xff6b6b : 0xffb454,
        transparent: true,
        opacity: 0.16,
        side: THREE.DoubleSide,
        depthWrite: false,
      });
      const mesh = new THREE.Mesh(geometry, material);
      mesh.position.set(hazard.centerXy[0], height / 2, -hazard.centerXy[1]);
      scene.add(mesh);
      const edges = new THREE.LineSegments(
        new THREE.EdgesGeometry(geometry, 24),
        new THREE.LineBasicMaterial({ color: isCylinder ? 0xff6b6b : 0xffb454, transparent: true, opacity: 0.55 }),
      );
      edges.position.copy(mesh.position);
      scene.add(edges);
    }

    const padRing = new THREE.Mesh(
      new THREE.RingGeometry(90, 150, 48),
      new THREE.MeshBasicMaterial({ color: 0xffb454, side: THREE.DoubleSide, transparent: true, opacity: 0.9 }),
    );
    padRing.rotation.x = -Math.PI / 2;
    padRing.position.y = 2;
    scene.add(padRing);

    // Tilt safety wall: an open cone around the local vertical, apex at the
    // vehicle and half-angle equal to the tilt limit.
    const coneHeight = 1400;
    const coneGeometry = new THREE.CylinderGeometry(
      Math.tan((tiltMaxDeg * Math.PI) / 180) * coneHeight,
      0,
      coneHeight,
      40,
      1,
      true,
    );
    coneGeometry.translate(0, coneHeight / 2, 0);
    const tiltCone = new THREE.Mesh(
      coneGeometry,
      new THREE.MeshBasicMaterial({ color: 0xffb454, transparent: true, opacity: 0.05, side: THREE.DoubleSide, depthWrite: false }),
    );
    tiltCone.add(new THREE.LineSegments(
      new THREE.EdgesGeometry(coneGeometry, 28),
      new THREE.LineBasicMaterial({ color: 0xffb454, transparent: true, opacity: 0.28 }),
    ));
    scene.add(tiltCone);

    const trajectory = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints(trajectoryPoints),
      new THREE.LineBasicMaterial({ color: 0x62d9ef }),
    );
    scene.add(trajectory);
    for (let k = 0; k < trajectoryPoints.length; k += 2) {
      const marker = new THREE.Mesh(
        new THREE.SphereGeometry(30, 8, 8),
        new THREE.MeshBasicMaterial({ color: k === trajectoryPoints.length - 1 ? 0xffb454 : 0x62d9ef }),
      );
      marker.position.copy(trajectoryPoints[k]);
      scene.add(marker);
    }

    const vehicle = new THREE.Group();
    vehicle.scale.setScalar(3);
    const bodyGeometry = new THREE.CylinderGeometry(48, 62, 150, 12);
    bodyGeometry.rotateX(Math.PI / 2);
    const body = new THREE.Mesh(bodyGeometry, new THREE.MeshStandardMaterial({ color: 0xd7dde6, metalness: 0.55, roughness: 0.35 }));
    vehicle.add(body);
    const nozzleGeometry = new THREE.ConeGeometry(44, 70, 12, 1, true);
    nozzleGeometry.rotateX(Math.PI / 2);
    const nozzle = new THREE.Mesh(nozzleGeometry, new THREE.MeshStandardMaterial({ color: 0x7e8794, metalness: 0.8, roughness: 0.25 }));
    nozzle.position.z = -108;
    vehicle.add(nozzle);
    const windowMesh = new THREE.Mesh(
      new THREE.SphereGeometry(18, 12, 8),
      new THREE.MeshBasicMaterial({ color: 0x62d9ef }),
    );
    windowMesh.position.set(0, 0, 52);
    vehicle.add(windowMesh);
    scene.add(vehicle);

    const plume = new THREE.Mesh(
      new THREE.ConeGeometry(34, 300, 14, 1, true),
      new THREE.MeshBasicMaterial({ color: 0xff9a4d, transparent: true, opacity: 0.4, blending: THREE.AdditiveBlending, depthWrite: false, side: THREE.DoubleSide }),
    );
    scene.add(plume);

    const thrustArrow = new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(), 420, 0xff9a4d, 90, 44);
    scene.add(thrustArrow);

    const rcs: THREE.Mesh[] = [];
    for (const [x, y] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
      const puff = new THREE.Mesh(
        new THREE.SphereGeometry(16, 8, 8),
        new THREE.MeshBasicMaterial({ color: 0x9fd8ff, transparent: true, opacity: 0 }),
      );
      puff.position.set(x * 78, y * 78, 30);
      vehicle.add(puff);
      rcs.push(puff);
    }

    const slosh = new THREE.Mesh(
      new THREE.SphereGeometry(17, 12, 10),
      new THREE.MeshBasicMaterial({ color: 0x62d9ef, transparent: true, opacity: 0.85 }),
    );
    vehicle.add(slosh);

    let frame = 0;
    let disposed = false;
    const animate = () => {
      if (disposed) return;
      frame = requestAnimationFrame(animate);
      controls.update();
      renderer.render(scene, camera);
    };
    animate();

    const resize = () => {
      if (!mount.clientWidth || !mount.clientHeight) return;
      camera.aspect = mount.clientWidth / mount.clientHeight;
      camera.updateProjectionMatrix();
      renderer.setSize(mount.clientWidth, mount.clientHeight);
    };
    const observer = new ResizeObserver(resize);
    observer.observe(mount);

    handlesRef.current = {
      renderer,
      scene,
      camera,
      controls,
      vehicle,
      plume,
      thrustArrow,
      rcs,
      slosh,
      tiltCone,
      frame,
      dispose: () => {
        disposed = true;
        cancelAnimationFrame(frame);
        observer.disconnect();
        controls.dispose();
        scene.traverse((object) => {
          if (object instanceof THREE.Mesh || object instanceof THREE.Line || object instanceof THREE.LineSegments) {
            object.geometry.dispose();
            const material = object.material;
            if (Array.isArray(material)) material.forEach((entry) => entry.dispose());
            else material.dispose();
          }
        });
        renderer.dispose();
        if (renderer.domElement.parentElement === mount) mount.removeChild(renderer.domElement);
      },
    };
    return () => {
      handlesRef.current?.dispose();
      handlesRef.current = null;
    };
  }, [solution, hazards]);

  // Drive the vehicle pose, plume, RCS puffs and slosh from the scrub index.
  useEffect(() => {
    const handles = handlesRef.current;
    if (!handles) return;
    const position = toWorld(node.positionM);
    handles.vehicle.position.copy(position);
    const attitude = new THREE.Quaternion(node.attitude[1], node.attitude[2], node.attitude[3], node.attitude[0]);
    handles.vehicle.quaternion.copy(ENU_TO_WORLD.clone().multiply(attitude));
    const thrustDirection = toWorld([
      node.thrustN[0] / Math.max(node.thrustMagnitudeN, 1e-9),
      node.thrustN[1] / Math.max(node.thrustMagnitudeN, 1e-9),
      node.thrustN[2] / Math.max(node.thrustMagnitudeN, 1e-9),
    ]);
    if (thrustDirection.lengthSq() < 1e-9) thrustDirection.set(0, 1, 0);
    thrustDirection.normalize();
    handles.thrustArrow.position.copy(position);
    handles.thrustArrow.setDirection(thrustDirection);
    const plumeDirection = thrustDirection.clone().negate();
    handles.plume.position.copy(position).addScaledVector(plumeDirection, 190);
    handles.plume.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), thrustDirection);
    const throttle = Math.max(0, Math.min(1, node.throttle));
    (handles.plume.material as THREE.MeshBasicMaterial).opacity = 0.12 + 0.5 * throttle;
    handles.plume.scale.setScalar(0.35 + 0.85 * throttle);
    handles.plume.visible = throttle > 0.01;
    const torqueRatio = Math.min(1, Math.hypot(node.torqueNm[0], node.torqueNm[1], node.torqueNm[2]) / 800);
    handles.rcs.forEach((puff, i) => {
      (puff.material as THREE.MeshBasicMaterial).opacity = 0.65 * torqueRatio * (0.4 + 0.6 * Math.abs(Math.sin(index * 0.9 + i)));
      puff.scale.setScalar(0.6 + 1.1 * torqueRatio);
    });
    handles.slosh.position.set(node.sloshM[0] * 4, node.sloshM[1] * 4, 10);
    handles.tiltCone.position.copy(position);
  }, [index, node]);

  // Playback clock.
  useEffect(() => {
    if (!playing) return;
    let animation = 0;
    let previous = performance.now();
    const tick = (now: number) => {
      const delta = Math.min(0.1, (now - previous) / 1000);
      previous = now;
      const next = Math.min(lastIndex, indexRef.current + delta * speed * 4);
      setIndex(next);
      if (next >= lastIndex) {
        setPlaying(false);
        return;
      }
      animation = requestAnimationFrame(tick);
    };
    animation = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(animation);
  }, [playing, speed, lastIndex]);

  const altitudeKm = node.positionM[2] / 1000;
  const verticalSpeedMs = node.velocityMS[2];
  const horizontalSpeedMs = Math.hypot(node.velocityMS[0], node.velocityMS[1]);
  const clearance = Number.isFinite(node.hazardClearanceM) ? `${node.hazardClearanceM.toFixed(0)} m` : 'CLEAR';
  const dragN = useMemo(() => {
    if (!atmosphere || !aero) return 0;
    const acceleration = dragAccelerationAt(node.positionM, node.velocityMS, node.massKg, atmosphere, aero);
    return Math.hypot(acceleration[0], acceleration[1], acceleration[2]) * node.massKg;
  }, [node, atmosphere, aero]);
  const hud = useMemo(
    () => ([
      ['t', `${node.tS.toFixed(0)} s`],
      ['alt', `${altitudeKm.toFixed(2)} km`],
      ['vv', `${verticalSpeedMs.toFixed(1)} m/s`],
      ['vh', `${horizontalSpeedMs.toFixed(1)} m/s`],
      ['thrust', `${(node.thrustMagnitudeN / 1000).toFixed(1)} kN`],
      ...(atmosphere ? [['drag', `${(dragN / 1000).toFixed(1)} kN`]] : []),
      ['tilt', `${node.tiltDeg.toFixed(1)} / ${tiltMaxDeg}°`],
      ['mass', `${node.massKg.toFixed(0)} kg`],
      ['miss', `${solution.terminalMissCm.toFixed(1)} cm`],
      ['clearance', clearance],
    ] as Array<[string, string]>),
    [node, altitudeKm, verticalSpeedMs, horizontalSpeedMs, dragN, atmosphere, tiltMaxDeg, clearance, solution.terminalMissCm],
  );

  return (
    <div className="descent-3d">
      <div className="descent-3d-canvas" ref={mountRef} role="img" aria-label="Interactive 3D powered-descent viewport with lunar terrain, hazard keep-outs and vehicle attitude" />
      <div className="descent-3d-hud">
        {hud.map(([label, value]) => (
          <span key={label}><b>{label}</b> {value}</span>
        ))}
      </div>
      <div className="descent-timeline">
        <button type="button" className="timeline-button" onClick={() => setPlaying((value) => !value)} aria-label={playing ? 'Pause descent playback' : 'Play descent playback'}>
          {playing ? '❚❚' : '▶'}
        </button>
        <input
          type="range"
          min={0}
          max={lastIndex}
          step={0.01}
          value={index}
          onChange={(event) => {
            setPlaying(false);
            setIndex(Number(event.target.value));
          }}
          aria-label="Descent timeline scrubber"
        />
        <span className="timeline-readout">{node.tS.toFixed(0)} / {solution.horizonS.toFixed(0)} s</span>
        {[1, 5, 20, 50].map((rate) => (
          <button key={rate} type="button" className={`timeline-button${speed === rate ? ' active' : ''}`} onClick={() => setSpeed(rate)}>
            {rate}×
          </button>
        ))}
      </div>
    </div>
  );
}
