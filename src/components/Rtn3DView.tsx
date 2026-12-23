import { useEffect, useMemo, useRef } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import type { ConjunctionEvent, Propagator } from '../sim/conjunction';

interface Rtn3DViewProps {
  event: ConjunctionEvent;
  primary: Propagator | null;
  secondary: Propagator | null;
  /** Post-avoidance miss distance (km) from the burn planner, if any. */
  postBurnMissKm?: number;
}

interface SceneHandles {
  renderer: THREE.WebGLRenderer;
  scene: THREE.Scene;
  camera: THREE.PerspectiveCamera;
  controls: OrbitControls;
  frame: number;
  dispose: () => void;
}

type RtnVec = [number, number, number];

const toRtn = (r: RtnVec, v: RtnVec, deltaR: RtnVec): RtnVec => {
  const rn = Math.hypot(r[0], r[1], r[2]) || 1;
  const radial: RtnVec = [r[0] / rn, r[1] / rn, r[2] / rn];
  const h: RtnVec = [r[1] * v[2] - r[2] * v[1], r[2] * v[0] - r[0] * v[2], r[0] * v[1] - r[1] * v[0]];
  const hn = Math.hypot(h[0], h[1], h[2]) || 1;
  const normal: RtnVec = [h[0] / hn, h[1] / hn, h[2] / hn];
  const transverse: RtnVec = [
    normal[1] * radial[2] - normal[2] * radial[1],
    normal[2] * radial[0] - normal[0] * radial[2],
    normal[0] * radial[1] - normal[1] * radial[0],
  ];
  return [
    radial[0] * deltaR[0] + radial[1] * deltaR[1] + radial[2] * deltaR[2],
    transverse[0] * deltaR[0] + transverse[1] * deltaR[1] + transverse[2] * deltaR[2],
    normal[0] * deltaR[0] + normal[1] * deltaR[1] + normal[2] * deltaR[2],
  ];
};

const cross = (a: RtnVec, b: RtnVec): RtnVec => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
const unit = (a: RtnVec): RtnVec => {
  const n = Math.hypot(a[0], a[1], a[2]) || 1;
  return [a[0] / n, a[1] / n, a[2] / n];
};
const scale = (a: RtnVec, s: number): RtnVec => [a[0] * s, a[1] * s, a[2] * s];
const add = (a: RtnVec, b: RtnVec): RtnVec => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];

/** RTN (radial, transverse, normal) -> Three world (x radial, y normal, z -transverse). */
const toWorld = (vector: RtnVec): THREE.Vector3 => new THREE.Vector3(vector[0], vector[2], -vector[1]);

function line(points: THREE.Vector3[], color: number, opacity = 1, dashed = false): THREE.Line {
  const geometry = new THREE.BufferGeometry().setFromPoints(points);
  const material = dashed
    ? new THREE.LineDashedMaterial({ color, transparent: opacity < 1, opacity, dashSize: 0.3, gapSize: 0.2 })
    : new THREE.LineBasicMaterial({ color, transparent: opacity < 1, opacity });
  const object = new THREE.Line(geometry, material);
  if (dashed) object.computeLineDistances();
  return object;
}

export function Rtn3DView({ event, primary, secondary, postBurnMissKm }: Rtn3DViewProps) {
  const mountRef = useRef<HTMLDivElement | null>(null);
  const handlesRef = useRef<SceneHandles | null>(null);

  const geometry = useMemo(() => {
    const tca = event.tcaS;
    const spanS = 900;
    const samples = 41;
    const ribbon: RtnVec[] = [];
    let tcaMiss: RtnVec = [event.bPlane.missKm, 0, 0];
    let tcaVelocity: RtnVec = [0, 0, 1];
    for (let index = 0; index < samples; index++) {
      const timeS = tca - spanS + (2 * spanS * index) / (samples - 1);
      const a = primary?.(timeS);
      const b = secondary?.(timeS);
      if (!a || !b) continue;
      const rtn = toRtn(a.r, a.v, [b.r[0] - a.r[0], b.r[1] - a.r[1], b.r[2] - a.r[2]]);
      ribbon.push(rtn);
      if (Math.abs(timeS - tca) < (2 * spanS) / (samples - 1)) {
        tcaMiss = rtn;
        const relV = [b.v[0] - a.v[0], b.v[1] - a.v[1], b.v[2] - a.v[2]] as RtnVec;
        tcaVelocity = toRtn(a.r, a.v, relV);
      }
    }
    const velocityHat = unit(tcaVelocity);
    let xiAxis = unit(cross(tcaMiss, tcaVelocity));
    if (Math.hypot(xiAxis[0], xiAxis[1], xiAxis[2]) < 1e-9) xiAxis = unit(cross(velocityHat, [0, 0, 1]));
    const zetaAxis = unit(cross(velocityHat, xiAxis));
    return { ribbon, tcaMiss, xiAxis, zetaAxis, velocityHat };
  }, [event, primary, secondary]);

  useEffect(() => {
    const mount = mountRef.current;
    if (!mount) return;
    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setSize(mount.clientWidth || 640, mount.clientHeight || 320);
    renderer.setClearColor(0x05080d, 1);
    mount.appendChild(renderer.domElement);

    const scene = new THREE.Scene();
    scene.fog = new THREE.Fog(0x05080d, 60, 260);
    const camera = new THREE.PerspectiveCamera(46, (mount.clientWidth || 640) / (mount.clientHeight || 320), 0.01, 4000);

    const { ribbon, tcaMiss, xiAxis, zetaAxis } = geometry;
    const points = ribbon.map((entry) => toWorld(entry));
    const hbrKm = Math.max(event.hardBodyKm, 1e-4);
    const cylinderKm = Math.max(event.bPlane.majorSigmaKm * 3, hbrKm * 4, 0.2);
    const extent = points.reduce((span, point) => Math.max(span, point.length()), cylinderKm);
    const span = Math.max(extent, 0.5);

    camera.position.set(span * 1.1, span * 0.9, span * 1.2);
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;
    controls.update();

    scene.add(new THREE.HemisphereLight(0x9fb4d0, 0x0a0d12, 0.9));
    const sun = new THREE.DirectionalLight(0xfff2df, 1.4);
    sun.position.set(-span, span * 1.4, span);
    scene.add(sun);

    const grid = new THREE.PolarGridHelper(span * 1.6, 8, 6, 64, 0x1c2a36, 0x121c25);
    scene.add(grid);

    // Primary asset at the RTN origin.
    scene.add(new THREE.Mesh(
      new THREE.SphereGeometry(Math.max(span * 0.012, 0.02), 20, 16),
      new THREE.MeshStandardMaterial({ color: 0x62d9ef, emissive: 0x123a44, metalness: 0.4, roughness: 0.4 }),
    ));

    // RTN axes.
    const axisLength = span * 0.35;
    const axes: Array<[RtnVec, number]> = [[[1, 0, 0], 0xff6b6b], [[0, 1, 0], 0x7ee787], [[0, 0, 1], 0x79a8ff]];
    for (const [direction, color] of axes) {
      const arrow = new THREE.ArrowHelper(toWorld(direction), new THREE.Vector3(), axisLength, color, span * 0.06, span * 0.03);
      scene.add(arrow);
    }

    // Secondary relative trajectory ribbon.
    scene.add(line(points, 0xd977ff, 0.95));

    // Miss vector and hard-body keep-out sphere.
    scene.add(line([new THREE.Vector3(), toWorld(tcaMiss)], 0xffb454, 0.9, true));
    scene.add(new THREE.Mesh(
      new THREE.SphereGeometry(Math.max(hbrKm, span * 0.012), 16, 12),
      new THREE.MeshBasicMaterial({ color: 0xff6b6b, wireframe: true, transparent: true, opacity: 0.5 }),
    ));

    // B-plane encounter disk and 1-sigma / 3-sigma covariance ellipses.
    const diskRadius = Math.max(event.bPlane.majorSigmaKm * 3, hbrKm * 3, span * 0.05);
    const diskPoints: THREE.Vector3[] = [];
    for (let index = 0; index <= 96; index++) {
      const angle = (2 * Math.PI * index) / 96;
      diskPoints.push(toWorld(add(scale(xiAxis, diskRadius * Math.cos(angle)), scale(zetaAxis, diskRadius * Math.sin(angle)))));
    }
    scene.add(line(diskPoints, 0x8b98a8, 0.35));
    const covariance = event.bPlane.covariance;
    const trace = covariance[0] + covariance[2];
    const discriminant = Math.sqrt(Math.max(0, ((covariance[0] - covariance[2]) / 2) ** 2 + covariance[1] ** 2));
    const majorSigma = Math.sqrt(Math.max(trace / 2 + discriminant, 0));
    const minorSigma = Math.sqrt(Math.max(trace / 2 - discriminant, 0));
    const rotation = 0.5 * Math.atan2(2 * covariance[1], covariance[0] - covariance[2]);
    for (const [sigmas, color] of [[1, 0x62d9ef], [3, 0xffb454]] as Array<[number, number]>) {
      const ellipsePoints: THREE.Vector3[] = [];
      for (let index = 0; index <= 96; index++) {
        const angle = (2 * Math.PI * index) / 96;
        const x = sigmas * majorSigma * Math.cos(angle);
        const y = sigmas * minorSigma * Math.sin(angle);
        const rotatedX = x * Math.cos(rotation) - y * Math.sin(rotation);
        const rotatedY = x * Math.sin(rotation) + y * Math.cos(rotation);
        ellipsePoints.push(toWorld(add(tcaMiss, add(scale(xiAxis, rotatedX), scale(zetaAxis, rotatedY)))));
      }
      scene.add(line(ellipsePoints, color, 0.85));
    }

    // Post-avoidance ghost miss marker.
    if (postBurnMissKm !== undefined) {
      const missDirection = unit(tcaMiss);
      const ghost = scale(missDirection, postBurnMissKm);
      const ghostMesh = new THREE.Mesh(
        new THREE.SphereGeometry(Math.max(span * 0.01, 0.015), 12, 10),
        new THREE.MeshBasicMaterial({ color: 0x7ee787 }),
      );
      ghostMesh.position.copy(toWorld(ghost));
      scene.add(ghostMesh);
      scene.add(line([toWorld(tcaMiss), toWorld(ghost)], 0x7ee787, 0.7, true));
    }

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
      frame,
      dispose: () => {
        disposed = true;
        cancelAnimationFrame(frame);
        observer.disconnect();
        controls.dispose();
        scene.traverse((object) => {
          if (object instanceof THREE.Mesh || object instanceof THREE.Line) {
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
  }, [geometry, event, postBurnMissKm]);

  const probability = event.probability;
  return (
    <div className="rtn-3d">
      <div className="rtn-3d-canvas" ref={mountRef} role="img" aria-label="Interactive 3D RTN conjunction viewport with B-plane covariance ellipses" />
      <div className="rtn-3d-legend">
        <span><i style={{ background: '#ff6b6b' }} />R</span>
        <span><i style={{ background: '#7ee787' }} />T</span>
        <span><i style={{ background: '#79a8ff' }} />N</span>
        <span><i style={{ background: '#62d9ef' }} />1σ</span>
        <span><i style={{ background: '#ffb454' }} />3σ</span>
        <span><i style={{ background: '#d977ff' }} />REL TRAJ</span>
      </div>
      <div className="rtn-3d-readout">
        <span><b>Pc</b> {probability.toExponential(2)}</span>
        <span><b>MISS</b> {(event.missKm * 1000).toFixed(0)} m</span>
        <span><b>REL v</b> {event.relativeVelocityKmS.toFixed(2)} km/s</span>
        {postBurnMissKm !== undefined && <span><b>POST-CAM</b> {(postBurnMissKm * 1000).toFixed(0)} m</span>}
      </div>
    </div>
  );
}
