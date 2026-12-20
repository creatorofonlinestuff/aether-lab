import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { createEarthTextures } from './earthTexture';
import {
  ATMOSPHERE_FRAGMENT,
  ATMOSPHERE_VERTEX,
  CLOUD_FRAGMENT,
  CLOUD_VERTEX,
  EARTH_FRAGMENT,
  EARTH_VERTEX,
} from './shaders';
import type { MissionWorld } from '../sim/world';
import { EARTH_ROTATION_RAD_S, R_EARTH } from '../sim/constants';
import { ecefToEci, elementsAtTime, sampleOrbitPath, stateFromElements } from '../sim/orbit';
import { GROUND_STATIONS, groundStationEcef, type GroundStation } from '../sim/groundStations';
import { propagateDebris } from '../sim/kessler';
import { segmentOccludedBySphere } from '../sim/meshRouter';
import { sunDirectionAt } from '../sim/sun';
import { lunarPointAt, MOON_RADIUS_KM, MOON_SOI_KM } from '../sim/lunar';
import { uncertainty } from '../state/uncertainty';
import { ellipsePointsKm, mcOverlay } from '../state/mcOverlay';
import { clamp } from '../sim/vec';
import type { Vec3 } from '../sim/vec';

const KM = 0.001;
const EARTH_SCENE_RADIUS = R_EARTH * KM;
const SAT_CAPACITY = 320;
const DEBRIS_CAPACITY = 4000;
const ISL_CAPACITY = 1600;
const ORBIT_SAMPLES = 160;

const toScene = (v: Vec3, target = new THREE.Vector3()): THREE.Vector3 =>
  target.set(v[0], v[2], -v[1]).multiplyScalar(KM);

const vecToKm = (v: THREE.Vector3): Vec3 => [v.x / KM, v.y / KM, v.z / KM];

interface GroundMarker {
  station: GroundStation;
  group: THREE.Group;
  ring: THREE.Mesh;
  label: HTMLDivElement;
}

interface OrbitLine {
  line: THREE.Line;
  positions: Float32Array;
  orbitAttr: THREE.BufferAttribute;
}

export class AetherScene {
  private world: MissionWorld;
  private container: HTMLElement;
  private renderer: THREE.WebGLRenderer;
  private scene = new THREE.Scene();
  private camera: THREE.PerspectiveCamera;
  private controls: OrbitControls;
  private earthGroup = new THREE.Group();
  private earthUniforms: { uLand: { value: THREE.Texture }; uCities: { value: THREE.Texture }; uSunDir: { value: THREE.Vector3 }; uTime: { value: number } };
  private cloudUniforms: { uSunDir: { value: THREE.Vector3 }; uTime: { value: number } };
  private sunDir = new THREE.Vector3(1, 0.25, 0.45).normalize();
  private satMesh: THREE.InstancedMesh;
  private orbitGroup = new THREE.Group();
  private orbitLines = new Map<string, OrbitLine>();
  private previewLine: THREE.Line | null = null;
  private previewSignature = '';
  private islLine: THREE.LineSegments;
  private islPositions = new Float32Array(ISL_CAPACITY * 2 * 3);
  private islColors = new Float32Array(ISL_CAPACITY * 2 * 3);
  private debrisPoints: THREE.Points;
  private debrisPositions = new Float32Array(DEBRIS_CAPACITY * 3);
  private debrisColors = new Float32Array(DEBRIS_CAPACITY * 3);
  private selectedRing: THREE.Mesh;
  private covarianceMesh: THREE.Mesh;
  private moonGroup = new THREE.Group();
  private moonMesh: THREE.Mesh | null = null;
  private soiShell: THREE.Mesh | null = null;
  private lunarPathLine: THREE.Line | null = null;
  private lastLunarVersion = -1;
  private mcRing: THREE.Line | null = null;
  private mcVersion = -1;
  private sunLight: THREE.DirectionalLight;
  private packets: THREE.Mesh[] = [];
  private groundMarkers: GroundMarker[] = [];
  private overlay: HTMLDivElement;
  private resizeObserver: ResizeObserver;
  private raf = 0;
  private lastFrame = 0;
  private lastOrbitUpdate = 0;
  private lastPresetId = '';
  private lastSatCount = -1;
  private disposed = false;
  private tempMatrix = new THREE.Matrix4();
  private tempVec = new THREE.Vector3();
  private tempVec2 = new THREE.Vector3();
  private identityQuat = new THREE.Quaternion();
  private tempColor = new THREE.Color();
  private scaleVec = new THREE.Vector3(1, 1, 1);

  constructor(container: HTMLElement, world: MissionWorld) {
    this.container = container;
    this.world = world;
    const width = Math.max(container.clientWidth, 320);
    const height = Math.max(container.clientHeight, 240);

    this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.setSize(width, height);
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    container.appendChild(this.renderer.domElement);

    this.scene.background = new THREE.Color(0x06080f);

    this.camera = new THREE.PerspectiveCamera(45, width / height, 0.1, 3000);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.06;
    this.controls.enablePan = false;
    this.controls.minDistance = EARTH_SCENE_RADIUS * 1.3;
    this.controls.maxDistance = 420;
    this.controls.rotateSpeed = 0.5;
    this.controls.zoomSpeed = 0.7;

    this.overlay = document.createElement('div');
    this.overlay.className = 'scene-labels';
    container.appendChild(this.overlay);

    this.buildStars();
    const textures = createEarthTextures();
    this.earthUniforms = {
      uLand: { value: textures.land },
      uCities: { value: textures.cities },
      uSunDir: { value: this.sunDir.clone() },
      uTime: { value: 0 },
    };
    this.cloudUniforms = { uSunDir: { value: this.sunDir.clone() }, uTime: { value: 0 } };
    this.buildEarth();
    this.buildGroundMarkers();

    const satGeometry = new THREE.OctahedronGeometry(0.085, 0);
    const satMaterial = new THREE.MeshBasicMaterial({ color: 0xffffff });
    this.satMesh = new THREE.InstancedMesh(satGeometry, satMaterial, SAT_CAPACITY);
    this.satMesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
    this.satMesh.frustumCulled = false;
    this.scene.add(this.satMesh);

    this.scene.add(this.orbitGroup);

    const islGeometry = new THREE.BufferGeometry();
    islGeometry.setAttribute('position', new THREE.BufferAttribute(this.islPositions, 3).setUsage(THREE.DynamicDrawUsage));
    islGeometry.setAttribute('color', new THREE.BufferAttribute(this.islColors, 3).setUsage(THREE.DynamicDrawUsage));
    const islMaterial = new THREE.LineBasicMaterial({
      vertexColors: true,
      transparent: true,
      opacity: 0.62,
      blending: THREE.AdditiveBlending,
      depthWrite: false,
    });
    this.islLine = new THREE.LineSegments(islGeometry, islMaterial);
    this.islLine.frustumCulled = false;
    this.scene.add(this.islLine);

    const debrisGeometry = new THREE.BufferGeometry();
    debrisGeometry.setAttribute('position', new THREE.BufferAttribute(this.debrisPositions, 3).setUsage(THREE.DynamicDrawUsage));
    debrisGeometry.setAttribute('color', new THREE.BufferAttribute(this.debrisColors, 3).setUsage(THREE.DynamicDrawUsage));
    this.debrisPoints = new THREE.Points(
      debrisGeometry,
      new THREE.PointsMaterial({
        size: 0.05,
        vertexColors: true,
        transparent: true,
        opacity: 0.9,
        blending: THREE.AdditiveBlending,
        depthWrite: false,
        sizeAttenuation: true,
      }),
    );
    this.debrisPoints.frustumCulled = false;
    this.scene.add(this.debrisPoints);

    this.selectedRing = new THREE.Mesh(
      new THREE.RingGeometry(0.20, 0.24, 40),
      new THREE.MeshBasicMaterial({ color: 0xffb454, transparent: true, opacity: 0.9, side: THREE.DoubleSide, depthWrite: false }),
    );
    this.scene.add(this.selectedRing);

    this.covarianceMesh = new THREE.Mesh(
      new THREE.SphereGeometry(1, 20, 14),
      new THREE.MeshBasicMaterial({
        color: 0xc98a5e,
        wireframe: true,
        transparent: true,
        opacity: 0.28,
        depthWrite: false,
      }),
    );
    this.covarianceMesh.visible = false;
    this.scene.add(this.covarianceMesh);

    this.sunLight = new THREE.DirectionalLight(0xfff2dd, 2.2);
    this.scene.add(this.sunLight);
    this.scene.add(new THREE.AmbientLight(0x3a3026, 1.1));
    this.buildLunarVisuals();

    for (let k = 0; k < 2; k++) {
      const packet = new THREE.Mesh(
        new THREE.SphereGeometry(0.07, 12, 12),
        new THREE.MeshBasicMaterial({ color: 0x34d399, transparent: true, opacity: 0.95, blending: THREE.AdditiveBlending }),
      );
      packet.visible = false;
      this.packets.push(packet);
      this.scene.add(packet);
    }

    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(container);
    this.resize();
    this.focusPreset();
    this.lastPresetId = world.presetId;
    this.lastFrame = performance.now();
    this.raf = requestAnimationFrame(this.frame);
  }

  private buildStars(): void {
    const count = 2600;
    const positions = new Float32Array(count * 3);
    const colors = new Float32Array(count * 3);
    for (let k = 0; k < count; k++) {
      const z = Math.random() * 2 - 1;
      const phi = Math.random() * Math.PI * 2;
      const r = Math.sqrt(1 - z * z);
      const radius = 500 + Math.random() * 400;
      positions[k * 3] = r * Math.cos(phi) * radius;
      positions[k * 3 + 1] = z * radius;
      positions[k * 3 + 2] = r * Math.sin(phi) * radius;
      const tint = 0.65 + Math.random() * 0.35;
      colors[k * 3] = tint * (0.85 + Math.random() * 0.15);
      colors[k * 3 + 1] = tint * (0.9 + Math.random() * 0.1);
      colors[k * 3 + 2] = tint;
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
    this.scene.add(
      new THREE.Points(
        geometry,
        new THREE.PointsMaterial({ size: 1.15, vertexColors: true, transparent: true, opacity: 0.85, sizeAttenuation: true, depthWrite: false }),
      ),
    );
  }

  private buildEarth(): void {
    const earthGeometry = new THREE.SphereGeometry(EARTH_SCENE_RADIUS, 128, 96);
    const earthMaterial = new THREE.ShaderMaterial({
      uniforms: this.earthUniforms,
      vertexShader: EARTH_VERTEX,
      fragmentShader: EARTH_FRAGMENT,
    });
    const earth = new THREE.Mesh(earthGeometry, earthMaterial);
    this.earthGroup.add(earth);

    const cloudGeometry = new THREE.SphereGeometry(EARTH_SCENE_RADIUS * 1.004, 96, 64);
    const cloudMaterial = new THREE.ShaderMaterial({
      uniforms: this.cloudUniforms,
      vertexShader: CLOUD_VERTEX,
      fragmentShader: CLOUD_FRAGMENT,
      transparent: true,
      depthWrite: false,
    });
    const clouds = new THREE.Mesh(cloudGeometry, cloudMaterial);
    this.earthGroup.add(clouds);

    this.scene.add(this.earthGroup);

    const atmosphereGeometry = new THREE.SphereGeometry(EARTH_SCENE_RADIUS * 1.045, 96, 64);
    const atmosphereMaterial = new THREE.ShaderMaterial({
      vertexShader: ATMOSPHERE_VERTEX,
      fragmentShader: ATMOSPHERE_FRAGMENT,
      blending: THREE.AdditiveBlending,
      side: THREE.BackSide,
      transparent: true,
      depthWrite: false,
    });
    this.scene.add(new THREE.Mesh(atmosphereGeometry, atmosphereMaterial));
  }

  private buildGroundMarkers(): void {
    for (const station of GROUND_STATIONS) {
      const pos = toScene(groundStationEcef(station));
      const normal = pos.clone().normalize();
      const color = station.role === 'endpoint' ? 0xffb454 : 0x4fd8ff;
      const group = new THREE.Group();
      group.position.copy(pos);
      group.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), normal);
      const ring = new THREE.Mesh(
        new THREE.RingGeometry(0.045, 0.062, 28),
        new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.95, side: THREE.DoubleSide, depthWrite: false }),
      );
      group.add(ring);
      const core = new THREE.Mesh(
        new THREE.SphereGeometry(0.018, 8, 8),
        new THREE.MeshBasicMaterial({ color: 0xffffff }),
      );
      group.add(core);
      this.earthGroup.add(group);
      const label = document.createElement('div');
      label.className = `gs-label ${station.role === 'endpoint' ? 'is-endpoint' : ''}`;
      label.textContent = station.short;
      this.overlay.appendChild(label);
      this.groundMarkers.push({ station, group, ring, label });
    }
  }

  private focusPreset(): void {
    const presets: Record<string, number> = { navic: 55, 'leo-mesh': 17, hohmann: 30, kessler: 18, lunar: 45 };
    const distance = presets[this.world.presetId] ?? 20;
    this.camera.position.set(distance * 0.62, distance * 0.34, distance * 0.72);
    this.controls.target.set(0, 0, 0);
    this.controls.update();
  }

  private createMoonTexture(): THREE.CanvasTexture {
    const canvas = document.createElement('canvas');
    canvas.width = 1024;
    canvas.height = 512;
    const ctx = canvas.getContext('2d')!;
    ctx.fillStyle = '#8d867a';
    ctx.fillRect(0, 0, 1024, 512);
    let seed = 7;
    const rand = () => {
      seed = (seed * 1664525 + 1013904223) >>> 0;
      return seed / 4294967296;
    };
    for (let k = 0; k < 14; k++) {
      const x = rand() * 1024;
      const y = 60 + rand() * 380;
      const r = 40 + rand() * 110;
      const grad = ctx.createRadialGradient(x, y, 0, x, y, r);
      grad.addColorStop(0, 'rgba(66,62,56,0.5)');
      grad.addColorStop(1, 'rgba(66,62,56,0)');
      ctx.fillStyle = grad;
      ctx.beginPath();
      ctx.arc(x, y, r, 0, Math.PI * 2);
      ctx.fill();
    }
    for (let k = 0; k < 900; k++) {
      const x = rand() * 1024;
      const y = rand() * 512;
      const r = 0.6 + rand() * 7;
      ctx.fillStyle = `rgba(60,56,50,${0.15 + rand() * 0.25})`;
      ctx.beginPath();
      ctx.arc(x, y, r, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = `rgba(204,198,186,${0.12 + rand() * 0.2})`;
      ctx.lineWidth = 0.8;
      ctx.beginPath();
      ctx.arc(x, y, r, 0, Math.PI * 2);
      ctx.stroke();
    }
    const texture = new THREE.CanvasTexture(canvas);
    texture.colorSpace = THREE.SRGBColorSpace;
    texture.anisotropy = 4;
    return texture;
  }

  private buildLunarVisuals(): void {
    this.moonMesh = new THREE.Mesh(
      new THREE.SphereGeometry(MOON_RADIUS_KM * KM, 64, 48),
      new THREE.MeshStandardMaterial({ map: this.createMoonTexture(), roughness: 1, metalness: 0 }),
    );
    this.moonGroup.add(this.moonMesh);
    this.soiShell = new THREE.Mesh(
      new THREE.SphereGeometry(MOON_SOI_KM * KM, 40, 28),
      new THREE.MeshBasicMaterial({
        color: 0xc98a5e,
        wireframe: true,
        transparent: true,
        opacity: 0.05,
        depthWrite: false,
      }),
    );
    this.moonGroup.add(this.soiShell);
    this.moonGroup.visible = false;
    this.scene.add(this.moonGroup);
  }

  private updateLunar(clock: number): void {
    const mission = this.world.lunar;
    if (!mission) {
      this.moonGroup.visible = false;
      if (this.lunarPathLine) this.lunarPathLine.visible = false;
      return;
    }
    const sample = lunarPointAt(mission, clock);
    if (sample) toScene(sample.moon, this.moonGroup.position);
    this.moonGroup.visible = true;
    if (this.lastLunarVersion !== this.world.lunarVersion) {
      this.lastLunarVersion = this.world.lunarVersion;
      if (this.lunarPathLine) {
        this.scene.remove(this.lunarPathLine);
        this.lunarPathLine.geometry.dispose();
        (this.lunarPathLine.material as THREE.Material).dispose();
      }
      const points = mission.points.map((p) => toScene(p.r));
      this.lunarPathLine = new THREE.Line(
        new THREE.BufferGeometry().setFromPoints(points),
        new THREE.LineBasicMaterial({ color: 0xc98a5e, transparent: true, opacity: 0.55, depthWrite: false }),
      );
      this.scene.add(this.lunarPathLine);
    }
    if (this.lunarPathLine) this.lunarPathLine.visible = true;
  }

  private resize(): void {
    const width = Math.max(this.container.clientWidth, 320);
    const height = Math.max(this.container.clientHeight, 240);
    this.renderer.setSize(width, height);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
  }

  private syncPreset(): void {
    if (this.world.presetId !== this.lastPresetId) {
      this.lastPresetId = this.world.presetId;
      for (const [, entry] of this.orbitLines) {
        this.orbitGroup.remove(entry.line);
        entry.line.geometry.dispose();
        (entry.line.material as THREE.Material).dispose();
      }
      this.orbitLines.clear();
      this.lastSatCount = -1;
      this.focusPreset();
    }
  }

  private updateOrbitLines(clock: number, force: boolean, positions: Map<string, Vec3>): void {
    const now = performance.now();
    if (!force && now - this.lastOrbitUpdate < 450) return;
    this.lastOrbitUpdate = now;

    const alive = this.world.sats.filter((s) => s.alive && !(s.path && s.path.length > 0));
    for (const sat of alive) {
      let entry = this.orbitLines.get(sat.id);
      if (!entry) {
        const positions = new Float32Array((ORBIT_SAMPLES + 1) * 3);
        const orbitAttr = new THREE.BufferAttribute(positions, 3);
        orbitAttr.setUsage(THREE.DynamicDrawUsage);
        const geometry = new THREE.BufferGeometry();
        geometry.setAttribute('position', orbitAttr);
        const material = new THREE.LineBasicMaterial({
          color: new THREE.Color(sat.color),
          transparent: true,
          opacity: 0.2,
          blending: THREE.AdditiveBlending,
          depthWrite: false,
        });
        const line = new THREE.Line(geometry, material);
        line.frustumCulled = false;
        this.orbitGroup.add(line);
        entry = { line, positions, orbitAttr };
        this.orbitLines.set(sat.id, entry);
      }
      const el = elementsAtTime(sat.orbit, clock, { j2: true });
      const path = sampleOrbitPath(el, ORBIT_SAMPLES);
      const p = this.tempVec;
      for (let k = 0; k < path.length; k++) {
        toScene(path[k], p);
        entry.positions[k * 3] = p.x;
        entry.positions[k * 3 + 1] = p.y;
        entry.positions[k * 3 + 2] = p.z;
      }
      entry.orbitAttr.needsUpdate = true;
      const material = entry.line.material as THREE.LineBasicMaterial;
      material.opacity = sat.id === this.world.selectedId ? 0.75 : 0.18;
    }
    for (const [id, entry] of this.orbitLines) {
      if (!this.world.sats.some((s) => s.id === id && s.alive)) {
        this.orbitGroup.remove(entry.line);
        entry.line.geometry.dispose();
        (entry.line.material as THREE.Material).dispose();
        this.orbitLines.delete(id);
      }
    }
    void positions;
  }

  private updatePreview(): void {
    const orbit = this.world.previewOrbit;
    if (!orbit) {
      if (this.previewLine) {
        this.orbitGroup.remove(this.previewLine);
        this.previewLine.geometry.dispose();
        this.previewLine = null;
        this.previewSignature = '';
      }
      return;
    }
    const signature = [orbit.a, orbit.e, orbit.i, orbit.raan, orbit.argp].map((x) => x.toFixed(5)).join(':');
    if (signature === this.previewSignature && this.previewLine) return;
    this.previewSignature = signature;
    const path = sampleOrbitPath(orbit, 220).map((p) => toScene(p));
    const geometry = new THREE.BufferGeometry().setFromPoints(path);
    if (this.previewLine) {
      this.previewLine.geometry.dispose();
      this.previewLine.geometry = geometry;
    } else {
      this.previewLine = new THREE.Line(
        geometry,
        new THREE.LineBasicMaterial({ color: 0xffb454, transparent: true, opacity: 0.85, blending: THREE.AdditiveBlending, depthWrite: false }),
      );
      this.orbitGroup.add(this.previewLine);
    }
  }

  private updateSatellites(positions: Map<string, Vec3>): void {
    let index = 0;
    for (const sat of this.world.sats) {
      if (!sat.alive) continue;
      const pos = positions.get(sat.id);
      if (!pos) continue;
      toScene(pos, this.tempVec);
      const isSelected = sat.id === this.world.selectedId;
      this.scaleVec.setScalar(isSelected ? 1.7 : 1);
      this.tempMatrix.compose(this.tempVec, this.identityQuat, this.scaleVec);
      this.satMesh.setMatrixAt(index, this.tempMatrix);
      this.tempColor.set(sat.color);
      this.satMesh.setColorAt(index, this.tempColor);
      index++;
      if (index >= SAT_CAPACITY) break;
    }
    this.satMesh.count = index;
    this.satMesh.instanceMatrix.needsUpdate = true;
    if (this.satMesh.instanceColor) this.satMesh.instanceColor.needsUpdate = true;
  }

  private updateIsl(positions: Map<string, Vec3>): void {
    let links = 0;
    const linksCount = Math.min(this.world.meshLinks.length, ISL_CAPACITY);
    for (let k = 0; k < linksCount; k++) {
      const link = this.world.meshLinks[k];
      const a = positions.get(link.a);
      const b = positions.get(link.b);
      if (!a || !b) continue;
      toScene(a, this.tempVec);
      toScene(b, this.tempVec2);
      const base = links * 6;
      this.islPositions[base] = this.tempVec.x;
      this.islPositions[base + 1] = this.tempVec.y;
      this.islPositions[base + 2] = this.tempVec.z;
      this.islPositions[base + 3] = this.tempVec2.x;
      this.islPositions[base + 4] = this.tempVec2.y;
      this.islPositions[base + 5] = this.tempVec2.z;
      const t = Math.min(1, link.distanceKm / Math.max(this.world.islRangeKm, 1));
      const r = 0.05 + 0.15 * t;
      const g = 0.85 - 0.1 * t;
      const bl = 0.9 - 0.55 * t;
      this.islColors[base] = r;
      this.islColors[base + 1] = g;
      this.islColors[base + 2] = bl;
      this.islColors[base + 3] = r;
      this.islColors[base + 4] = g;
      this.islColors[base + 5] = bl;
      links++;
    }
    const geometry = this.islLine.geometry;
    geometry.setDrawRange(0, links * 2);
    (geometry.getAttribute('position') as THREE.BufferAttribute).needsUpdate = true;
    (geometry.getAttribute('color') as THREE.BufferAttribute).needsUpdate = true;
  }

  private updateDebris(clock: number): void {
    let count = 0;
    for (const d of this.world.debris) {
      if (!d.alive) continue;
      const p = propagateDebris(d, clock);
      if (!p) continue;
      toScene(p, this.tempVec);
      this.debrisPositions[count * 3] = this.tempVec.x;
      this.debrisPositions[count * 3 + 1] = this.tempVec.y;
      this.debrisPositions[count * 3 + 2] = this.tempVec.z;
      if (d.source === 'secondary') {
        this.debrisColors[count * 3] = 1.0;
        this.debrisColors[count * 3 + 1] = 0.62;
        this.debrisColors[count * 3 + 2] = 0.2;
      } else {
        this.debrisColors[count * 3] = 1.0;
        this.debrisColors[count * 3 + 1] = 0.32;
        this.debrisColors[count * 3 + 2] = 0.26;
      }
      count++;
      if (count >= DEBRIS_CAPACITY) break;
    }
    const geometry = this.debrisPoints.geometry;
    geometry.setDrawRange(0, count);
    (geometry.getAttribute('position') as THREE.BufferAttribute).needsUpdate = true;
    (geometry.getAttribute('color') as THREE.BufferAttribute).needsUpdate = true;
  }

  private updateGroundLabels(): void {
    const cameraKm = vecToKm(this.camera.position);
    for (let k = 0; k < this.groundMarkers.length; k++) {
      const marker = this.groundMarkers[k];
      marker.group.getWorldPosition(this.tempVec);
      const markerKm = vecToKm(this.tempVec);
      const occluded = segmentOccludedBySphere(cameraKm, markerKm, R_EARTH * 1.001);
      const projected = this.tempVec.clone().project(this.camera);
      const visible = !occluded && projected.z > -1 && projected.z < 1;
      marker.label.style.opacity = visible ? '1' : '0';
      if (visible) {
        marker.label.style.left = `${((projected.x + 1) / 2) * this.container.clientWidth}px`;
        marker.label.style.top = `${((-projected.y + 1) / 2) * this.container.clientHeight}px`;
      }
      const pulse = 1 + Math.sin(this.world.clock * 0.9 + k * 1.7) * 0.18;
      marker.ring.scale.setScalar(pulse);
    }
  }

  private updatePackets(now: number): void {
    const clock = this.world.clock;
    for (let k = 0; k < this.packets.length; k++) {
      const packet = this.packets[k];
      const route = this.world.routes[k];
      if (!route || !route.reachable || route.path.length < 2) {
        packet.visible = false;
        continue;
      }
      const nodes: THREE.Vector3[] = [];
      for (const id of route.path) {
        const station = GROUND_STATIONS.find((s) => s.short === id);
        if (station) {
          nodes.push(toScene(ecefToEci(groundStationEcef(station), clock)));
        } else {
          const sat = this.world.sats.find((s) => s.id === id);
          if (!sat || !sat.alive) continue;
          const el = elementsAtTime(sat.orbit, clock, { j2: true });
          nodes.push(toScene(stateFromElements(el).r));
        }
      }
      if (nodes.length < 2) {
        packet.visible = false;
        continue;
      }
      const cumulative: number[] = [0];
      for (let n = 1; n < nodes.length; n++) cumulative.push(cumulative[n - 1] + nodes[n].distanceTo(nodes[n - 1]));
      const total = cumulative[cumulative.length - 1];
      if (total <= 0) {
        packet.visible = false;
        continue;
      }
      const phase = ((now / 1000) * 0.18 + k * 0.37) % 1;
      const target = phase * total;
      let idx = 1;
      while (idx < cumulative.length - 1 && cumulative[idx] < target) idx++;
      const segStart = cumulative[idx - 1];
      const segLen = cumulative[idx] - segStart || 1;
      const t = (target - segStart) / segLen;
      packet.position.lerpVectors(nodes[idx - 1], nodes[idx], t);
      packet.visible = true;
    }
  }

  private update(now: number): void {
    const clock = this.world.clock;

    this.earthGroup.rotation.y = clock * EARTH_ROTATION_RAD_S;
    toScene(sunDirectionAt(clock), this.sunDir).normalize();
    this.sunLight.position.copy(this.sunDir).multiplyScalar(300);
    this.earthUniforms.uSunDir.value.copy(this.sunDir);
    this.earthUniforms.uTime.value = clock;
    this.cloudUniforms.uSunDir.value.copy(this.sunDir);
    this.cloudUniforms.uTime.value = clock;

    const positions = this.world.satPositions(clock);
    this.updateSatellites(positions);
    this.updateOrbitLines(clock, this.lastSatCount !== this.world.sats.length, positions);
    this.lastSatCount = this.world.sats.length;
    this.updatePreview();
    this.updateIsl(positions);
    this.updateDebris(clock);
    this.updateGroundLabels();
    this.updatePackets(now);
    this.updateLunar(clock);

    const selectedPos = positions.get(this.world.selectedId);
    if (selectedPos) {
      toScene(selectedPos, this.selectedRing.position);
      this.selectedRing.lookAt(this.camera.position);
      const pulse = 1 + Math.sin(now * 0.006) * 0.12;
      this.selectedRing.scale.setScalar(pulse);
      this.selectedRing.visible = true;
    } else {
      this.selectedRing.visible = false;
    }

    if (selectedPos && uncertainty.sigmaKm > 0) {
      toScene(selectedPos, this.covarianceMesh.position);
      this.covarianceMesh.scale.setScalar(Math.max(0.08, uncertainty.sigmaKm * 20 * KM));
      (this.covarianceMesh.material as THREE.MeshBasicMaterial).opacity = clamp(0.45 - uncertainty.sigmaKm * 0.02, 0.08, 0.4);
      this.covarianceMesh.visible = true;
    } else {
      this.covarianceMesh.visible = false;
    }

    if (mcOverlay.version !== this.mcVersion) {
      this.mcVersion = mcOverlay.version;
      if (this.mcRing) {
        this.scene.remove(this.mcRing);
        this.mcRing.geometry.dispose();
        (this.mcRing.material as THREE.Material).dispose();
        this.mcRing = null;
      }
      const points = ellipsePointsKm(mcOverlay).map((p) => toScene(p));
      if (points.length > 1) {
        this.mcRing = new THREE.Line(
          new THREE.BufferGeometry().setFromPoints(points),
          new THREE.LineBasicMaterial({ color: 0x7da88a, transparent: true, opacity: 0.85, depthWrite: false }),
        );
        this.scene.add(this.mcRing);
      }
    }

    if (this.world.presetId === 'lunar' && selectedPos) {
      toScene(selectedPos, this.tempVec2);
      const desiredTarget = this.tempVec2.clone().multiplyScalar(0.5);
      const oldTarget = this.controls.target.clone();
      const nextTarget = oldTarget.clone().lerp(desiredTarget, 0.05);
      const delta = nextTarget.clone().sub(oldTarget);
      this.camera.position.add(delta);
      this.controls.target.copy(nextTarget);
      const desiredDistance = clamp(this.tempVec2.length() * 0.62 + 30, 45, 400);
      const offset = this.camera.position.clone().sub(nextTarget);
      const currentDistance = offset.length();
      if (currentDistance > 1e-6) {
        const nextDistance = currentDistance + (desiredDistance - currentDistance) * 0.03;
        this.camera.position.copy(nextTarget).add(offset.multiplyScalar(nextDistance / currentDistance));
      }
    }

    this.controls.update();
  }

  private frame = (now: number): void => {
    if (this.disposed) return;
    const dt = Math.min((now - this.lastFrame) / 1000, 0.1);
    this.lastFrame = now;
    this.world.tick(dt);
    this.syncPreset();
    this.update(now);
    this.renderer.render(this.scene, this.camera);
    this.raf = requestAnimationFrame(this.frame);
  };

  dispose(): void {
    this.disposed = true;
    cancelAnimationFrame(this.raf);
    this.resizeObserver.disconnect();
    this.controls.dispose();
    this.scene.traverse((obj) => {
      const mesh = obj as THREE.Mesh;
      if (mesh.geometry) mesh.geometry.dispose();
      const material = mesh.material as THREE.Material | THREE.Material[] | undefined;
      if (Array.isArray(material)) material.forEach((m) => m.dispose());
      else material?.dispose();
    });
    this.renderer.dispose();
    this.overlay.remove();
    this.renderer.domElement.remove();
  }
}
