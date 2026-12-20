import { useEffect, useMemo, useRef, useState, type ReactNode } from 'react';
import { ChevronDown } from 'lucide-react';
import { eulerStep, specificEnergy, verletStep } from '../sim/integrators';
import { solveLambert } from '../sim/lambert';
import { elementsAtTime, stateFromElements, stateToElements } from '../sim/orbit';
import { simulateBangBang, switchingCurveSamples } from '../sim/pontryagin';
import { OrbitEkf, gaussianPair } from '../sim/ekf';
import { mulberry32 } from '../sim/monteCarlo';
import { simulateLyapunov } from '../sim/lyapunov';
import {
  dopplerTone,
  eclipseFactor,
  initialPower,
  radialVelocityKmS,
  relativisticDoppler,
  stepPower,
} from '../sim/doppler';
import { sunDirectionAt } from '../sim/sun';
import { MU_EARTH, R_EARTH } from '../sim/constants';
import { dot, norm, sub, type Vec3 } from '../sim/vec';
import { useTicker } from '../ui/useLiveCanvas';
import { useElementSize } from '../ui/useElementSize';
import { uncertainty } from '../state/uncertainty';
import { kalmanViaPython, optimalControlViaGo } from '../api/remote';
import { SvgPlot, SvgXYPlot, type XYSeries } from './viz/SvgPlot';
import { HowPopover } from './viz/HowPopover';
import { Table, TableBody, TableCell, TableRow } from './ui/table';

const CYAN = '#62d9ef';
const AMBER = '#f5b453';
const GREEN = '#63d6a3';
const RED = '#ff6b6b';
const VIOLET = '#a78bfa';

function MathCard({
  index,
  title,
  formula,
  intuition,
  method,
  children,
  defaultOpen,
}: {
  index: string;
  title: string;
  formula: string;
  intuition: string;
  method: string[];
  children: ReactNode;
  defaultOpen?: boolean;
}) {
  const [open, setOpen] = useState(Boolean(defaultOpen));
  return (
    <div className="math-card">
      <div className="math-card-head">
        <button className="math-card-toggle" onClick={() => setOpen((o) => !o)} aria-expanded={open}>
          <span className="math-title">
            <span className="math-index">{index}</span>
            {title}
          </span>
          <ChevronDown size={12} className={`math-chevron ${open ? 'is-open' : ''}`} />
        </button>
        <HowPopover title={title} formula={formula} steps={method} />
      </div>
      {open && (
        <div className="math-card-body">
          <div className="math-formula">{formula}</div>
          <div className="math-intuition">{intuition}</div>
          {children}
        </div>
      )}
    </div>
  );
}

function Vars({ items }: { items: [string, string][] }) {
  const rows: [string, string][][] = [];
  for (let i = 0; i < items.length; i += 3) rows.push(items.slice(i, i + 3));
  return (
    <Table className="math-vars-table">
      <TableBody>
        {rows.map((row, rowIndex) => (
          <TableRow key={rowIndex}>
            {row.map(([label, value]) => (
              <TableCell key={label}>
                <span className="math-var-label">{label}</span>
                <b className="math-var-value">{value}</b>
              </TableCell>
            ))}
            {row.length < 3 && <TableCell colSpan={3 - row.length} />}
          </TableRow>
        ))}
      </TableBody>
    </Table>
  );
}

// ------------------------- 1 · Symplectic integrator -------------------------

const CIRCULAR = { r: [7000, 0, 0] as Vec3, v: [0, 7.5459, 0] as Vec3 };

function IntegratorCard() {
  const data = useMemo(() => {
    const e0 = specificEnergy(CIRCULAR);
    let verlet = CIRCULAR;
    let euler = CIRCULAR;
    const verletDrift: number[] = [];
    const eulerDrift: number[] = [];
    for (let k = 0; k < 220; k++) {
      for (let j = 0; j < 40; j++) {
        verlet = verletStep(verlet, 0.5);
        euler = eulerStep(euler, 0.5);
      }
      verletDrift.push(Math.abs((specificEnergy(verlet) - e0) / e0));
      eulerDrift.push(Math.abs((specificEnergy(euler) - e0) / e0));
    }
    return { verletDrift, eulerDrift };
  }, []);
  const t = useTicker(5);
  const cursor = Math.min(data.verletDrift.length, Math.floor(t * 22) + 2);
  const vNow = data.verletDrift[cursor - 1];
  const eNow = data.eulerDrift[cursor - 1];
  const range = useMemo(() => {
    const all = [...data.verletDrift, ...data.eulerDrift].filter((v) => v > 0);
    return { min: Math.min(...all), max: Math.max(...all) };
  }, [data]);
  return (
    <>
      <SvgPlot
        height={110}
        logScale
        min={range.min}
        max={range.max}
        cursor={cursor - 1}
        yLabel="|ΔE / E₀|"
        xLabel="ORBIT WINDOW"
        series={[
          { data: data.eulerDrift, color: RED, label: 'EULER', width: 1.2 },
          { data: data.verletDrift, color: GREEN, label: 'VERLET', width: 1.5 },
        ]}
      />
      <Vars
        items={[
          ['VERLET ΔE/E₀', vNow.toExponential(2)],
          ['EULER ΔE/E₀', eNow.toExponential(2)],
          ['EULER / VERLET', `${(eNow / Math.max(vNow, 1e-16)).toFixed(0)}×`],
        ]}
      />
      <div className="math-footnote">SYMPLECTIC VERLET KEEPS TOTAL ENERGY BOUNDED ACROSS THOUSANDS OF ORBITS · EULER SPIRALS OUT.</div>
    </>
  );
}

// ------------------------- 2 · Lambert + CW -------------------------

function LambertCard() {
  const t = useTicker(5);
  const theta = t * 0.22;
  const r1: Vec3 = [7000, 0, 0];
  const r2: Vec3 = [9000 * Math.cos(theta), 9000 * Math.sin(theta), 1500 * Math.sin(theta * 0.7)];
  const dt = 2400;
  const solution = solveLambert(r1, r2, dt);
  const arc = useMemo(() => {
    if (!solution) return [] as Vec3[];
    const elements = stateToElements(r1, solution.v1, 0);
    return Array.from({ length: 41 }, (_, k) => stateFromElements(elementsAtTime(elements, (k / 40) * dt)).r);
  }, [solution, r1[0]]); // eslint-disable-line react-hooks/exhaustive-deps

  const series: XYSeries[] = [];
  if (arc.length > 1) series.push({ points: arc.map((p) => [p[0], p[1]]), color: AMBER, label: 'TRANSFER ARC', width: 1.6 });
  series.push({ points: [[r1[0], r1[1]]], color: CYAN, label: 'r₁', dots: true });
  series.push({ points: [[r2[0], r2[1]]], color: GREEN, label: 'r₂', dots: true });
  if (solution) {
    series.push({
      points: [
        [r1[0], r1[1]],
        [r1[0] + solution.v1[0] * 240, r1[1] + solution.v1[1] * 240],
      ],
      color: VIOLET,
      label: 'v₁',
      dashed: true,
    });
  }

  return (
    <>
      <SvgXYPlot
        height={170}
        series={series}
        rings={[{ radius: R_EARTH, color: 'rgba(98,217,239,0.35)', label: 'EARTH' }]}
        xLabel="ECI X km"
        yLabel="ECI Y km"
      />
      <Vars
        items={[
          ['|v₁|', solution ? `${norm(solution.v1).toFixed(3)} km/s` : 'NO SOLN'],
          ['|v₂|', solution ? `${norm(solution.v2).toFixed(3)} km/s` : '--'],
          ['TRANSFER ∠', solution ? `${((solution.transferAngleRad * 180) / Math.PI).toFixed(1)}°` : '--'],
          ['ITERATIONS', solution ? String(solution.iterations) : '--'],
          ['TOF', `${dt} s`],
          ['BRANCH', 'PROGRADE'],
        ]}
      />
      <div className="math-footnote">STUMPFF C(z), S(z) BISECTION CONVERGES THE UNIVERSAL VARIABLE χ UNTIL THE CONIC HITS r₂ AT Δt.</div>
    </>
  );
}

// ------------------------- 3 · Pontryagin bang-bang -------------------------

function PontryaginCard() {
  const t = useTicker(4);
  const x1 = 9 * Math.cos(t * 0.25) + 1;
  const x2 = 4.5 * Math.sin(t * 0.16);
  const solution = simulateBangBang(x1, x2, 0.004);
  const curve = useMemo(() => switchingCurveSamples(10, 81), []);
  const [edge, setEdge] = useState<{ source: string; text: string } | null>(null);

  const ping = async () => {
    const remote = await optimalControlViaGo(x1, x2);
    setEdge(
      remote
        ? { source: 'GO EDGE', text: `t* ${remote.finalTime.toFixed(2)} · ${remote.switches} SW` }
        : { source: 'TS FALLBACK', text: `t* ${solution.finalTime.toFixed(2)} · ${solution.switches} SW` },
    );
  };

  return (
    <>
      <SvgXYPlot
        height={180}
        xLabel="x₁"
        yLabel="x₂"
        marker={{ point: [x1, x2], color: CYAN, label: 'STATE' }}
        series={[
          { points: curve.map((p) => [p.x1, p.x2] as [number, number]), color: AMBER, label: 'SWITCHING σ=0', width: 1.2 },
          { points: solution.points.map((p) => [p.x1, p.x2] as [number, number]), color: GREEN, label: 'TRAJECTORY', width: 1.4 },
        ]}
      />
      <Vars
        items={[
          ['STATE (x₁, x₂)', `${x1.toFixed(2)}, ${x2.toFixed(2)}`],
          ['SWITCHES', String(solution.switches)],
          ['T*', solution.finalTime.toFixed(2)],
          ['ERROR', solution.finalError.toExponential(1)],
          ['σ', (x1 + 0.5 * x2 * Math.abs(x2)).toFixed(2)],
          ['CONTROL', solution.controls.map((u) => (u > 0 ? '+1' : '−1')).join(' → ')],
        ]}
      />
      <div className="console-actions">
        <button className="ghost-btn" onClick={ping}>QUERY GO BANG-BANG</button>
        {edge && (
          <span className={`edge-source ${edge.source === 'GO EDGE' ? 'is-go' : 'is-fallback'}`}>
            [{edge.source}] {edge.text}
          </span>
        )}
      </div>
    </>
  );
}

// ------------------------- 4 · EKF -------------------------

const TRUTH_ELEMENTS = { a: R_EARTH + 400, e: 0.001, i: 0.9, raan: 0.6, argp: 0.3, M: 0.2, epoch: 0 };
const EKF_STATIONS: Vec3[] = [
  [R_EARTH, 0, 0],
  [0, R_EARTH, 0],
  [-R_EARTH, 0, 0],
];

interface EkfRuntime {
  ekf: OrbitEkf;
  truthTime: number;
  trace: number[];
  measurements: { ground: Vec3; rangeKm: number; rangeRateKmS: number; dt: number }[];
  rand: () => number;
}

function CovarianceInset({ p11, p12, p22 }: { p11: number; p12: number; p22: number }) {
  const [ref, size] = useElementSize<HTMLDivElement>();
  const width = size.width || 300;
  const height = 110;
  const trace = p11 + p22;
  const det = p11 * p22 - p12 * p12;
  const disc = Math.sqrt(Math.max(0, (trace * trace) / 4 - det));
  const l1 = Math.max(trace / 2 + disc, 1e-9);
  const l2 = Math.max(trace / 2 - disc, 1e-9);
  const angleDeg = (0.5 * Math.atan2(2 * p12, p11 - p22) * 180) / Math.PI;
  const maxR = Math.max(3 * Math.sqrt(l1), 1e-6);
  const scale = (Math.min(width, height) / 2 - 12) / maxR;
  const cx = width / 2;
  const cy = height / 2;
  return (
    <div ref={ref} className="viz viz-ellipse" style={{ height }}>
      {size.width > 20 && (
        <svg width={width} height={height} className="viz-svg" role="img" aria-label="3 sigma covariance ellipse">
          <line x1={12} x2={width - 12} y1={cy} y2={cy} className="viz-grid" shapeRendering="crispEdges" />
          <line x1={cx} x2={cx} y1={8} y2={height - 8} className="viz-grid" shapeRendering="crispEdges" />
          <ellipse
            cx={cx}
            cy={cy}
            rx={3 * Math.sqrt(l1) * scale}
            ry={3 * Math.sqrt(l2) * scale}
            transform={`rotate(${-angleDeg} ${cx} ${cy})`}
            fill="rgba(245,180,83,0.06)"
            stroke={AMBER}
            strokeWidth={1.2}
          />
          <line
            x1={cx}
            y1={cy}
            x2={cx + 3 * Math.sqrt(l1) * scale * Math.cos((-angleDeg * Math.PI) / 180)}
            y2={cy + 3 * Math.sqrt(l1) * scale * Math.sin((-angleDeg * Math.PI) / 180)}
            stroke={AMBER}
            strokeOpacity={0.5}
            strokeDasharray="2 3"
          />
          <text x={12} y={11} className="viz-label">3σ POSITION ELLIPSE · MAJOR {Math.sqrt(l1).toFixed(2)} km</text>
          <text x={12} y={height - 6} className="viz-label">ROTATION {angleDeg.toFixed(1)}° · MINOR {Math.sqrt(l2).toFixed(2)} km</text>
        </svg>
      )}
    </div>
  );
}

function EkfCard() {
  const t = useTicker(6);
  const runtime = useRef<EkfRuntime | null>(null);
  if (!runtime.current) {
    const truth0 = stateFromElements(elementsAtTime(TRUTH_ELEMENTS, 0));
    const guess = [
      truth0.r[0] + 25,
      truth0.r[1] - 18,
      truth0.r[2] + 12,
      truth0.v[0] + 0.01,
      truth0.v[1] - 0.008,
      truth0.v[2] + 0.006,
    ];
    runtime.current = {
      ekf: new OrbitEkf(guess),
      truthTime: 0,
      trace: [75],
      measurements: [],
      rand: mulberry32(2026),
    };
  }
  const [display, setDisplay] = useState({ trace: 75, sigma: Math.sqrt(75), updates: 0, p11: 75, p12: 0, p22: 75 });
  const [edge, setEdge] = useState<{ source: string; sigma: number } | null>(null);

  useEffect(() => {
    const runtimeRef = runtime.current;
    if (!runtimeRef) return;
    for (let k = 0; k < 2; k++) {
      runtimeRef.ekf.predict(60);
      runtimeRef.truthTime += 60;
      const truth = stateFromElements(elementsAtTime(TRUTH_ELEMENTS, runtimeRef.truthTime));
      const ground = EKF_STATIONS[Math.floor(runtimeRef.truthTime / 60) % EKF_STATIONS.length];
      const rel = sub(truth.r, ground);
      const rho = norm(rel);
      const rhoDot = dot(rel, truth.v) / rho;
      const [g1, g2] = gaussianPair(runtimeRef.rand);
      const rangeKm = rho + g1 * 0.8;
      const rangeRateKmS = rhoDot + g2 * 0.001;
      runtimeRef.ekf.update(ground, rangeKm, rangeRateKmS);
      runtimeRef.measurements.push({ ground, rangeKm, rangeRateKmS, dt: 60 });
      if (runtimeRef.measurements.length > 60) runtimeRef.measurements.shift();
      runtimeRef.trace.push(runtimeRef.ekf.covarianceTrace());
      if (runtimeRef.trace.length > 160) runtimeRef.trace.shift();
    }
    uncertainty.sigmaKm = runtimeRef.ekf.positionSigma();
    uncertainty.updates = runtimeRef.trace.length;
    const P = runtimeRef.ekf.P;
    setDisplay({
      trace: runtimeRef.ekf.covarianceTrace(),
      sigma: runtimeRef.ekf.positionSigma(),
      updates: runtimeRef.trace.length,
      p11: P[0][0],
      p12: P[0][1],
      p22: P[1][1],
    });
  }, [t]);

  const ping = async () => {
    const runtimeRef = runtime.current;
    if (!runtimeRef) return;
    const remote = await kalmanViaPython({
      state: runtimeRef.ekf.x,
      measurements: runtimeRef.measurements,
    });
    setEdge(
      remote
        ? { source: 'PY EDGE', sigma: remote.positionSigmaKm }
        : { source: 'TS FALLBACK', sigma: runtimeRef.ekf.positionSigma() },
    );
  };

  return (
    <>
      <SvgPlot
        height={96}
        logScale
        cursor={display.updates - 1}
        yLabel="TRACE(P) log"
        xLabel="FIX INDEX"
        series={[{ data: runtime.current.trace, color: GREEN, label: 'TRACE(P)', width: 1.4 }]}
      />
      <CovarianceInset p11={display.p11} p12={display.p12} p22={display.p22} />
      <Vars
        items={[
          ['POSITION σ', `${display.sigma.toFixed(2)} km`],
          ['TRACE(P)', display.trace.toFixed(1)],
          ['UPDATES', String(display.updates)],
          ['STATIONS', '3'],
        ]}
      />
      <div className="console-actions">
        <button className="ghost-btn" onClick={ping}>QUERY PY EKF</button>
        {edge && (
          <span className={`edge-source ${edge.source === 'PY EDGE' ? 'is-go' : 'is-fallback'}`}>
            [{edge.source}] σ {edge.sigma.toFixed(2)} km
          </span>
        )}
      </div>
      <div className="math-footnote">
        3D COVARIANCE BUBBLE AROUND THE SELECTED SPACECRAFT IS MAGNIFIED 20× AND SHRINKS AS FIXES ARRIVE.
      </div>
    </>
  );
}

// ------------------------- 5 · Lyapunov attitude -------------------------

const LYAPUNOV_SAMPLES = simulateLyapunov(
  { q: [Math.cos(0.3), Math.sin(0.3) * 0.6, Math.sin(0.3) * 0.8, 0], omega: [0.012, -0.008, 0.01] },
  [1000, 900, 700],
  0.0011,
  4000,
  1,
  1.2,
  3.5,
);

function LyapunovCard() {
  const t = useTicker(6);
  const idx = Math.min(LYAPUNOV_SAMPLES.length - 1, Math.floor(t * 180) + 4);
  const current = LYAPUNOV_SAMPLES[idx];
  const previous = LYAPUNOV_SAMPLES[Math.max(0, idx - 12)];
  const sampled = useMemo(() => LYAPUNOV_SAMPLES.filter((_, k) => k % 8 === 0), []);
  return (
    <>
      <SvgPlot
        height={110}
        logScale
        cursor={Math.floor(idx / 8)}
        yLabel="V(q, ω) log"
        xLabel="INTEGRATION STEP"
        series={[{ data: sampled.map((s) => s.V), color: AMBER, label: 'LYAPUNOV V', width: 1.4 }]}
      />
      <Vars
        items={[
          ['V', current.V.toExponential(2)],
          ['V̇ (12 s)', ((current.V - previous.V) / 12).toExponential(2)],
          ['ATT ERROR', `${((current.qError * 180) / Math.PI).toFixed(2)}°`],
          ['|ω|', current.omegaNorm.toExponential(2)],
          ['V₀', LYAPUNOV_SAMPLES[0].V.toExponential(2)],
          ['REDUCTION', `${(LYAPUNOV_SAMPLES[0].V / Math.max(current.V, 1e-18)).toExponential(1)}×`],
        ]}
      />
      <div className="math-footnote">τ = −kq qv − kw ω WITH GRAVITY-GRADIENT TORQUE · V &gt; 0 AND V̇ ≤ 0 GUARANTEES ASYMPTOTIC CONVERGENCE.</div>
    </>
  );
}

// ------------------------- 6 · Doppler + eclipse -------------------------

const ORBIT_RADIUS = R_EARTH + 400;
const ORBIT_N = Math.sqrt(MU_EARTH / ORBIT_RADIUS ** 3);
const STATION: Vec3 = [R_EARTH, 0, 0];
const EMIT_HZ = 2200e6;

function satStateAt(phase: number): { pos: Vec3; vel: Vec3 } {
  const pos: Vec3 = [ORBIT_RADIUS * Math.cos(phase), ORBIT_RADIUS * Math.sin(phase), 700 * Math.sin(phase * 2)];
  const vel: Vec3 = [
    -ORBIT_RADIUS * Math.sin(phase) * ORBIT_N,
    ORBIT_RADIUS * Math.cos(phase) * ORBIT_N,
    1400 * Math.cos(phase * 2) * ORBIT_N,
  ];
  return { pos, vel };
}

function DopplerCard() {
  const t = useTicker(6);
  const phase = (t * 0.5) % (Math.PI * 2);
  const { pos, vel } = satStateAt(phase);
  const vr = radialVelocityKmS(STATION, pos, vel);
  const observed = relativisticDoppler(EMIT_HZ, vr);
  const shift = observed - EMIT_HZ;
  const eclipse = eclipseFactor(pos, sunDirectionAt(t * 90));
  const power = useMemo(() => {
    let p = initialPower();
    for (let k = 0; k < 80; k++) {
      const ph = (k / 80) * phase;
      const state = satStateAt(ph);
      p = stepPower(p, 80, eclipseFactor(state.pos, sunDirectionAt(ph * 1800)));
    }
    return p;
  }, [Math.round(phase * 10)]); // eslint-disable-line react-hooks/exhaustive-deps

  const dopplerCurve = useMemo(() => {
    const values: number[] = [];
    for (let k = 0; k < 140; k++) {
      const ph = (k / 140) * Math.PI * 2;
      const state = satStateAt(ph);
      values.push(relativisticDoppler(EMIT_HZ, radialVelocityKmS(STATION, state.pos, state.vel)) - EMIT_HZ);
    }
    return values;
  }, []);

  const beep = () => {
    const AudioCtor = window.AudioContext ?? (window as unknown as { webkitAudioContext: typeof AudioContext }).webkitAudioContext;
    if (!AudioCtor) return;
    const context = new AudioCtor();
    const oscillator = context.createOscillator();
    const gain = context.createGain();
    oscillator.type = 'sine';
    oscillator.frequency.value = dopplerTone(EMIT_HZ, observed);
    gain.gain.setValueAtTime(0.0001, context.currentTime);
    gain.gain.exponentialRampToValueAtTime(0.08, context.currentTime + 0.03);
    gain.gain.exponentialRampToValueAtTime(0.0001, context.currentTime + 0.3);
    oscillator.connect(gain).connect(context.destination);
    oscillator.start();
    oscillator.stop(context.currentTime + 0.32);
    oscillator.onended = () => void context.close();
  };

  return (
    <>
      <SvgPlot
        height={110}
        cursor={Math.round((phase / (Math.PI * 2)) * 139)}
        yLabel="DOPPLER SHIFT Hz"
        xLabel="ORBIT PHASE"
        series={[{ data: dopplerCurve, color: AMBER, label: 'S-BAND SHIFT', width: 1.2 }]}
      />
      <Vars
        items={[
          ['RADIAL v', `${vr.toFixed(3)} km/s`],
          ['SHIFT', `${(shift / 1000).toFixed(1)} kHz`],
          ['TONE', `${dopplerTone(EMIT_HZ, observed).toFixed(0)} Hz`],
          ['ECLIPSE', `${((1 - eclipse.factor) * 100).toFixed(0)}%`],
          ['BATTERY', `${(power.soc * 100).toFixed(1)}%`],
          ['BUS TEMP', `${power.tempC.toFixed(1)} °C`],
        ]}
      />
      <div className="console-actions">
        <button className="ghost-btn" onClick={beep}>BEEP DOPPLER</button>
        <span className="edge-source">f′ = f √((1−β)/(1+β))</span>
      </div>
    </>
  );
}

// ------------------------- Lab wrapper -------------------------

export function MathLab() {
  return (
    <section className="panel math-lab-panel">
      <div className="panel-head">
        <span className="panel-title">Math & GNC Lab</span>
        <span className="panel-meta">6 LIVE MODELS · SVG</span>
      </div>
      <div className="panel-body math-lab">
        <MathCard
          index="01"
          title="Symplectic vs Euler Integration"
          formula={'E = ½‖v‖² − μ/‖r‖\nVerlet: r₁ = r₀ + v₀Δt + ½a₀Δt²\nv₁ = v₀ + ½(a₀ + a₁)Δt'}
          intuition="A symplectic step reuses the same energy surface every orbit, so the orbit never spirals; Euler keeps adding energy each step."
          method={[
            'Start on a 7000 km circular orbit with v = √(μ/r).',
            'Advance both propagators 40 half-second steps per sample for 220 samples.',
            'Verlet updates position with the current acceleration, then velocity with the average of old and new acceleration.',
            'Forward Euler adds ½a²Δt² of energy every step, so |ΔE/E₀| grows monotonically.',
            'Plot log |ΔE/E₀| against the orbit window; hover any sample to inspect both propagators.',
          ]}
          defaultOpen
        >
          <IntegratorCard />
        </MathCard>
        <MathCard
          index="02"
          title="Lambert's Problem & Stumpff Functions"
          formula={'C(z) = (1 − cos√z)/z\nS(z) = (√z − sin√z)/(√z)³\ny(z) = r₁ + r₂ + A(zS − 1)/√C'}
          intuition="Given two positions and a time of flight, exactly one conic connects them: bisect the universal variable z until the transfer time matches."
          method={[
            'A = sin Δθ √(r₁r₂ / (1 − cos Δθ)) from the transfer angle between r₁ and r₂.',
            'For a trial z, evaluate the Stumpff functions C(z) and S(z) and y(z) = r₁ + r₂ + A(zS − 1)/√C.',
            'The universal variable is χ = √(y/C) and the predicted time is Δt = (χ³S + A√y)/√μ.',
            'Bisect z until the predicted time equals the requested 2400 s; iterations counts the bisections.',
            'Recover v₁ = (r₂ − f r₁)/g with f = 1 − y/r₁ and g = A√(y/μ), then propagate the arc from that state.',
          ]}
        >
          <LambertCard />
        </MathCard>
        <MathCard
          index="03"
          title="Pontryagin Bang-Bang Control"
          formula={'ẋ₁ = x₂, ẋ₂ = u, |u| ≤ 1\nσ = x₁ + ½x₂|x₂|\nu* = −sign(σ)'}
          intuition="Minimum-time control always rides the switching parabola at full thrust, flipping sign exactly once it crosses."
          method={[
            'Double integrator ẋ₁ = x₂, ẋ₂ = u with |u| ≤ 1, minimizing time to the origin.',
            "The Hamiltonian H = p₁x₂ + p₂u + 1 is linear in u, so the optimum saturates: u* = −sign(p₂).",
            'Co-states integrate to p₂ constant and p₁ constant, producing the switching function σ = x₁ + ½x₂|x₂|.',
            'The trajectory follows u = −sign(σ) and flips sign whenever σ crosses zero.',
            'RK4 integrates the flow at dt = 4 ms; the readout counts control sign changes and the final miss distance.',
          ]}
        >
          <PontryaginCard />
        </MathCard>
        <MathCard
          index="04"
          title="Extended Kalman Orbit Determination"
          formula={'x̂ₖ|ₖ = x̂ₖ|ₖ₋₁ + K(y − h(x̂))\nK = Pₖ|ₖ₋₁Hᵀ(HPHᵀ + R)⁻¹\nPₖ|ₖ = (I − KH)P(I − KH)ᵀ + KRKᵀ'}
          intuition="Each range/Doppler fix narrows the uncertainty ellipsoid around the true state; the trace of P is the shrinking area."
          method={[
            'Predict the state and covariance over 60 s with the two-body transition matrix and process noise Q.',
            'Measure range ρ and range-rate ρ̇ from three ground stations, corrupted by Gaussian noise (0.8 km, 1 m/s).',
            'Linearize the measurement model h(x) around the estimate to build H.',
            'Update with the Joseph form: K = P Hᵀ(HPHᵀ + R)⁻¹, P = (I − KH)P(I − KH)ᵀ + KRKᵀ.',
            'Draw the 3σ position ellipse from the eigenvalues and eigenvectors of the position block of P; trace(P) shrinks as fixes arrive.',
          ]}
        >
          <EkfCard />
        </MathCard>
        <MathCard
          index="05"
          title="Lyapunov Attitude Stabilization"
          formula={'Iω̇ + ω × Iω = τgg + τctrl\nτctrl = −kq qv − kw ω\nV = ½ωᵀIω + kq[(1−q₀)² + qvᵀqv]'}
          intuition="If V is positive and always decreasing, the attitude error must converge to zero: that is Lyapunov stability in one picture."
          method={[
            'Rigid-body attitude with quaternion kinematics and inertia I = diag(1000, 900, 700).',
            'Candidate V = ½ωᵀIω + kq[(1−q₀)² + qvᵀqv] is positive definite.',
            'Control τ = −kq qv − kw ω makes V̇ = −kw‖ω‖² ≤ 0 along the closed loop.',
            'Gravity-gradient torque is added as an external disturbance; LaSalle invariance guarantees convergence to the largest invariant set where V̇ = 0.',
            'Integrate 4000 steps, plot log V, and report the reduction factor V₀ / V.',
          ]}
        >
          <LyapunovCard />
        </MathCard>
        <MathCard
          index="06"
          title="Relativistic Doppler & Earth Umbra"
          formula={"f′ = f √((1−β)/(1+β)),  β = v_r/c\numbra: ρ⊥ < R⊕ − d(R☉−R⊕)/D☉"}
          intuition="Approaching satellites blue-shift the beacon; passing behind Earth cuts the solar array and drains the battery."
          method={[
            'Propagate a 400 km orbit and compute radial velocity v_r = (r_rel · v)/‖r_rel‖ toward a fixed ground station.',
            'Relativistic Doppler: f′ = f √((1−β)/(1+β)) with β = v_r/c.',
            'Plot the shift f′ − f across one orbit; the cursor tracks the live orbital phase.',
            'Eclipse: project onto the Earth–Sun line and test the perpendicular distance against R⊕ − d(R☉−R⊕)/D☉.',
            'Battery state integrates solar input minus bus load through shadow, with array temperature following illumination.',
          ]}
        >
          <DopplerCard />
        </MathCard>
      </div>
    </section>
  );
}
