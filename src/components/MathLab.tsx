import { useEffect, useMemo, useRef, useState, type ReactNode } from 'react';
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
import { useCanvas, useTicker } from '../ui/useLiveCanvas';
import { drawArrow, drawDot, drawText, plotSeries } from '../ui/canvas';
import { uncertainty } from '../state/uncertainty';
import { kalmanViaPython, optimalControlViaGo } from '../api/remote';

function MathCard({
  index,
  title,
  formula,
  intuition,
  children,
  defaultOpen,
}: {
  index: string;
  title: string;
  formula: string;
  intuition: string;
  children: ReactNode;
  defaultOpen?: boolean;
}) {
  const [open, setOpen] = useState(Boolean(defaultOpen));
  return (
    <div className="math-card">
      <button className="math-card-head" onClick={() => setOpen((o) => !o)}>
        <span className="math-title">
          <span className="math-index">{index}</span>
          {title}
        </span>
        <span className="math-toggle">{open ? '− COLLAPSE' : '+ EXPAND'}</span>
      </button>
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
  return (
    <div className="math-vars">
      {items.map(([label, value]) => (
        <div key={label} className="math-var">
          <span>{label}</span>
          <b>{value}</b>
        </div>
      ))}
    </div>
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
  const canvasRef = useCanvas(
    (ctx, w, h) => {
      plotSeries(
        ctx,
        w,
        h,
        [
          { data: data.eulerDrift.slice(0, cursor), color: '#c25b52', width: 1.2 },
          { data: data.verletDrift.slice(0, cursor), color: '#7da88a', width: 1.5 },
        ],
        { logScale: true },
      );
      drawText(ctx, '|ΔE / E₀|  log', 8, 11);
    },
    [cursor],
  );
  return (
    <>
      <canvas ref={canvasRef} className="math-canvas" />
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

  const canvasRef = useCanvas(
    (ctx, w, h) => {
      const scale = Math.min(w, h) / 30000;
      const cx = w / 2;
      const cy = h / 2;
      const px = (p: Vec3) => cx + p[0] * scale;
      const py = (p: Vec3) => cy - p[1] * scale;
      ctx.strokeStyle = 'rgba(111,168,160,0.5)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.arc(cx, cy, R_EARTH * scale, 0, Math.PI * 2);
      ctx.stroke();
      if (arc.length > 1) {
        ctx.strokeStyle = '#c98a5e';
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        arc.forEach((p, i) => (i === 0 ? ctx.moveTo(px(p), py(p)) : ctx.lineTo(px(p), py(p))));
        ctx.stroke();
      }
      drawDot(ctx, px(r1), py(r1), 3, '#d9a05b');
      drawDot(ctx, px(r2), py(r2), 3, '#7da88a');
      if (solution) {
        const vTip: Vec3 = [r1[0] + solution.v1[0] * 240, r1[1] + solution.v1[1] * 240, 0];
        drawArrow(ctx, px(r1), py(r1), px(vTip), py(vTip), '#d9a05b');
      }
      drawText(ctx, 'EARTH', cx - 12, cy + 4, 'rgba(111,168,160,0.8)', 7);
    },
    [arc.length, theta],
  );
  return (
    <>
      <canvas ref={canvasRef} className="math-canvas" />
      <Vars
        items={[
          ['|v1|', solution ? `${norm(solution.v1).toFixed(3)} km/s` : 'NO SOLN'],
          ['|v2|', solution ? `${norm(solution.v2).toFixed(3)} km/s` : '--'],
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

  const canvasRef = useCanvas(
    (ctx, w, h) => {
      const scale = Math.min(w, h) / 26;
      const cx = w / 2;
      const cy = h / 2;
      const px = (x: number) => cx + x * scale;
      const py = (y: number) => cy - y * scale;
      ctx.strokeStyle = 'rgba(150,140,125,0.18)';
      ctx.beginPath();
      ctx.moveTo(0, cy);
      ctx.lineTo(w, cy);
      ctx.moveTo(cx, 0);
      ctx.lineTo(cx, h);
      ctx.stroke();
      ctx.strokeStyle = '#c98a5e';
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      curve.forEach((p, i) => (i === 0 ? ctx.moveTo(px(p.x1), py(p.x2)) : ctx.lineTo(px(p.x1), py(p.x2))));
      ctx.stroke();
      ctx.strokeStyle = '#7da88a';
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      solution.points.forEach((p, i) =>
        i === 0 ? ctx.moveTo(px(p.x1), py(p.x2)) : ctx.lineTo(px(p.x1), py(p.x2)),
      );
      ctx.stroke();
      drawDot(ctx, px(x1), py(x2), 3, '#d9a05b');
      drawDot(ctx, cx, cy, 2.5, '#c25b52');
    },
    [t, solution.points.length],
  );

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
      <canvas ref={canvasRef} className="math-canvas" />
      <Vars
        items={[
          ['STATE (θ, θ̇)', `${x1.toFixed(2)}, ${x2.toFixed(2)}`],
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
  const [display, setDisplay] = useState({ trace: 75, sigma: Math.sqrt(75), updates: 0 });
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
    setDisplay({
      trace: runtimeRef.ekf.covarianceTrace(),
      sigma: runtimeRef.ekf.positionSigma(),
      updates: runtimeRef.trace.length,
    });
  }, [t]);

  const canvasRef = useCanvas(
    (ctx, w, h) => {
      const runtimeRef = runtime.current;
      if (!runtimeRef) return;
      plotSeries(ctx, w, h, [{ data: runtimeRef.trace, color: '#7da88a', width: 1.4 }], { logScale: true });
      const P = runtimeRef.ekf.P;
      const [p11, p12, p22] = [P[0][0], P[0][1], P[1][1]];
      const trace = p11 + p22;
      const det = p11 * p22 - p12 * p12;
      const disc = Math.sqrt(Math.max(0, (trace * trace) / 4 - det));
      const l1 = trace / 2 + disc;
      const l2 = Math.max(0, trace / 2 - disc);
      const angle = 0.5 * Math.atan2(2 * p12, p11 - p22);
      const cx = w * 0.78;
      const cy = h * 0.42;
      const scale = Math.min(w, h) / 90;
      ctx.save();
      ctx.translate(cx, cy);
      ctx.rotate(angle);
      ctx.strokeStyle = '#c98a5e';
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      ctx.ellipse(0, 0, Math.max(1, 3 * Math.sqrt(l1) * scale), Math.max(1, 3 * Math.sqrt(l2) * scale), 0, 0, Math.PI * 2);
      ctx.stroke();
      ctx.restore();
      drawText(ctx, 'TRACE(P) log', 8, 11);
    },
    [display.updates],
  );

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
      <canvas ref={canvasRef} className="math-canvas" />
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
  const canvasRef = useCanvas(
    (ctx, w, h) => {
      const visible = LYAPUNOV_SAMPLES.slice(0, idx + 1).filter((_, k) => k % 8 === 0);
      plotSeries(ctx, w, h, [{ data: visible.map((s) => s.V), color: '#c98a5e', width: 1.4 }], { logScale: true });
      drawText(ctx, 'V(q, ω) log', 8, 11);
    },
    [idx],
  );
  return (
    <>
      <canvas ref={canvasRef} className="math-canvas" />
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

  const canvasRef = useCanvas(
    (ctx, w, h) => {
      plotSeries(ctx, w, h, [{ data: dopplerCurve, color: '#c98a5e', width: 1.2 }], {
        min: Math.min(...dopplerCurve) - 2,
        max: Math.max(...dopplerCurve) + 2,
      });
      const cursorX = 7 + (phase / (Math.PI * 2)) * (w - 14);
      ctx.strokeStyle = 'rgba(220,210,195,0.4)';
      ctx.beginPath();
      ctx.moveTo(cursorX, 4);
      ctx.lineTo(cursorX, h - 4);
      ctx.stroke();
      drawText(ctx, 'DOPPLER SHIFT Hz (S-BAND)', 8, 11);
    },
    [Math.round(phase * 30)],
  );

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
      <canvas ref={canvasRef} className="math-canvas" />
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
        <span className="panel-meta">6 LIVE MODELS</span>
      </div>
      <div className="panel-body math-lab">
        <MathCard
          index="01"
          title="Symplectic vs Euler Integration"
          formula={'E = ½‖v‖² − μ/‖r‖\nVerlet: r₁ = r₀ + v₀Δt + ½a₀Δt²\nv₁ = v₀ + ½(a₀ + a₁)Δt'}
          intuition="A symplectic step reuses the same energy surface every orbit, so the orbit never spirals; Euler keeps adding energy each step."
          defaultOpen
        >
          <IntegratorCard />
        </MathCard>
        <MathCard
          index="02"
          title="Lambert's Problem & Stumpff Functions"
          formula={'C(z) = (1 − cos√z)/z\nS(z) = (√z − sin√z)/(√z)³\ny(z) = r₁ + r₂ + A(zS − 1)/√C'}
          intuition="Given two positions and a time of flight, exactly one conic connects them: bisect the universal variable z until the transfer time matches."
        >
          <LambertCard />
        </MathCard>
        <MathCard
          index="03"
          title="Pontryagin Bang-Bang Control"
          formula={'ẋ₁ = x₂, ẋ₂ = u, |u| ≤ 1\nσ = x₁ + ½x₂|x₂|\nu* = −sign(σ)'}
          intuition="Minimum-time control always rides the switching parabola at full thrust, flipping sign exactly once it crosses."
        >
          <PontryaginCard />
        </MathCard>
        <MathCard
          index="04"
          title="Extended Kalman Orbit Determination"
          formula={'x̂ₖ|ₖ = x̂ₖ|ₖ₋₁ + K(y − h(x̂))\nK = Pₖ|ₖ₋₁Hᵀ(HPHᵀ + R)⁻¹\nPₖ|ₖ = (I − KH)P(I − KH)ᵀ + KRKᵀ'}
          intuition="Each range/Doppler fix narrows the uncertainty ellipsoid around the true state; the trace of P is the shrinking area."
        >
          <EkfCard />
        </MathCard>
        <MathCard
          index="05"
          title="Lyapunov Attitude Stabilization"
          formula={'Iω̇ + ω × Iω = τgg + τctrl\nτctrl = −kq qv − kw ω\nV = ½ωᵀIω + kq[(1−q₀)² + qvᵀqv]'}
          intuition="If V is positive and always decreasing, the attitude error must converge to zero: that is Lyapunov stability in one picture."
        >
          <LyapunovCard />
        </MathCard>
        <MathCard
          index="06"
          title="Relativistic Doppler & Earth Umbra"
          formula={"f′ = f √((1−β)/(1+β)),  β = v_r/c\numbra: ρ⊥ < R⊕ − d(R☉−R⊕)/D☉"}
          intuition="Approaching satellites blue-shift the beacon; passing behind Earth cuts the solar array and drains the battery."
        >
          <DopplerCard />
        </MathCard>
      </div>
    </section>
  );
}
