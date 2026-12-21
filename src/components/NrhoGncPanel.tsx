import { useMemo, useState } from 'react';
import { Compass, Crosshair, Fuel, GitBranch, Loader2, Rocket } from 'lucide-react';
import {
  correctHaloStm,
  multipleShootingStationKeeping,
  propagateCr3bpStm,
  type HaloStmSolution,
  type MultipleShootPlan,
} from '../sim/cr3bp';
import { optimizeImpulses, type ImpulseSolution } from '../sim/primerVector';
import { planStationKeeping, type CislunarPreset, type Cr3bpSystem, type HaloOrbit } from '../sim/cislunar';
import { Badge } from './ui/badge';
import { Card, CardContent, CardDescription, CardHeader, CardTitle } from './ui/card';
import { Progress } from './ui/progress';
import { SliderField } from './ui/slider-field';
import { Tooltip, TooltipContent, TooltipProvider, TooltipTrigger } from './ui/tooltip';
import { Alert, AlertDescription, AlertTitle } from './ui/alert';

const G0 = 9.80665;

interface NrhoGncPanelProps {
  system: Cr3bpSystem;
  preset: CislunarPreset;
  orbit: HaloOrbit | null;
}

function StabilityBadge({ value }: { value: number }) {
  const hyperbolic = Math.abs(value) > 1;
  return (
    <Badge variant={hyperbolic ? 'danger' : 'ok'}>
      {hyperbolic ? 'UNSTABLE' : 'ELLIPTIC'} · ν {value.toFixed(3)}
    </Badge>
  );
}

function Metric({ label, value, tone = 'cyan' }: { label: string; value: string; tone?: 'cyan' | 'amber' | 'danger' | 'ok' }) {
  return (
    <div className={`gnc-stat ${tone === 'cyan' ? '' : `is-${tone}`}`}>
      <b>{value}</b>
      <span>{label}</span>
    </div>
  );
}

export function NrhoGncPanel({ system, preset, orbit }: NrhoGncPanelProps) {
  const stm: HaloStmSolution | null = useMemo(
    () => correctHaloStm(system.mu, preset.z0, preset.seed),
    [system.mu, preset.z0, preset.seed],
  );
  const plan: MultipleShootPlan | null = useMemo(
    () =>
      stm
        ? multipleShootingStationKeeping(stm.initialState, system.mu, stm.periodTU, {
            distanceKm: system.distanceKm,
            timeUnitS: system.timeUnitS,
            nodes: 4,
            errorKm: [2, -0.8, 0.6],
            maxDvMs: 5,
          })
        : null,
    [stm, system],
  );
  const legacy = useMemo(
    () => (orbit ? planStationKeeping(orbit, system, { orbits: 8, driftKm: 2, maxDvMs: 5 }) : null),
    [orbit, system],
  );

  const [propellantKg, setPropellantKg] = useState(180);
  const [dryMassKg, setDryMassKg] = useState(2400);
  const [solving, setSolving] = useState(false);
  const [primer, setPrimer] = useState<ImpulseSolution | null>(null);
  const [primerError, setPrimerError] = useState<string | null>(null);

  const ispS = 320;
  const capacityMs = ispS * G0 * Math.log((dryMassKg + propellantKg) / dryMassKg);
  const annualNeedMs = legacy?.annualDvMs ?? 0;
  const usedMs = plan?.totalDvMs ?? 0;
  const reserveMs = capacityMs - usedMs;

  const solvePrimer = () => {
    if (!stm) return;
    setSolving(true);
    setPrimerError(null);
    try {
      const target = propagateCr3bpStm(stm.initialState, system.mu, 0, stm.periodTU * 0.5, {
        tolerance: 1e-11,
        maxStep: stm.periodTU / 24,
      });
      const drifted = target.state.slice();
      drifted[0] += 1.5e-5;
      drifted[4] -= 8e-7;
      const solution = optimizeImpulses(stm.initialState, drifted, system.mu, stm.periodTU * 0.5, 2, {
        timeIterations: 1,
        goldenTolerance: 0.08,
        tolerance: 1e-6,
      });
      setPrimer(solution);
      if (!solution) setPrimerError('L1 solver could not find a feasible two-impulse plan for this geometry.');
    } finally {
      setSolving(false);
    }
  };

  return (
    <TooltipProvider delayDuration={120}>
      <div className="gnc-grid">
        <Card className="gnc-span-2">
          <CardHeader>
            <CardTitle>
              <GitBranch size={10} /> Manifold stability · variational STM
            </CardTitle>
            <CardDescription>
              DOP853 flow Jacobian, reciprocal Floquet pairing and Jacobi-constant drift over one NRHO revolution.
            </CardDescription>
          </CardHeader>
          <CardContent>
            {stm ? (
              <>
                <div className="hint-flex">
                  <StabilityBadge value={stm.analysis.nu1} />
                  <Badge variant={Math.abs(stm.analysis.nu2) < 1 ? 'ok' : 'amber'}>
                    {Math.abs(stm.analysis.nu2) < 1 ? 'OSCILLATORY' : 'MARGINAL'} · ν {stm.analysis.nu2.toFixed(3)}
                  </Badge>
                  <Badge variant="outline">{stm.iterations} NEWTON STEPS</Badge>
                  <Badge variant="cyan">{stm.residual.toExponential(1)} RESIDUAL</Badge>
                </div>
                <div className="gnc-stat-row">
                  <Metric label="ν1 HYPERBOLIC" value={stm.analysis.nu1.toFixed(4)} tone={Math.abs(stm.analysis.nu1) > 1 ? 'danger' : 'ok'} />
                  <Metric label="ν2 OSCILLATORY" value={stm.analysis.nu2.toFixed(4)} />
                  <Metric label="λu UNSTABLE" value={stm.analysis.unstableLambda.toFixed(4)} tone="amber" />
                  <Metric label="J DRIFT" value={stm.jacobiDrift.toExponential(2)} tone={stm.jacobiDrift < 1e-11 ? 'ok' : 'amber'} />
                  <Metric label="PERIOD TU" value={stm.periodTU.toFixed(4)} />
                  <Metric label="PERIOD DAYS" value={((stm.periodTU * system.timeUnitS) / 86400).toFixed(2)} />
                </div>
              </>
            ) : (
              <Alert variant="warning">
                <AlertTitle>Corrector did not converge</AlertTitle>
                <AlertDescription>The STM shooter failed for this preset geometry.</AlertDescription>
              </Alert>
            )}
          </CardContent>
        </Card>

        <Card>
          <CardHeader>
            <CardTitle>
              <Fuel size={10} /> Δv propellant budget
            </CardTitle>
            <CardDescription>Tsiolkovsky capacity versus the measured station-keeping demand.</CardDescription>
          </CardHeader>
          <CardContent>
            <SliderField label="PROPELLANT" value={propellantKg} min={40} max={600} step={10} unit="kg" onChange={setPropellantKg} />
            <SliderField label="DRY MASS" value={dryMassKg} min={1500} max={4200} step={50} unit="kg" onChange={setDryMassKg} />
            <div className="gnc-control">
              <div className="gnc-control-head">
                <Tooltip>
                  <TooltipTrigger asChild>
                    <span>CAPACITY · ISP {ispS}s</span>
                  </TooltipTrigger>
                  <TooltipContent>Δv = Isp · g₀ · ln(m₀ / m_dry) with m₀ = dry + propellant.</TooltipContent>
                </Tooltip>
                <b>{capacityMs.toFixed(1)} m/s</b>
              </div>
              <Progress value={usedMs} max={Math.max(capacityMs, 1)} tone={usedMs > capacityMs ? 'danger' : 'cyan'} />
            </div>
            <div className="gnc-stat-row">
              <Metric label="CAPACITY M/S" value={capacityMs.toFixed(1)} tone="ok" />
              <Metric label="MSK PLAN M/S" value={usedMs.toFixed(2)} tone="amber" />
              <Metric label="RESERVE M/S" value={reserveMs.toFixed(1)} tone={reserveMs < 0 ? 'danger' : 'cyan'} />
              <Metric label="ANNUAL NEED" value={annualNeedMs.toFixed(1)} />
              <Metric label="ANNUAL RESERVE" value={(capacityMs - annualNeedMs).toFixed(1)} tone={capacityMs < annualNeedMs ? 'danger' : 'ok'} />
              <Metric label="PROPELLANT" value={`${propellantKg.toFixed(0)} kg`} />
            </div>
            {usedMs > capacityMs && (
              <Alert variant="critical">
                <AlertTitle>Propellant budget exceeded</AlertTitle>
                <AlertDescription>Add propellant or raise the per-revolution Δv clamp before arming the burn.</AlertDescription>
              </Alert>
            )}
          </CardContent>
        </Card>

        <Card>
          <CardHeader>
            <CardTitle>
              <Crosshair size={10} /> Multiple-shooting targeting
            </CardTitle>
            <CardDescription>Four nodes, STM velocity correction per segment, 5 m/s clamp.</CardDescription>
          </CardHeader>
          <CardContent>
            {plan ? (
              <>
                <div className="gnc-stat-row">
                  <Metric label="TOTAL Δv M/S" value={plan.totalDvMs.toFixed(3)} tone="amber" />
                  <Metric label="FINAL ERROR KM" value={plan.finalErrorKm.toFixed(3)} tone={plan.finalErrorKm < 1 ? 'ok' : 'danger'} />
                  <Metric label="PEAK ERROR KM" value={plan.maxErrorKm.toFixed(3)} />
                </div>
                <div className="gnc-log">
                  {plan.nodes.map((node) => (
                    <div key={node.index} className="gnc-log-row">
                      <b>N{node.index}</b>
                      <span>
                        Δv {node.dvMs.toFixed(3)} m/s · pre {node.preErrorKm.toFixed(2)} km · post {node.postErrorKm.toFixed(2)} km
                        {node.clamped ? ' · CLAMPED' : ''}
                      </span>
                    </div>
                  ))}
                </div>
              </>
            ) : (
              <Alert variant="warning">
                <AlertTitle>No targeting plan</AlertTitle>
                <AlertDescription>The STM solution is unavailable.</AlertDescription>
              </Alert>
            )}
          </CardContent>
        </Card>

        <Card className="gnc-span-2">
          <CardHeader>
            <CardTitle>
              <Rocket size={10} /> Primer-vector minimum-fuel solve
            </CardTitle>
            <CardDescription>
              Exact component-wise L1 over two impulses with burn-time coordinate descent; each active axis saturates |p| = 1.
            </CardDescription>
          </CardHeader>
          <CardContent>
            <div className="gnc-recovery-actions">
              <button className="primary-btn" onClick={solvePrimer} disabled={!stm || solving}>
                {solving ? <Loader2 size={11} className="spin" /> : <Compass size={11} />}
                {solving ? ' SOLVING…' : ' SOLVE 2-IMPULSE PLAN'}
              </button>
              {primer && <Badge variant="ok">{primer.totalDv.toExponential(2)} NORMALIZED Δv</Badge>}
              {primer && <Badge variant="outline">{primer.residual.toExponential(1)} RESIDUAL</Badge>}
            </div>
            {primer ? (
              <>
                <div className="gnc-stat-row">
                  {primer.dvs.map((dv, index) => (
                    <Metric
                      key={index}
                      label={`BURN ${index + 1} · ${primer.times[index].toFixed(4)} TU`}
                      value={`${Math.hypot(...dv).toFixed(4)} · |p| ${primer.primerAtBurns[index].toFixed(3)}`}
                      tone="amber"
                    />
                  ))}
                  <Metric label="DUAL NORM" value={Math.hypot(...primer.dual).toFixed(3)} />
                </div>
                <div className="hint-note">
                  p(t) = Φ(t,T)ᵀy · every active axis has |pₖ| = 1 and every inactive axis |pₖ| ≤ 1
                </div>
              </>
            ) : primerError ? (
              <Alert variant="warning">
                <AlertTitle>No feasible plan</AlertTitle>
                <AlertDescription>{primerError}</AlertDescription>
              </Alert>
            ) : (
              <div className="hint-note">RUN THE SOLVER TO PRICE A MIN-FUEL 2-IMPULSE NRHO PHASING PLAN</div>
            )}
          </CardContent>
        </Card>
      </div>
    </TooltipProvider>
  );
}
