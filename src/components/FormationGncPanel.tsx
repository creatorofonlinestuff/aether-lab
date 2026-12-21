import { useMemo, useState } from 'react';
import { Crosshair, Orbit, ShieldAlert } from 'lucide-react';
import { simulateFormationLqr, keepOutMargin } from '../sim/formationGnc';
import { MU_EARTH } from '../sim/constants';
import { Badge } from './ui/badge';
import { Card, CardContent, CardDescription, CardHeader, CardTitle } from './ui/card';
import { Progress } from './ui/progress';
import { SliderField } from './ui/slider-field';
import { Alert, AlertDescription, AlertTitle } from './ui/alert';

export function FormationGncPanel() {
  const [eccentricity, setEccentricity] = useState(0.3);
  const [rangeKm, setRangeKm] = useState(40);
  const [keepOutAxes, setKeepOutAxes] = useState(8);

  const result = useMemo(
    () =>
      simulateFormationLqr({
        reference: { mu: MU_EARTH, a: 10000, e: eccentricity },
        initialState: [rangeKm, rangeKm * 0.55, -rangeKm * 0.2, 0, 0, 0],
        orbits: 3,
        stepsPerOrbit: 48,
        keepOut: { center: [0, 0, 0], axes: [keepOutAxes, keepOutAxes, keepOutAxes] },
        qPosition: 1,
        qVelocity: 10,
        rControl: 1e-4,
      }),
    [eccentricity, rangeKm, keepOutAxes],
  );

  const plot = useMemo(() => {
    const samples = result.samples;
    const maxRange = Math.max(...samples.map((sample) => sample.rangeKm), 1e-6);
    const minRange = Math.min(...samples.map((sample) => sample.rangeKm));
    const path = samples
      .map((sample, index) => {
        const x = (index / Math.max(1, samples.length - 1)) * 100;
        const y = 30 - (sample.rangeKm / maxRange) * 27;
        return `${index === 0 ? 'M' : 'L'}${x.toFixed(2)},${y.toFixed(2)}`;
      })
      .join(' ');
    const boundary = samples.map((sample, index) => {
      const x = (index / Math.max(1, samples.length - 1)) * 100;
      return { x, margin: sample.keepOutMargin };
    });
    return { path, maxRange, minRange, boundary };
  }, [result]);

  const marginTone = result.minKeepOutMargin < -0.05 ? 'danger' : result.minKeepOutMargin < 0.6 ? 'amber' : 'ok';

  return (
    <div className="gnc-grid">
      <Card className="gnc-span-2">
        <CardHeader>
          <CardTitle>
            <Orbit size={10} /> Tschauner-Hempel formation keeping · DARE LQR
          </CardTitle>
          <CardDescription>
            Eccentric LVLH relative motion linearized about a Keplerian reference, discretized exactly per true-anomaly step, and stabilized by the
            discrete algebraic Riccati gain.
          </CardDescription>
        </CardHeader>
        <CardContent>
          <div className="hint-flex">
            <Badge variant={result.converged ? 'ok' : 'danger'}>{result.converged ? 'CONVERGED' : 'DIVERGED'}</Badge>
            <Badge variant="outline">e {eccentricity.toFixed(2)}</Badge>
            <Badge variant="cyan">{result.samples.length} STEPS</Badge>
            <Badge variant={marginTone === 'ok' ? 'ok' : marginTone === 'amber' ? 'amber' : 'danger'}>
              KEEP-OUT {result.minKeepOutMargin.toFixed(2)}
            </Badge>
          </div>
          <div className="gnc-stat-row">
            <div className="gnc-stat">
              <b>{result.initialRangeKm.toFixed(1)} km</b>
              <span>INITIAL RANGE</span>
            </div>
            <div className="gnc-stat is-ok">
              <b>{result.finalRangeKm.toFixed(1)} km</b>
              <span>FINAL RANGE</span>
            </div>
            <div className="gnc-stat is-amber">
              <b>{result.controlEffortMs.toFixed(2)} m/s</b>
              <span>CONTROL EFFORT</span>
            </div>
            <div className="gnc-stat">
              <b>{result.dareResidual.toExponential(1)}</b>
              <span>DARE RESIDUAL</span>
            </div>
            <div className="gnc-stat is-ok">
              <b>{plot.minRange.toFixed(1)} km</b>
              <span>MIN RANGE</span>
            </div>
            <div className="gnc-stat">
              <b>{keepOutAxes} km</b>
              <span>KEEP-OUT AXIS</span>
            </div>
          </div>
          <svg className="gnc-spark" viewBox="0 0 100 30" preserveAspectRatio="none" role="img" aria-label="Relative range over the formation simulation">
            <path d={plot.path} fill="none" stroke="#62d9ef" strokeWidth={1} vectorEffect="non-scaling-stroke" />
          </svg>
          <div className="gnc-control">
            <div className="gnc-control-head">
              <span>RANGE CLOSURE</span>
              <b>{((1 - result.finalRangeKm / Math.max(result.initialRangeKm, 1e-6)) * 100).toFixed(1)}%</b>
            </div>
            <Progress value={(1 - result.finalRangeKm / Math.max(result.initialRangeKm, 1e-6)) * 100} tone={result.converged ? 'ok' : 'danger'} />
          </div>
        </CardContent>
      </Card>

      <Card>
        <CardHeader>
          <CardTitle>
            <Crosshair size={10} /> Formation geometry
          </CardTitle>
          <CardDescription>Reference eccentricity, chase range and protected volume.</CardDescription>
        </CardHeader>
        <CardContent>
          <SliderField label="REFERENCE ECCENTRICITY" value={eccentricity} min={0} max={0.6} step={0.02} unit="" onChange={setEccentricity} />
          <SliderField label="INITIAL RANGE" value={rangeKm} min={15} max={90} step={1} unit="km" onChange={setRangeKm} />
          <SliderField label="KEEP-OUT AXIS" value={keepOutAxes} min={3} max={20} step={1} unit="km" onChange={setKeepOutAxes} />
        </CardContent>
      </Card>

      <Card>
        <CardHeader>
          <CardTitle>
            <ShieldAlert size={10} /> Keep-out ellipsoid guard
          </CardTitle>
          <CardDescription>Quadratic margin q = (d/a)² - 1: negative inside the protected volume.</CardDescription>
        </CardHeader>
        <CardContent>
          <div className="gnc-stat-row">
            <div className="gnc-stat is-ok">
              <b>{keepOutMargin([keepOutAxes * 1.5, 0, 0], { center: [0, 0, 0], axes: [keepOutAxes, keepOutAxes, keepOutAxes] }).toFixed(2)}</b>
              <span>OUTSIDE MARGIN</span>
            </div>
            <div className="gnc-stat is-danger">
              <b>{keepOutMargin([keepOutAxes * 0.4, 0, 0], { center: [0, 0, 0], axes: [keepOutAxes, keepOutAxes, keepOutAxes] }).toFixed(2)}</b>
              <span>INSIDE MARGIN</span>
            </div>
            <div className="gnc-stat is-amber">
              <b>{result.minKeepOutMargin.toFixed(2)}</b>
              <span>FLIGHT MINIMUM</span>
            </div>
          </div>
          {result.minKeepOutMargin < -0.05 ? (
            <Alert variant="critical">
              <AlertTitle>Keep-out penetrated</AlertTitle>
              <AlertDescription>The approach guidance is not deflecting enough; widen the ellipsoid or increase the control authority.</AlertDescription>
            </Alert>
          ) : (
            <Alert variant="success">
              <AlertTitle>Corridor clear</AlertTitle>
              <AlertDescription>The chaser stays outside the protected volume while the range closes.</AlertDescription>
            </Alert>
          )}
        </CardContent>
      </Card>
    </div>
  );
}
