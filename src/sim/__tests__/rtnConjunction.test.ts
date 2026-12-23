import { describe, expect, it } from 'vitest';
import fixture from '../../../shared/rtn-conjunction-vectors.json';
import {
  collisionProbability,
  covarianceEciKm2,
  makeSgp4Propagator,
  planCwAvoidance,
  projectBPlane,
  refineTca,
  relativeRtnState,
  type RtnPropagator,
} from '../rtnConjunction';
import { sub, type Vec3 } from '../vec';

interface Scenario {
  id: string;
  line1: string;
  line2Primary: string;
  line2Secondary: string;
  sampleTimeS: number;
  tcaWindowS: [number, number];
  primarySigmaRtnKm: [number, number, number];
  secondarySigmaRtnKm: [number, number, number];
  hardBodyKm: number;
  camLeadS: number;
  camTargetMissKm: number;
  camMeanMotionRadS: number;
  camStateRtn: { deltaR: number[]; deltaV: number[] };
  expected: {
    rtnAtSample: { deltaR: number[]; deltaV: number[] };
    tcaS: number;
    missKm: number;
    relativeVelocityKms: number[];
    bPlane: { xiKm: number; zetaKm: number; missKm: number; covariance: [number, number, number]; probability: number };
    cam: {
      deltaVKms: number[];
      deltaVMagnitudeKms: number;
      missBeforeKm: number;
      missAfterKm: number;
      probabilityBefore: number;
      probabilityAfter: number;
    };
  };
}

const scenarios = fixture.scenarios as unknown as Scenario[];
const tolerance = fixture.tolerances;

const asVec = (values: number[]): Vec3 => [values[0], values[1], values[2]];

describe('shared RTN conjunction fixture (TypeScript kernel)', () => {
  for (const scenario of scenarios) {
    it(`${scenario.id} matches the independent reference`, () => {
      const primary: RtnPropagator = makeSgp4Propagator(scenario.line1, scenario.line2Primary);
      const secondary: RtnPropagator = makeSgp4Propagator(scenario.line1, scenario.line2Secondary);
      const primaryAtSample = primary(scenario.sampleTimeS)!;
      const secondaryAtSample = secondary(scenario.sampleTimeS)!;

      // RTN transform with transport-theorem velocity correction.
      const rtn = relativeRtnState(
        primaryAtSample.r,
        primaryAtSample.v,
        sub(secondaryAtSample.r, primaryAtSample.r),
        sub(secondaryAtSample.v, primaryAtSample.v),
      );
      rtn.deltaR.forEach((value, axis) =>
        expect(Math.abs(value - scenario.expected.rtnAtSample.deltaR[axis]), `deltaR[${axis}]`).toBeLessThanOrEqual(tolerance.rtnKm),
      );
      rtn.deltaV.forEach((value, axis) =>
        expect(Math.abs(value - scenario.expected.rtnAtSample.deltaV[axis]), `deltaV[${axis}]`).toBeLessThanOrEqual(tolerance.rtnKm),
      );

      // TCA root finding.
      const tca = refineTca(primary, secondary, scenario.tcaWindowS[0], scenario.tcaWindowS[1])!;
      expect(Math.abs(tca.tcaS - scenario.expected.tcaS)).toBeLessThanOrEqual(tolerance.tcaS);
      expect(Math.abs(tca.missKm - scenario.expected.missKm)).toBeLessThanOrEqual(1e-6);
      tca.relativeVelocityKmS.forEach((value, axis) =>
        expect(Math.abs(value - scenario.expected.relativeVelocityKms[axis])).toBeLessThanOrEqual(tolerance.relativeVelocityKms),
      );

      // B-plane projection and Pc.
      const primaryAtTca = primary(tca.tcaS)!;
      const secondaryAtTca = secondary(tca.tcaS)!;
      const covarianceA = covarianceEciKm2(scenario.primarySigmaRtnKm, primaryAtTca.r, primaryAtTca.v);
      const covarianceB = covarianceEciKm2(scenario.secondarySigmaRtnKm, secondaryAtTca.r, secondaryAtTca.v);
      const bPlane = projectBPlane(sub(secondaryAtTca.r, primaryAtTca.r), sub(secondaryAtTca.v, primaryAtTca.v), covarianceA, covarianceB);
      expect(Math.abs(bPlane.xiKm - scenario.expected.bPlane.xiKm)).toBeLessThanOrEqual(1e-6);
      expect(Math.abs(bPlane.zetaKm - scenario.expected.bPlane.zetaKm)).toBeLessThanOrEqual(1e-6);
      bPlane.covariance.forEach((value, index) =>
        expect(Math.abs(value - scenario.expected.bPlane.covariance[index])).toBeLessThanOrEqual(1e-6 * Math.max(1, Math.abs(value))),
      );
      const probability = collisionProbability(bPlane.xiKm, bPlane.zetaKm, bPlane.covariance, scenario.hardBodyKm);
      expect(Math.abs(probability - scenario.expected.bPlane.probability)).toBeLessThanOrEqual(
        tolerance.probabilityRelative * scenario.expected.bPlane.probability,
      );

      // CW avoidance burn from the shared burn-epoch state.
      const cam = planCwAvoidance(
        asVec(scenario.camStateRtn.deltaR),
        asVec(scenario.camStateRtn.deltaV),
        scenario.camMeanMotionRadS,
        scenario.camLeadS,
        scenario.camTargetMissKm,
        bPlane.covariance,
        scenario.hardBodyKm,
      );
      cam.deltaVKms.forEach((value, axis) =>
        expect(Math.abs(value - scenario.expected.cam.deltaVKms[axis]), `dv[${axis}]`).toBeLessThanOrEqual(tolerance.cwDeltaVKms),
      );
      expect(Math.abs(cam.missBeforeKm - scenario.expected.cam.missBeforeKm)).toBeLessThanOrEqual(1e-6);
      expect(Math.abs(cam.missAfterKm - scenario.expected.cam.missAfterKm)).toBeLessThanOrEqual(1e-6);
    });
  }
});
