import { describe, expect, it } from 'vitest';
import fixture from '../../../shared/descent6dof-vectors.json';
import {
  dualQuatFromPose,
  dualQuatMultiply,
  dualQuatPoseError,
  dualQuatToPose,
  dualQuatTransformPoint,
  hazardClearanceM,
  minHazardClearanceM,
  projectHazards,
  rigidBodyDerivative,
  rk4Step,
  sloshStep,
  type DescentPlantParams,
  type TerrainHazard,
} from '../poweredDescent6dof';

const TOL = fixture.tolerance;

function expectClose(got: number, want: number, label: string): void {
  expect(Math.abs(got - want), `${label}: ${got} != ${want}`).toBeLessThanOrEqual(TOL * Math.max(1, Math.abs(got), Math.abs(want)));
}

describe('shared 6-DOF descent fixture', () => {
  it('matches the dual-quaternion kernels', () => {
    for (const c of fixture.dualQuaternion) {
      const pose = dualQuatFromPose(c.attitude as [number, number, number, number], c.translation as [number, number, number]);
      const roundTrip = dualQuatToPose(pose);
      roundTrip.attitude.forEach((value, i) => expectClose(value, c.expectedPose.attitude[i], `attitude[${i}]`));
      roundTrip.positionM.forEach((value, i) => expectClose(value, c.expectedPose.position[i], `position[${i}]`));
      const second = dualQuatFromPose(c.secondAttitude as [number, number, number, number], c.secondTranslation as [number, number, number]);
      const composed = dualQuatMultiply(pose, second);
      composed.real.forEach((value, i) => expectClose(value, c.expectedComposed.real[i], `real[${i}]`));
      composed.dual.forEach((value, i) => expectClose(value, c.expectedComposed.dual[i], `dual[${i}]`));
      dualQuatTransformPoint(pose, c.point as [number, number, number]).forEach((value, i) => expectClose(value, c.expectedPoint[i], `point[${i}]`));
      const error = dualQuatPoseError(pose, composed);
      error.positionM.forEach((value, i) => expectClose(value, c.expectedError.position[i], `error[${i}]`));
      expectClose(error.angleRad, c.expectedError.angleRad, 'error angle');
    }
  });

  it('matches the hazard projection kernels', () => {
    for (const c of fixture.hazardProjection) {
      const hazards = c.hazards as unknown as TerrainHazard[];
      const projected = projectHazards(c.position as [number, number, number], hazards, c.marginM);
      projected.forEach((value, i) => expectClose(value, c.expectedProjected[i], `projected[${i}]`));
      const clearance = minHazardClearanceM(projected, hazards);
      if (c.expectedClearance === null) expect(clearance).toBe(Number.POSITIVE_INFINITY);
      else expectClose(clearance, c.expectedClearance, 'clearance');
      const cylinder = hazardClearanceM(projected, hazards[0]);
      if (c.expectedCylinderClearance === null) expect(cylinder).toBe(Number.POSITIVE_INFINITY);
      else expectClose(cylinder, c.expectedCylinderClearance, 'cylinder clearance');
    }
  });

  it('matches the slosh and rigid-body kernels', () => {
    for (const c of fixture.slosh) {
      const got = sloshStep(c.state as [number, number, number, number], c.lateralAccel as [number, number], c.h, c.model);
      got.forEach((value, i) => expectClose(value, c.expected[i], `slosh[${i}]`));
    }
    for (const c of fixture.rigidBodyDerivative) {
      const plant = c.plant as unknown as DescentPlantParams;
      rigidBodyDerivative(c.state, c.control, plant).forEach((value, i) => expectClose(value, c.expected[i], `derivative[${i}]`));
    }
    for (const c of fixture.rk4Step) {
      const plant = c.plant as unknown as DescentPlantParams;
      rk4Step(c.state, c.control, c.dt, plant, c.substeps).forEach((value, i) => expectClose(value, c.expected[i], `rk4[${i}]`));
    }
  });
});
