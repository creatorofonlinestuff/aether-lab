import { describe, expect, it } from 'vitest';
import {
  dualQuatFromPose,
  dualQuatMultiply,
  dualQuatPoseError,
  dualQuatToPose,
  dualQuatTransformPoint,
  hazardClearanceM,
  minHazardClearanceM,
  projectHazards,
  quatFromVertical,
  quatRotate,
  solvePoweredDescent6Dof,
} from '../poweredDescent6dof';
import { DESCENT_6DOF_CONFIG } from './descentFixture';

describe('powered descent 6-DOF', () => {
  it('diverts around the hazard field and pinpoints the pad', () => {
    const solution = solvePoweredDescent6Dof(DESCENT_6DOF_CONFIG);
    expect(solution.converged).toBe(true);
    expect(solution.terminalPositionErrorM).toBeLessThan(0.5);
    expect(solution.terminalVelocityMS).toBeLessThan(0.1);
    expect(solution.maxTiltDeg).toBeLessThanOrEqual(DESCENT_6DOF_CONFIG.limits.tiltMaxDeg + 1e-6);
    expect(solution.maxRateRadS).toBeLessThanOrEqual(((DESCENT_6DOF_CONFIG.limits.rateMaxDegS * Math.PI) / 180) + 1e-6);
    expect(solution.maxTorqueNm).toBeLessThanOrEqual(DESCENT_6DOF_CONFIG.limits.rcsTorqueMaxNm + 1e-6);
    expect(solution.maxGimbalDeg).toBeLessThanOrEqual(DESCENT_6DOF_CONFIG.limits.gimbalMaxDeg + 1e-6);
    expect(solution.minHazardClearanceM).toBeGreaterThanOrEqual(DESCENT_6DOF_CONFIG.hazardMarginM! - 1e-6);
    expect(solution.hazardDivertM).toBeGreaterThan(100);
    expect(solution.propellantKg).toBeGreaterThan(0);
    expect(solution.propellantKg).toBeLessThan(DESCENT_6DOF_CONFIG.initialState.massKg - DESCENT_6DOF_CONFIG.inertia.dryMassKg);
  }, 120000);

  it('detects that the direct path is blocked, and flies straighter without hazards', () => {
    // The straight line from the initial state to the pad passes through the
    // cylinder: the hazard field is genuinely on the nominal path.
    let directClearance = Number.POSITIVE_INFINITY;
    for (let t = 0; t <= 1; t += 0.02) {
      const point: [number, number, number] = [
        DESCENT_6DOF_CONFIG.initialState.positionM[0] * (1 - t),
        DESCENT_6DOF_CONFIG.initialState.positionM[1] * (1 - t),
        DESCENT_6DOF_CONFIG.initialState.positionM[2] * (1 - t),
      ];
      directClearance = Math.min(directClearance, minHazardClearanceM(point, DESCENT_6DOF_CONFIG.hazards));
    }
    expect(directClearance).toBeLessThan(0);
    const withHazards = solvePoweredDescent6Dof(DESCENT_6DOF_CONFIG);
    const withoutHazards = solvePoweredDescent6Dof({ ...DESCENT_6DOF_CONFIG, hazards: [] });
    expect(withoutHazards.hazardDivertM).toBeLessThan(withHazards.hazardDivertM);
    expect(withHazards.minHazardClearanceM).toBeGreaterThanOrEqual(DESCENT_6DOF_CONFIG.hazardMarginM! - 1e-6);
  }, 240000);

  it('is deterministic', () => {
    const a = solvePoweredDescent6Dof(DESCENT_6DOF_CONFIG);
    const b = solvePoweredDescent6Dof(DESCENT_6DOF_CONFIG);
    expect(a.propellantKg).toBe(b.propellantKg);
    expect(a.terminalPositionErrorM).toBe(b.terminalPositionErrorM);
    expect(a.nodes.map((node) => node.positionM)).toEqual(b.nodes.map((node) => node.positionM));
  }, 240000);

  it('damps the slosh and reports a passive margin', () => {
    const solution = solvePoweredDescent6Dof(DESCENT_6DOF_CONFIG);
    expect(solution.sloshDampingRatio).toBeGreaterThanOrEqual(0.04);
    expect(solution.sloshEnergyFinalJ).toBeLessThan(100);
  }, 120000);

  it('composes dual quaternion poses and transforms points', () => {
    const attitude = quatFromVertical([0, 0, 1]);
    const pose = dualQuatFromPose(attitude, [10, -20, 30]);
    const roundTrip = dualQuatToPose(pose);
    expect(roundTrip.positionM[0]).toBeCloseTo(10, 9);
    expect(roundTrip.positionM[1]).toBeCloseTo(-20, 9);
    expect(roundTrip.positionM[2]).toBeCloseTo(30, 9);
    expect(roundTrip.attitude[0]).toBeCloseTo(1, 9);
    const point = dualQuatTransformPoint(pose, [1, 2, 3]);
    expect(point[0]).toBeCloseTo(11, 9);
    expect(point[1]).toBeCloseTo(-18, 9);
    expect(point[2]).toBeCloseTo(33, 9);
    const composed = dualQuatMultiply(pose, dualQuatFromPose([1, 0, 0, 0], [1, 2, 3]));
    const error = dualQuatPoseError(pose, composed);
    expect(error.positionM[0]).toBeCloseTo(1, 9);
    expect(error.positionM[1]).toBeCloseTo(2, 9);
    expect(error.positionM[2]).toBeCloseTo(3, 9);
    expect(error.angleRad).toBeLessThan(1e-9);
  });

  it('rotates the body axis with the attitude quaternion', () => {
    const tilted = quatFromVertical([1, 0, 1]);
    const bodyAxis = quatRotate(tilted, [0, 0, 1]);
    expect(bodyAxis[0]).toBeCloseTo(Math.SQRT1_2, 9);
    expect(bodyAxis[2]).toBeCloseTo(Math.SQRT1_2, 9);
  });

  it('projects out of a hazard cylinder to the requested margin', () => {
    const hazard = DESCENT_6DOF_CONFIG.hazards[0];
    const inside: [number, number, number] = [3200, 1600, 600];
    expect(hazardClearanceM(inside, hazard)).toBeCloseTo(-520, 9);
    const projected = projectHazards(inside, DESCENT_6DOF_CONFIG.hazards, 15);
    expect(hazardClearanceM(projected, hazard)).toBeGreaterThanOrEqual(15 - 1e-9);
  });
});
