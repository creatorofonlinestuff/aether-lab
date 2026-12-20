import { describe, expect, it } from 'vitest';
import { DEFAULT_FAULTS, runFaultScenario } from '../faultGnc';

const noFaults = {
  ...DEFAULT_FAULTS,
  starTrackerBlinded: false,
  gyroBias: false,
  thrusterStuck: false,
};

describe('fault-tolerant GNC supervisor', () => {
  it('keeps both channels healthy with no faults', () => {
    const result = runFaultScenario(noFaults);
    expect(result.naiveSteadyErrorDeg).toBeLessThan(0.2);
    expect(result.ftSteadyErrorDeg).toBeLessThan(0.2);
    expect(result.stuckDetectedAtS).toBeNull();
    expect(Math.abs(result.biasFinalDegS)).toBeLessThan(0.05);
  });

  it('rejects a blinded star tracker instead of following it', () => {
    const result = runFaultScenario({ ...noFaults, starTrackerBlinded: true });
    expect(result.naivePeakDeg).toBeGreaterThan(10);
    expect(result.ftPeakDeg).toBeLessThan(result.naivePeakDeg * 0.5);
    expect(result.ftSteadyErrorDeg).toBeLessThan(1);
    expect(result.blindRejected).toBeGreaterThan(50);
  });

  it('estimates gyro bias and beats the naive derivative term', () => {
    const result = runFaultScenario({ ...noFaults, gyroBias: true, gyroBiasDegS: 0.5 });
    expect(result.biasFinalDegS).toBeCloseTo(0.5, 0);
    expect(Math.abs(result.biasFinalDegS - 0.5)).toBeLessThan(0.1);
    expect(result.ftPeakDeg).toBeLessThan(result.naivePeakDeg);
  });

  it('detects and compensates a stuck-open thruster', () => {
    const result = runFaultScenario({ ...noFaults, thrusterStuck: true });
    expect(result.stuckDetectedAtS).not.toBeNull();
    if (result.stuckDetectedAtS !== null) {
      expect(result.stuckDetectedAtS).toBeGreaterThanOrEqual(DEFAULT_FAULTS.stuckStartS);
      expect(result.stuckDetectedAtS).toBeLessThan(DEFAULT_FAULTS.stuckStartS + 15);
    }
    expect(result.ftSteadyErrorDeg).toBeLessThan(result.naiveSteadyErrorDeg);
  });

  it('handles all three faults at once', () => {
    const result = runFaultScenario(DEFAULT_FAULTS);
    expect(result.ftPeakDeg).toBeLessThan(result.naivePeakDeg);
    expect(result.stuckDetectedAtS).not.toBeNull();
    expect(result.points.length).toBeGreaterThan(200);
  });

  it('is deterministic for a fixed seed', () => {
    const a = runFaultScenario(DEFAULT_FAULTS);
    const b = runFaultScenario(DEFAULT_FAULTS);
    expect(a.ftPeakDeg).toBe(b.ftPeakDeg);
    expect(a.naivePeakDeg).toBe(b.naivePeakDeg);
    expect(a.stuckDetectedAtS).toBe(b.stuckDetectedAtS);
  });
});
