import { mulberry32 } from './monteCarlo';
import { gaussianPair } from './ekf';
import { clamp } from './vec';

export interface FaultConfig {
  starTrackerBlinded: boolean;
  blindStartS: number;
  blindEndS: number;
  gyroBias: boolean;
  gyroBiasDegS: number;
  biasStartS: number;
  thrusterStuck: boolean;
  stuckStartS: number;
  stuckTorqueNm: number;
  durationS: number;
  seed: number;
}

export const DEFAULT_FAULTS: FaultConfig = {
  starTrackerBlinded: true,
  blindStartS: 30,
  blindEndS: 65,
  gyroBias: true,
  gyroBiasDegS: 0.5,
  biasStartS: 10,
  thrusterStuck: true,
  stuckStartS: 45,
  stuckTorqueNm: 0.08,
  durationS: 120,
  seed: 2026,
};

export interface FaultPoint {
  t: number;
  naiveErrorDeg: number;
  ftErrorDeg: number;
  biasEstimateDegS: number;
  starValid: boolean;
  stuckDetected: boolean;
}

export interface FaultResult {
  points: FaultPoint[];
  naivePeakDeg: number;
  ftPeakDeg: number;
  naiveSteadyErrorDeg: number;
  ftSteadyErrorDeg: number;
  biasFinalDegS: number;
  biasTruthDegS: number;
  stuckDetectedAtS: number | null;
  blindRejected: number;
}

const DEG = Math.PI / 180;
const INERTIA = 12;
const KP = 0.6;
const KD = 3.7;
const TORQUE_LIMIT = 0.12;
const BLIND_OFFSET = 25 * DEG;

const wrap = (angle: number): number => Math.atan2(Math.sin(angle), Math.cos(angle));

interface ChannelResult {
  errors: number[];
  biasEstimates: number[];
  starValid: number[];
  stuckDetected: number[];
  stuckDetectedAtS: number | null;
  blindRejected: number;
}

/**
 * 1D rigid-body attitude channel with star-tracker + gyro sensing and a PD
 * controller. The fault-tolerant channel adds innovation gating, gyro-bias
 * estimation and a disturbance observer for stuck thrusters.
 */
function simulateChannel(config: FaultConfig, faultTolerant: boolean): ChannelResult {
  const dt = 0.05;
  const steps = Math.floor(config.durationS / dt);
  const rand = mulberry32(config.seed);
  const biasTruth = config.gyroBias ? config.gyroBiasDegS * DEG : 0;

  let theta = 2 * DEG;
  let omega = 0;
  let thetaEst = theta;
  let biasEst = 0;
  let pTheta = (0.2 * DEG) ** 2;
  let pBias = (0.1 * DEG) ** 2;
  let pCross = 0;
  let disturbanceEst = 0;
  let detectTimer = 0;
  let stuckDetected = false;
  let stuckDetectedAtS: number | null = null;
  let blindRejected = 0;
  let rejectStreak = 0;
  let previousRateMeasured = 0;

  const errors: number[] = [];
  const biasEstimates: number[] = [];
  const starValidSeries: number[] = [];
  const stuckSeries: number[] = [];

  for (let step = 0; step < steps; step++) {
    const t = step * dt;
    const [gGyro] = gaussianPair(rand);
    const [gStar] = gaussianPair(rand);
    const gyroBias = config.gyroBias && t >= config.biasStartS ? biasTruth : 0;
    const gyro = omega + gyroBias + gGyro * 0.01 * DEG;
    const isBlind = config.starTrackerBlinded && t >= config.blindStartS && t <= config.blindEndS;
    const starValid = !isBlind;
    const starMeasurement = theta + (starValid ? 0 : BLIND_OFFSET) + gStar * 0.05 * DEG;

    if (faultTolerant) {
      const p00 = pTheta - 2 * dt * pCross + dt * dt * pBias;
      const p01 = pCross - dt * pBias;
      const p11 = pBias;
      thetaEst += (gyro - biasEst) * dt;
      pTheta = p00 + 1e-6 * dt;
      pCross = p01;
      pBias = p11 + 1e-9 * dt;

      const innovation = wrap(starMeasurement - thetaEst);
      const gate = 3 * Math.sqrt(pTheta + (0.05 * DEG) ** 2);
      if (!starValid) {
        // Sun sensors flag the blinding window; the tracker is ignored.
        blindRejected++;
        rejectStreak++;
      } else {
        if (Math.abs(innovation) > gate && rejectStreak > 40) {
          // Re-acquisition timeout: gating alone can lock the filter out forever.
          pTheta += (0.6 * DEG) ** 2;
          pBias += (0.02 * DEG) ** 2;
        }
        const s = pTheta + (0.05 * DEG) ** 2;
        if (Math.abs(innovation) < 3 * Math.sqrt(s)) {
          const k0 = pTheta / s;
          const k1 = pCross / s;
          thetaEst += k0 * innovation;
          biasEst += k1 * innovation;
          const n00 = (1 - k0) * pTheta;
          const n01 = (1 - k0) * pCross;
          const n11 = pBias - k1 * pCross;
          pTheta = n00;
          pCross = n01;
          pBias = n11;
          rejectStreak = 0;
        } else {
          rejectStreak++;
          blindRejected++;
        }
      }
    } else {
      thetaEst = starMeasurement;
      biasEst = 0;
    }

    const rateMeasured = faultTolerant ? gyro - biasEst : gyro;
    let command = clamp(-KP * thetaEst - KD * rateMeasured, -TORQUE_LIMIT, TORQUE_LIMIT);

    if (faultTolerant) {
      const accelMeasured = (rateMeasured - previousRateMeasured) / dt;
      const accelCommanded = command / INERTIA;
      const torqueResidual = (accelMeasured - accelCommanded) * INERTIA;
      disturbanceEst += (torqueResidual - disturbanceEst) * 0.04;
      if (Math.abs(disturbanceEst) > 0.035) detectTimer += dt;
      else detectTimer = Math.max(0, detectTimer - dt);
      if (detectTimer > 1.5 && !stuckDetected) {
        stuckDetected = true;
        stuckDetectedAtS = t;
      }
    }
    previousRateMeasured = rateMeasured;

    // Once a stuck valve is detected the FT channel isolates it and reconfigures
    // onto the redundant thruster set; the naive channel keeps the fault.
    const isolated = faultTolerant && stuckDetected;
    const stuckTorque = config.thrusterStuck && t >= config.stuckStartS && !isolated ? config.stuckTorqueNm : 0;
    omega += ((command + stuckTorque) / INERTIA) * dt;
    theta = wrap(theta + omega * dt);

    if (step % 5 === 0) {
      errors.push(Math.abs(theta) / DEG);
      biasEstimates.push(biasEst / DEG);
      starValidSeries.push(starValid ? 1 : 0);
      stuckSeries.push(stuckDetected ? 1 : 0);
    }
  }

  return {
    errors,
    biasEstimates,
    starValid: starValidSeries,
    stuckDetected: stuckSeries,
    stuckDetectedAtS,
    blindRejected,
  };
}

/** Runs the naive and fault-tolerant channels over the same fault timeline. */
export function runFaultScenario(config: FaultConfig): FaultResult {
  const naive = simulateChannel(config, false);
  const ft = simulateChannel(config, true);
  const points: FaultPoint[] = naive.errors.map((error, index) => ({
    t: index * 0.5,
    naiveErrorDeg: error,
    ftErrorDeg: ft.errors[index] ?? 0,
    biasEstimateDegS: ft.biasEstimates[index] ?? 0,
    starValid: (naive.starValid[index] ?? 0) === 1,
    stuckDetected: (ft.stuckDetected[index] ?? 0) === 1,
  }));
  const tail = points.slice(-30);
  return {
    points,
    naivePeakDeg: Math.max(...points.map((p) => p.naiveErrorDeg)),
    ftPeakDeg: Math.max(...points.map((p) => p.ftErrorDeg)),
    naiveSteadyErrorDeg: Math.max(...tail.map((p) => p.naiveErrorDeg)),
    ftSteadyErrorDeg: Math.max(...tail.map((p) => p.ftErrorDeg)),
    biasFinalDegS: ft.biasEstimates[ft.biasEstimates.length - 1] ?? 0,
    biasTruthDegS: config.gyroBias ? config.gyroBiasDegS : 0,
    stuckDetectedAtS: ft.stuckDetectedAtS,
    blindRejected: ft.blindRejected,
  };
}
