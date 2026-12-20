import { clamp } from './vec';

export type DrillId = 'lox-rupture' | 'rw-saturation' | 'star-tracker' | 'entry-corridor';

export type DrillQuality = 'optimal' | 'acceptable' | 'poor';

export interface DrillMetrics {
  deltaVMs: number;
  thermalMarginC: number;
  ekfConvergence: number;
}

export interface DrillAction {
  id: string;
  label: string;
  detail: string;
  effects: Partial<DrillMetrics>;
  outcome: string;
  quality: DrillQuality;
}

export interface DrillStep {
  prompt: string;
  telemetry: string[];
  actions: DrillAction[];
}

export interface DrillScenario {
  id: DrillId;
  title: string;
  subtitle: string;
  difficulty: 'NOMINAL' | 'SEVERE' | 'CRITICAL';
  initial: DrillMetrics;
  steps: DrillStep[];
}

export interface DrillLogEntry {
  step: number;
  prompt: string;
  action: string;
  outcome: string;
  quality: DrillQuality;
}

export interface DrillState {
  scenarioId: DrillId;
  stepIndex: number;
  metrics: DrillMetrics;
  log: DrillLogEntry[];
  status: 'active' | 'complete';
  score: number;
}

export const DRILLS: DrillScenario[] = [
  {
    id: 'lox-rupture',
    title: 'LOX Tank Rupture',
    subtitle: 'Apollo 13-style cryo failure with a free-return decision',
    difficulty: 'CRITICAL',
    initial: { deltaVMs: 0, thermalMarginC: 18, ekfConvergence: 92 },
    steps: [
      {
        prompt: 'Bay 4 pressure is falling and the fuel-cell stack is browning out. What do you do first?',
        telemetry: ['LOX TANK 2: 12 psi and falling', 'BUS VOLTAGE: 24.1 V', 'EKF: 92% converged'],
        actions: [
          {
            id: 'stir',
            label: 'Stir the cryo tanks',
            detail: 'Run the fans to settle the propellant before the pressure estimate is trusted.',
            effects: { deltaVMs: 2, thermalMarginC: -4, ekfConvergence: -6 },
            outcome: 'Stirring accelerates boil-off; pressure keeps dropping and the thermal margin narrows.',
            quality: 'poor',
          },
          {
            id: 'isolate',
            label: 'Isolate the ruptured tank and shed the fuel cell',
            detail: 'Close the manifolds, drop the failed stack and preserve the descent batteries.',
            effects: { deltaVMs: 1, thermalMarginC: 6, ekfConvergence: 4 },
            outcome: 'The leak is isolated. Battery reserve is now the binding constraint.',
            quality: 'optimal',
          },
          {
            id: 'pressurize',
            label: 'Pressurize from the helium bottle',
            detail: 'Try to push the remaining oxidizer into the feed line.',
            effects: { deltaVMs: 3, thermalMarginC: -8, ekfConvergence: 1 },
            outcome: 'Helium escapes through the rupture and the tank warms faster.',
            quality: 'poor',
          },
        ],
      },
      {
        prompt: 'The free-return trajectory is short by 140 m/s. When do you spend the burn?',
        telemetry: ['PC+2 BURN OPTION: 140 m/s', 'RCS QUAD A: 87% PROPELLANT', 'LUNAR SOI ENTRY: T-19 h'],
        actions: [
          {
            id: 'pc2',
            label: 'Execute the PC+2 burn',
            detail: 'Use the lunar gravity assist and burn at the optimum node.',
            effects: { deltaVMs: 140, thermalMarginC: 2, ekfConvergence: 3 },
            outcome: 'The burn is efficient and the return corridor closes cleanly.',
            quality: 'optimal',
          },
          {
            id: 'early',
            label: 'Burn immediately',
            detail: 'Correct now while the attitude is already pointed.',
            effects: { deltaVMs: 198, thermalMarginC: 0, ekfConvergence: 1 },
            outcome: 'The early burn costs 58 m/s more and loads the entry corridor.',
            quality: 'acceptable',
          },
          {
            id: 'skip',
            label: 'Skip the burn',
            detail: 'Trust the existing return and save propellant.',
            effects: { deltaVMs: 0, thermalMarginC: -12, ekfConvergence: -10 },
            outcome: 'The corridor drifts shallow; the entry thermal load becomes marginal.',
            quality: 'poor',
          },
        ],
      },
      {
        prompt: 'Entry interface is 20 minutes out. The LM is cold and the EKF is drifting. Final call?',
        telemetry: ['HEAT SHIELD MARGIN: 11 °C', 'EKF: 74% converged', 'BATTERY: 38%'],
        actions: [
          {
            id: 'lm-power',
            label: 'Power the LM and cold-soak the guidance',
            detail: 'Bring the backup computer online and cross-check the state.',
            effects: { deltaVMs: 4, thermalMarginC: 3, ekfConvergence: 12 },
            outcome: 'The LM takes the load; the EKF fuses the second state estimate.',
            quality: 'optimal',
          },
          {
            id: 'pray',
            label: 'Fly the existing solution',
            detail: 'Keep the power profile and accept the current estimate.',
            effects: { deltaVMs: 0, thermalMarginC: 0, ekfConvergence: -4 },
            outcome: 'The solution holds but the uncertainty band is wider than the corridor.',
            quality: 'acceptable',
          },
          {
            id: 'dump',
            label: 'Dump the service module',
            detail: 'Separate early to save mass.',
            effects: { deltaVMs: 0, thermalMarginC: -16, ekfConvergence: -18 },
            outcome: 'The early separation removes the heat-shield attitude reference.',
            quality: 'poor',
          },
        ],
      },
    ],
  },
  {
    id: 'rw-saturation',
    title: 'Reaction Wheel Saturation',
    subtitle: 'Starliner-style stuck thruster with a saturated wheel triad',
    difficulty: 'SEVERE',
    initial: { deltaVMs: 0, thermalMarginC: 25, ekfConvergence: 88 },
    steps: [
      {
        prompt: 'Wheel 3 is at 98% saturation and the attitude error is growing. First response?',
        telemetry: ['RW-3: 98%', 'ATT ERROR: 0.8°', 'RCS JET TEMP: 104 °C'],
        actions: [
          {
            id: 'desaturate',
            label: 'Desaturate with the paired RCS jets',
            detail: 'Use the torque-balanced jet pair and keep the pointing deadband.',
            effects: { deltaVMs: 6, thermalMarginC: 1, ekfConvergence: 2 },
            outcome: 'Momentum is dumped with a minimal translational disturbance.',
            quality: 'optimal',
          },
          {
            id: 'disable',
            label: 'Disable wheel 3',
            detail: 'Run on the remaining two wheels.',
            effects: { deltaVMs: 0, thermalMarginC: -5, ekfConvergence: -8 },
            outcome: 'You lose an axis and the attitude error grows in the blind direction.',
            quality: 'poor',
          },
          {
            id: 'full-jet',
            label: 'Fire a single jet hard',
            detail: 'Kill the error quickly with one big impulse.',
            effects: { deltaVMs: 22, thermalMarginC: -3, ekfConvergence: 1 },
            outcome: 'The error drops but the wheel is reloaded and the propellant cost is high.',
            quality: 'acceptable',
          },
        ],
      },
      {
        prompt: 'A thruster is stuck open. The vehicle is slowly rotating. How do you isolate it?',
        telemetry: ['JET B2: 100% duty cycle', 'ROTATION RATE: 0.4°/s', 'RCS QUAD B: 61%'],
        actions: [
          {
            id: 'valve',
            label: 'Close the isolation valve and swap to the redundant set',
            detail: 'Shut the manifold, burn the opposite jet briefly, then reconfigure.',
            effects: { deltaVMs: 9, thermalMarginC: 2, ekfConvergence: 5 },
            outcome: 'The stuck valve is isolated and the redundant set holds attitude.',
            quality: 'optimal',
          },
          {
            id: 'fight',
            label: 'Fight it with the opposite jet continuously',
            detail: 'Keep the counter-thrust on until docking.',
            effects: { deltaVMs: 34, thermalMarginC: -6, ekfConvergence: -2 },
            outcome: 'Propellant pours out while the vehicle stays roughly pointed.',
            quality: 'poor',
          },
          {
            id: 'handover',
            label: 'Hand over to the manual attitude mode',
            detail: 'Take the stick and fly the deadband yourself.',
            effects: { deltaVMs: 15, thermalMarginC: 0, ekfConvergence: 1 },
            outcome: 'The crew stabilizes the vehicle, at the cost of extra propellant.',
            quality: 'acceptable',
          },
        ],
      },
      {
        prompt: 'Docking is 12 minutes away and the propellant is tight. Your call?',
        telemetry: ['PROPELLANT: 18%', 'ATT ERROR: 0.2°', 'WHEEL 1/2: 72% / 65%'],
        actions: [
          {
            id: 'slow',
            label: 'Slow the approach and hold the inner deadband',
            detail: 'Reduce closing rate and let the wheels manage the fine pointing.',
            effects: { deltaVMs: 5, thermalMarginC: 1, ekfConvergence: 2 },
            outcome: 'A patient approach docks with margin to spare.',
            quality: 'optimal',
          },
          {
            id: 'rush',
            label: 'Rush the final approach',
            detail: 'Close the last 180 m at the normal rate.',
            effects: { deltaVMs: 11, thermalMarginC: -2, ekfConvergence: -3 },
            outcome: 'The docking is harder than it needs to be and the contact load spikes.',
            quality: 'acceptable',
          },
          {
            id: 'abort',
            label: 'Abort and retreat to the hold point',
            detail: 'Reset the approach and try again next orbit.',
            effects: { deltaVMs: 28, thermalMarginC: 0, ekfConvergence: 4 },
            outcome: 'Safe but expensive: the retreat and re-approach burn a full tank margin.',
            quality: 'acceptable',
          },
        ],
      },
    ],
  },
  {
    id: 'star-tracker',
    title: 'Star-Tracker Solar Blinding',
    subtitle: 'Attitude estimate lost in the Sun exclusion cone',
    difficulty: 'SEVERE',
    initial: { deltaVMs: 0, thermalMarginC: 30, ekfConvergence: 55 },
    steps: [
      {
        prompt: 'The star tracker is flooded by sunlight and the attitude estimate is diverging. First move?',
        telemetry: ['ST-1 PERISCOPE: SUN IN FOV', 'ATT COVARIANCE: 2.4°', 'EKF: 55% converged'],
        actions: [
          {
            id: 'gate',
            label: 'Gate the tracker and coast on the gyro',
            effects: { deltaVMs: 0, thermalMarginC: 0, ekfConvergence: -5 },
            detail: 'Reject the outlier measurements and propagate with the IMU.',
            outcome: 'The estimate stops diverging but drifts on gyro bias.',
            quality: 'optimal',
          },
          {
            id: 'trust',
            label: 'Keep the tracker in the loop',
            detail: 'Average its measurements to smooth the noise.',
            effects: { deltaVMs: 0, thermalMarginC: 0, ekfConvergence: -22 },
            outcome: 'The blinding biases the solution; covariance balloons.',
            quality: 'poor',
          },
          {
            id: 'safe',
            label: 'Go to safe mode immediately',
            detail: 'Drop pointing and point the arrays at the Sun.',
            effects: { deltaVMs: 3, thermalMarginC: 4, ekfConvergence: 2 },
            outcome: 'Safe mode protects power but interrupts the mission timeline.',
            quality: 'acceptable',
          },
        ],
      },
      {
        prompt: 'Gyro bias is estimated at 0.05°/s. How do you re-acquire?',
        telemetry: ['GYRO BIAS: 0.05°/s', 'ST-2: OCCULTED', 'ATT COVARIANCE: 1.1°'],
        actions: [
          {
            id: 'bias-est',
            label: 'Estimate the bias and slew away from the Sun',
            detail: 'Use the second tracker once the vehicle rotates out of the exclusion cone.',
            effects: { deltaVMs: 4, thermalMarginC: 1, ekfConvergence: 18 },
            outcome: 'The bias is removed and ST-2 re-acquires a clean star field.',
            quality: 'optimal',
          },
          {
            id: 'wait',
            label: 'Wait for orbital sunset',
            detail: 'Coast until the Sun sets and the tracker recovers on its own.',
            effects: { deltaVMs: 0, thermalMarginC: -3, ekfConvergence: 4 },
            outcome: 'It works, but the thermal margin drains while you wait.',
            quality: 'acceptable',
          },
          {
            id: 'calibrate',
            label: 'Recalibrate the gyro from the blinded tracker',
            detail: "Trust the tracker's star centroids despite the glare.",
            effects: { deltaVMs: 0, thermalMarginC: 0, ekfConvergence: -14 },
            outcome: 'The calibration absorbs the glare bias and makes the drift worse.',
            quality: 'poor',
          },
        ],
      },
      {
        prompt: 'The EKF is back but the fault flag is still latched. Close it out?',
        telemetry: ['EKF: 78% converged', 'FAULT LATCH: ST-1', 'THERMAL MARGIN: 28 °C'],
        actions: [
          {
            id: 'recover',
            label: 'Run the supervised re-acquisition and clear the latch',
            detail: 'Verify three good star fixes before returning to the primary.',
            effects: { deltaVMs: 1, thermalMarginC: 0, ekfConvergence: 8 },
            outcome: 'The supervisor confirms recovery and the primary is back online.',
            quality: 'optimal',
          },
          {
            id: 'force',
            label: 'Force-clear the latch',
            detail: 'Override the supervisor and use ST-1 immediately.',
            effects: { deltaVMs: 0, thermalMarginC: 0, ekfConvergence: -10 },
            outcome: 'The fault returns as soon as the Sun re-enters the FOV.',
            quality: 'poor',
          },
          {
            id: 'keep',
            label: 'Keep ST-2 for the rest of the pass',
            detail: 'Stay on the backup tracker.',
            effects: { deltaVMs: 0, thermalMarginC: 1, ekfConvergence: 2 },
            outcome: 'No harm done; the backup carries the pass.',
            quality: 'acceptable',
          },
        ],
      },
    ],
  },
  {
    id: 'entry-corridor',
    title: 'Entry Corridor Narrowing',
    subtitle: 'Lifting entry with a shrinking thermal and G corridor',
    difficulty: 'CRITICAL',
    initial: { deltaVMs: 0, thermalMarginC: 32, ekfConvergence: 80 },
    steps: [
      {
        prompt: 'The predicted entry interface is 12 km shallow. Bank angle is 45°. What now?',
        telemetry: ['PREDICTED ENTRY: -6.2° (target -6.0°)', 'PEAK G: 8.4', 'HEAT RATE MARGIN: 19%'],
        actions: [
          {
            id: 'bank',
            label: 'Roll to a steeper bank and trim the lift vector',
            detail: 'Increase the descent rate early while the dynamic pressure is low.',
            effects: { deltaVMs: 2, thermalMarginC: 4, ekfConvergence: 2 },
            outcome: 'The corridor is re-centered with a small propulsive trim.',
            quality: 'optimal',
          },
          {
            id: 'wait',
            label: 'Wait for the atmosphere to capture',
            detail: 'Let the lifting entry fly itself.',
            effects: { deltaVMs: 0, thermalMarginC: -9, ekfConvergence: -3 },
            outcome: 'You skip out briefly, re-entering steeper and hotter.',
            quality: 'poor',
          },
          {
            id: 'retro',
            label: 'Fire a retro burn',
            detail: 'Take the 12 km out with thrust instead.',
            effects: { deltaVMs: 38, thermalMarginC: 2, ekfConvergence: 1 },
            outcome: 'The burn works but costs far more than bank modulation.',
            quality: 'acceptable',
          },
        ],
      },
      {
        prompt: 'Peak heating is high and the G-load is climbing. The heat-rate hold is active. Choose a target.',
        telemetry: ['HEAT RATE: 92% LIMIT', 'G LOAD: 7.8', 'SKIP-OUT PREDICTED: NEGATIVE'],
        actions: [
          {
            id: 'heat-hold',
            label: 'Hold heat rate and accept a longer flight',
            detail: 'Keep the bank modulation on the heat-rate limiter.',
            effects: { deltaVMs: 0, thermalMarginC: 5, ekfConvergence: 1 },
            outcome: 'The heat load stays inside the margin; the downrange stretches.',
            quality: 'optimal',
          },
          {
            id: 'g-hold',
            label: 'Switch to G-load hold',
            detail: 'Prioritize crew load over heat rate.',
            effects: { deltaVMs: 0, thermalMarginC: -6, ekfConvergence: 0 },
            outcome: 'The Gs ease but the heat shield takes the extra load.',
            quality: 'acceptable',
          },
          {
            id: 'skip',
            label: 'Pull up for a skip',
            detail: 'Bounce off the atmosphere for more range.',
            effects: { deltaVMs: 1, thermalMarginC: -14, ekfConvergence: -8 },
            outcome: 'The skip re-entry doubles the thermal pulse and stresses the EKF.',
            quality: 'poor',
          },
        ],
      },
      {
        prompt: 'The EKF is lagging at 90 km altitude and the landing ellipse is 40 km long. Final correction?',
        telemetry: ['NAV ERROR: 2.8 km', 'EKF: 61% converged', 'PARACHUTE MARGIN: 7 km'],
        actions: [
          {
            id: 'nav-fix',
            label: 'Fuse the ground beacon and trim the bank',
            detail: 'Update the navigation solution with the ranging beacon, then bank to the target.',
            effects: { deltaVMs: 1, thermalMarginC: 2, ekfConvergence: 16 },
            outcome: 'The ellipse shrinks to 9 km and the chute deploy point is inside the zone.',
            quality: 'optimal',
          },
          {
            id: 'dead-reckon',
            label: 'Fly dead reckoning',
            detail: 'Ignore the beacon and trust the inertial solution.',
            effects: { deltaVMs: 0, thermalMarginC: 0, ekfConvergence: -6 },
            outcome: 'The error is acceptable but the ellipse stays wide.',
            quality: 'acceptable',
          },
          {
            id: 'dump-ballast',
            label: 'Dump ballast to stretch the glide',
            detail: 'Lighten the vehicle for more lift.',
            effects: { deltaVMs: 0, thermalMarginC: -8, ekfConvergence: -4 },
            outcome: 'The glide changes abruptly; the navigation solution lags the new dynamics.',
            quality: 'poor',
          },
        ],
      },
    ],
  },
];

export const drillById = (id: DrillId): DrillScenario => DRILLS.find((drill) => drill.id === id) ?? DRILLS[0];

const clampMetrics = (metrics: DrillMetrics): DrillMetrics => ({
  deltaVMs: Math.max(0, metrics.deltaVMs),
  thermalMarginC: clamp(metrics.thermalMarginC, -20, 60),
  ekfConvergence: clamp(metrics.ekfConvergence, 0, 100),
});

export function scoreDrill(metrics: DrillMetrics): number {
  const dvScore = clamp(100 - metrics.deltaVMs / 2.5, 0, 100);
  const thermalScore = clamp((metrics.thermalMarginC / 40) * 100, 0, 100);
  const ekfScore = clamp(metrics.ekfConvergence, 0, 100);
  return Math.round(0.34 * dvScore + 0.33 * thermalScore + 0.33 * ekfScore);
}

export function drillGrade(score: number): string {
  if (score >= 85) return 'MISSION CONTROL READY';
  if (score >= 70) return 'FLIGHT DIRECTOR';
  if (score >= 55) return 'FLIGHT CONTROLLER';
  return 'NEEDS ANOTHER SIM';
}

export function startDrill(id: DrillId): DrillState {
  const scenario = drillById(id);
  return {
    scenarioId: id,
    stepIndex: 0,
    metrics: { ...scenario.initial },
    log: [],
    status: 'active',
    score: scoreDrill(scenario.initial),
  };
}

export function applyDrillAction(state: DrillState, actionId: string): DrillState {
  if (state.status === 'complete') return state;
  const scenario = drillById(state.scenarioId);
  const step = scenario.steps[state.stepIndex];
  if (!step) return state;
  const action = step.actions.find((candidate) => candidate.id === actionId);
  if (!action) return state;
  const metrics = clampMetrics({
    deltaVMs: state.metrics.deltaVMs + (action.effects.deltaVMs ?? 0),
    thermalMarginC: state.metrics.thermalMarginC + (action.effects.thermalMarginC ?? 0),
    ekfConvergence: state.metrics.ekfConvergence + (action.effects.ekfConvergence ?? 0),
  });
  const stepIndex = state.stepIndex + 1;
  const status = stepIndex >= scenario.steps.length ? 'complete' : 'active';
  return {
    ...state,
    stepIndex,
    metrics,
    status,
    score: scoreDrill(metrics),
    log: [
      ...state.log,
      { step: state.stepIndex + 1, prompt: step.prompt, action: action.label, outcome: action.outcome, quality: action.quality },
    ],
  };
}

export function bestActionForStep(state: DrillState): DrillAction | null {
  const scenario = drillById(state.scenarioId);
  const step = scenario.steps[state.stepIndex];
  if (!step) return null;
  return step.actions.find((action) => action.quality === 'optimal') ?? null;
}
