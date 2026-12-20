import { describe, expect, it } from 'vitest';
import {
  DRILLS,
  applyDrillAction,
  bestActionForStep,
  drillGrade,
  drillById,
  scoreDrill,
  startDrill,
  type DrillState,
} from '../crisisDrills';

function play(id: (typeof DRILLS)[number]['id'], quality: 'optimal' | 'poor' | 'acceptable'): DrillState {
  let state = startDrill(id);
  while (state.status === 'active') {
    const step = drillById(state.scenarioId).steps[state.stepIndex];
    const action = step.actions.find((candidate) => candidate.quality === quality) ?? step.actions[0];
    state = applyDrillAction(state, action.id);
  }
  return state;
}

describe('flight-director crisis drills', () => {
  it('ships four playable drills with three decisions each', () => {
    expect(DRILLS).toHaveLength(4);
    expect(new Set(DRILLS.map((drill) => drill.id)).size).toBe(4);
    for (const drill of DRILLS) {
      expect(drill.steps).toHaveLength(3);
      for (const step of drill.steps) {
        expect(step.actions).toHaveLength(3);
        expect(step.actions.filter((action) => action.quality === 'optimal')).toHaveLength(1);
      }
    }
  });

  it('starts from the scenario initial state', () => {
    const state = startDrill('lox-rupture');
    expect(state.status).toBe('active');
    expect(state.metrics).toEqual(drillById('lox-rupture').initial);
    expect(state.log).toHaveLength(0);
    expect(bestActionForStep(state)?.quality).toBe('optimal');
  });

  it('scores the optimal path above the poor path for every drill', () => {
    for (const drill of DRILLS) {
      const good = play(drill.id, 'optimal');
      const bad = play(drill.id, 'poor');
      expect(good.status).toBe('complete');
      expect(bad.status).toBe('complete');
      expect(good.score).toBeGreaterThan(bad.score);
      expect(good.score).toBeGreaterThanOrEqual(60);
      expect(good.log).toHaveLength(3);
      expect(good.log.every((entry) => entry.quality === 'optimal')).toBe(true);
    }
  });

  it('clamps metrics and ignores unknown actions', () => {
    let state = startDrill('star-tracker');
    const before = state;
    state = applyDrillAction(state, 'not-a-real-action');
    expect(state).toBe(before);
    for (let k = 0; k < 3; k++) {
      const action = drillById(state.scenarioId).steps[state.stepIndex].actions[1];
      state = applyDrillAction(state, action.id);
    }
    expect(state.metrics.ekfConvergence).toBeGreaterThanOrEqual(0);
    expect(state.metrics.ekfConvergence).toBeLessThanOrEqual(100);
    expect(state.metrics.thermalMarginC).toBeGreaterThanOrEqual(-20);
    expect(state.metrics.thermalMarginC).toBeLessThanOrEqual(60);
    expect(state.metrics.deltaVMs).toBeGreaterThanOrEqual(0);
    expect(bestActionForStep(state)).toBeNull();
    expect(applyDrillAction(state, 'anything')).toBe(state);
  });

  it('is deterministic and grades the score', () => {
    const a = play('entry-corridor', 'optimal');
    const b = play('entry-corridor', 'optimal');
    expect(a).toEqual(b);
    expect(scoreDrill(a.metrics)).toBe(a.score);
    expect(drillGrade(a.score)).not.toHaveLength(0);
    expect(drillGrade(90)).toBe('MISSION CONTROL READY');
    expect(drillGrade(10)).toBe('NEEDS ANOTHER SIM');
  });
});
