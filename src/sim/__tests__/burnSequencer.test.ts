import { describe, expect, it } from 'vitest';
import { executeDueCommands, formatMissionTime, parseBurnScript } from '../burnSequencer';
import { makeSat } from '../constellations';

describe('burn sequencer DSL', () => {
  it('parses the reference script and carries timestamps forward', () => {
    const { commands, errors } = parseBurnScript(
      'AT T+00:14:20 BURN PROGRADE 420.5 m/s; DEPLOY PAYLOAD; AT T+00:20:00 BURN NORMAL -120 m/s',
    );
    expect(errors).toEqual([]);
    expect(commands).toHaveLength(3);
    expect(commands[0]).toMatchObject({ at: 860, kind: 'burn', direction: 'prograde', dv: 420.5 });
    expect(commands[1]).toMatchObject({ at: 860, kind: 'deploy', payloadName: 'PAYLOAD' });
    expect(commands[2]).toMatchObject({ at: 1200, kind: 'burn', direction: 'normal', dv: -120 });
  });

  it('accepts HH:MM:SS and raw seconds', () => {
    const { commands } = parseBurnScript('AT T+01:02:03 BURN RETROGRADE 50 m/s\nAT T+45s BURN PROGRADE 10');
    expect(commands[0].at).toBe(3723);
    expect(commands[1].at).toBe(45);
  });

  it('rejects malformed statements with descriptive errors', () => {
    const { commands, errors } = parseBurnScript(
      'AT T+00:01:00 BURN SIDEWAYS 10 m/s; AT nonsense BURN PROGRADE 10; BURN PROGRADE -5 m/s',
    );
    expect(commands).toHaveLength(0);
    expect(errors).toHaveLength(3);
  });

  it('formats mission time', () => {
    expect(formatMissionTime(3723)).toBe('T+01:02:03');
    expect(formatMissionTime(0)).toBe('T+00:00:00');
  });
});

describe('maneuver execution', () => {
  it('raises the semimajor axis on a prograde burn', () => {
    const sat = makeSat('TEST', { a: 6778, e: 0.001, i: 0.5, raan: 0, argp: 0, M: 0, epoch: 0 }, 'transfer', '#fff');
    const { commands } = parseBurnScript('AT T+00:00:10 BURN PROGRADE 420.5 m/s', 1);
    const before = sat.orbit.a;
    executeDueCommands(commands, {
      time: 10,
      sats: [sat],
      selectedId: sat.id,
      deploy: () => undefined,
      log: () => undefined,
    });
    expect(sat.orbit.a).toBeGreaterThan(before + 300);
    expect(commands[0].executed).toBe(true);
  });

  it('changes inclination on a normal burn', () => {
    const sat = makeSat('TEST', { a: 6778, e: 0.001, i: 0.5, raan: 0.2, argp: 0, M: 1, epoch: 0 }, 'transfer', '#fff');
    const { commands } = parseBurnScript('AT T+00:00:05 BURN NORMAL 250 m/s', 1);
    executeDueCommands(commands, {
      time: 5,
      sats: [sat],
      selectedId: sat.id,
      deploy: () => undefined,
      log: () => undefined,
    });
    expect(sat.orbit.i).not.toBeCloseTo(0.5, 3);
  });

  it('deploys a payload through the world callback', () => {
    const sat = makeSat('TEST', { a: 6778, e: 0.001, i: 0.5, raan: 0, argp: 0, M: 0, epoch: 0 }, 'transfer', '#fff');
    const deployed: string[] = [];
    const { commands } = parseBurnScript('AT T+00:00:20 DEPLOY PAYLOAD "AETHER-1"', 1);
    executeDueCommands(commands, {
      time: 25,
      sats: [sat],
      selectedId: sat.id,
      deploy: (_parent, name) => deployed.push(name),
      log: () => undefined,
    });
    expect(deployed).toEqual(['AETHER-1']);
  });
});
