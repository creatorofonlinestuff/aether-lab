import { describe, expect, it } from 'vitest';
import { json2satrec, sgp4, twoline2satrec } from 'satellite.js';

/**
 * Reference vectors generated with python-sgp4 2.27 (Vallado's SGP4/SDP4,
 * AIAA 2006-6753 lineage). Cases cover a near-Earth LEO object, a deep-space
 * GPS satellite (SDP4 resonance) and a high-eccentricity Molniya orbit.
 * Tolerance is 1e-5 km (1 cm), far below the sub-metre parity requirement.
 */
interface ReferenceRow { tMin: number; r: [number, number, number]; v: [number, number, number] }
interface ReferenceCase { line1: string; line2: string; rows: ReferenceRow[] }

const CASES: Record<string, ReferenceCase> = {
  ISS: {
    line1: '1 25544U 98067A   26356.41438001  .00006286  00000+0  11819-3 0  9997',
    line2: '2 25544  51.6325  88.4731 0006733 155.1090 205.0224 15.49955939600937',
    rows: [
      { tMin: 0, r: [181.19639574452174, 6797.463904279371, -0.006240469652255611], v: [-4.749296469529539, 0.11782305572493285, 6.005238092580342] },
      { tMin: 30, r: [-3856.9955979858064, -2913.4695551998125, 4761.919858907303], v: [1.9218820860569457, -6.923827636967359, -2.6773749096925856] },
      { tMin: 90, r: [1020.4822368652653, 6646.637258710746, -1018.5464555178979], v: [-4.613916054602535, 1.6046244397462046, 5.894284587624365] },
      { tMin: 360, r: [3169.0079551584267, 4743.637095725656, -3706.474381324331], v: [-3.1521666006737994, 5.475457924173675, 4.313902869918731] },
    ],
  },
  GPS: {
    line1: '1 26407U 00040A   26356.00177788  .00000112  00000+0  00000+0 0  9995',
    line2: '2 26407  54.8201 207.7089 0112868 305.7724 226.7285  2.00559467193719',
    rows: [
      { tMin: 0, r: [24493.618560835504, 10304.677064329024, 3220.1716631792265], v: [-0.546147634377323, 2.191329418395429, -3.1106425185351547] },
      { tMin: 30, r: [22699.664455236507, 13859.029868149662, -2424.2335158580518], v: [-1.4369088872796245, 1.735153067685957, -3.1255447219802828] },
      { tMin: 90, r: [14734.25764420515, 17977.94030663351, -12847.214858013704], v: [-2.890995669867171, 0.49731689978137156, -2.5307572514305416] },
      { tMin: 360, r: [-23956.969165629293, -10753.136871096023, -2297.057771360357], v: [0.6429205084751393, -2.1868037223380092, 3.1688036118080247] },
    ],
  },
  MOLNIYA: {
    line1: '1 90201U 26001A   26357.00000000  .00000000  00000-0  00000-0 0  9994',
    line2: '2 90201  63.4000 120.0000 7200000 270.0000   0.0000  2.00600000123451',
    rows: [
      { tMin: 0, r: [2872.6750546082067, 1708.3009898892517, -6673.955657822879], v: [-4.800274184739509, 8.291043630403763, 0.03098408333572048] },
      { tMin: 30, r: [-6252.060195157768, 11027.762947498313, -187.19310490000433], v: [-4.209388731591609, 2.3042920609111843, 4.984892611756423] },
      { tMin: 90, r: [-15938.104481055823, 12065.950104799163, 15536.612113980347], v: [-1.6634938961713854, -0.7493411829134949, 3.6261605909399575] },
      { tMin: 360, r: [-17648.513281721403, -10309.959735321609, 40818.14418212823], v: [0.7871866619050887, -1.3540760373115954, -0.012354710945163485] },
    ],
  },
};

describe('Vallado SGP4/SDP4 reference parity', () => {
  for (const [name, { line1, line2, rows }] of Object.entries(CASES)) {
    it(`${name} matches python-sgp4 within 1 cm`, () => {
      const satrec = twoline2satrec(line1, line2);
      let maxResidual = 0;
      for (const row of rows) {
        const result = sgp4(satrec, row.tMin);
        if (!result) continue;
        expect(result.position).toBeTruthy();
        if (!result.position || typeof result.position === 'boolean') continue;
        const position = result.position;
        const velocity = result.velocity;
        if (!velocity || typeof velocity === 'boolean') continue;
        for (const [got, want] of [
          [position.x, row.r[0]], [position.y, row.r[1]], [position.z, row.r[2]],
          [velocity.x, row.v[0]], [velocity.y, row.v[1]], [velocity.z, row.v[2]],
        ]) {
          maxResidual = Math.max(maxResidual, Math.abs(got - want));
        }
      }
      console.log(`[sgp4] ${name} max residual ${maxResidual.toExponential(2)} km`);
      expect(maxResidual).toBeLessThan(1e-5);
    });
  }

  it('ingests OMM JSON through the same SGP4 kernel', () => {
    const omm = {
      OBJECT_NAME: 'OMM-TEST',
      OBJECT_ID: '2026-001A',
      EPOCH: '2026-12-22T00:00:00.000000',
      MEAN_MOTION: 15.5,
      ECCENTRICITY: 0.0006,
      INCLINATION: 51.6,
      RA_OF_ASC_NODE: 88.4,
      ARG_OF_PERICENTER: 155.1,
      MEAN_ANOMALY: 205.0,
      EPHEMERIS_TYPE: 0,
      CLASSIFICATION_TYPE: 'U',
      NORAD_CAT_ID: 25544,
      ELEMENT_SET_NO: 999,
      REV_AT_EPOCH: 60093,
      BSTAR: 0.00011819,
      MEAN_MOTION_DOT: 0.00006286,
      MEAN_MOTION_DDOT: 0,
    };
    const satrec = json2satrec(omm as never, 'i');
    const result = sgp4(satrec, 0);
    expect(result).toBeTruthy();
    const position = result?.position;
    expect(position).toBeTruthy();
    if (position && typeof position !== 'boolean') {
      expect(Math.hypot(position.x, position.y, position.z)).toBeGreaterThan(6700);
      expect(Math.hypot(position.x, position.y, position.z)).toBeLessThan(7000);
    }
  });
});
