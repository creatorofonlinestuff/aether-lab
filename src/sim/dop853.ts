/**
 * Dormand-Prince 8(5,3) adaptive integrator (DOP853 tableau).
 *
 * Leaf module: it knows nothing about orbital dynamics. Callers supply the
 * right-hand side f(t, y). The CR3BP core composes this with its variational
 * equations and re-exports the public surface for backwards compatibility.
 */

/* eslint-disable no-loss-of-precision -- published DOP853 coefficients are consumed at f64 precision. */

export type Rhs = (t: number, y: number[]) => number[];

// ---------------------------------------------------------------------------
// Dormand-Prince 8(5,3) tableau - the classic DOP853 coefficients (Hairer,
// Norsett & Wanner). 12 stages produce the 8th-order solution; E5 is the
// embedded 5th-order error estimate used for adaptive step control.
// ---------------------------------------------------------------------------

const DOP_C: number[] = [
  0.0,
  0.526001519587677318785587544488e-1,
  0.789002279381515978178381316732e-1,
  0.118350341907227396726757197510,
  0.281649658092772603273242802490,
  0.333333333333333333333333333333,
  0.25,
  0.307692307692307692307692307692,
  0.651282051282051282051282051282,
  0.6,
  0.857142857142857142857142857142,
  1.0,
];

const DOP_A: number[][] = [
  [],
  [5.26001519587677318785587544488e-2],
  [1.97250569845378994544595329183e-2, 5.91751709536136983633785987549e-2],
  [2.95875854768068491816892993775e-2, 0, 8.87627564304205475450678981324e-2],
  [
    2.41365134159266685502369798665e-1,
    0,
    -8.84549479328286085344864962717e-1,
    9.24834003261792003115737966543e-1,
  ],
  [
    3.7037037037037037037037037037e-2,
    0,
    0,
    1.70828608729473871279604482173e-1,
    1.25467687566822425016691814123e-1,
  ],
  [
    3.7109375e-2,
    0,
    0,
    1.70252211019544039314978060272e-1,
    6.02165389804559606850219397283e-2,
    -1.7578125e-2,
  ],
  [
    3.70920001185047927108779319836e-2,
    0,
    0,
    1.70383925712239993810214054705e-1,
    1.07262030446373284651809199168e-1,
    -1.53194377486244017527936158236e-2,
    8.27378916381402288758473766002e-3,
  ],
  [
    6.24110958716075717114429577812e-1,
    0,
    0,
    -3.36089262944694129406857109825,
    -8.68219346841726006818189891453e-1,
    2.75920996994467083049415600797e1,
    2.01540675504778934086186788979e1,
    -4.34898841810699588477366255144e1,
  ],
  [
    4.77662536438264365890433908527e-1,
    0,
    0,
    -2.48811461997166764192642586468,
    -5.90290826836842996371446475743e-1,
    2.12300514481811942347288949897e1,
    1.52792336328824235832596922938e1,
    -3.32882109689848629194453265587e1,
    -2.03312017085086261358222928593e-2,
  ],
  [
    -9.3714243008598732571704021658e-1,
    0,
    0,
    5.18637242884406370830023853209,
    1.09143734899672957818500254654,
    -8.14978701074692612513997267357,
    -1.85200656599969598641566180701e1,
    2.27394870993505042818970056734e1,
    2.49360555267965238987089396762,
    -3.0467644718982195003823669022,
  ],
  [
    2.27331014751653820792359768449,
    0,
    0,
    -1.05344954667372501984066689879e1,
    -2.00087205822486249909675718444,
    -1.79589318631187989172765950534e1,
    2.79488845294199600508499808837e1,
    -2.85899827713502369474065508674,
    -8.87285693353062954433549289258,
    1.23605671757943030647266201528e1,
    6.43392746015763530355970484046e-1,
  ],
];

const DOP_B: number[] = [
  5.42937341165687622380535766363e-2,
  0,
  0,
  0,
  0,
  4.45031289275240888144113950566,
  1.89151789931450038304281599044,
  -5.8012039600105847814672114227,
  3.1116436695781989440891606237e-1,
  -1.52160949662516078556178806805e-1,
  2.01365400804030348374776537501e-1,
  4.47106157277725905176885569043e-2,
];

const DOP_E5: number[] = [
  0.1312004499419488073250102996e-1,
  0,
  0,
  0,
  0,
  -0.1225156446376204440720569753e1,
  -0.4957589496572501915214079952,
  0.1664377182454986536961530415e1,
  -0.350328848749973681688648729,
  0.3341791187130174790297318841,
  0.8192320648511571246570742613e-1,
  -0.2235530786388629525884427845e-1,
];

/** Stage consistency: c_i = sum_j a_ij. Exposed so tests guard the tableau. */
export function tableauRowSums(): { c: number[]; sums: number[] } {
  const sums = DOP_A.map((row) => row.reduce((total, value) => total + value, 0));
  return { c: DOP_C, sums };
}

export interface Dop853Attempt {
  y: number[];
  error: number;
  hNext: number;
}

/** One adaptive Dormand-Prince 8(5,3) step with scaled error control. */
export function dop853Step(rhs: Rhs, t: number, y: number[], h: number, tolerance = 1e-11): Dop853Attempt {
  const n = y.length;
  const k: number[][] = [];
  for (let stage = 0; stage < 12; stage++) {
    const yi = new Array<number>(n);
    const row = DOP_A[stage];
    for (let j = 0; j < n; j++) {
      let sum = 0;
      for (let s = 0; s < stage; s++) {
        const a = row[s];
        if (a !== 0) sum += a * k[s][j];
      }
      yi[j] = y[j] + h * sum;
    }
    k.push(rhs(t + DOP_C[stage] * h, yi));
  }
  const yNext = new Array<number>(n);
  let errorSq = 0;
  for (let j = 0; j < n; j++) {
    let sum = 0;
    let err = 0;
    for (let s = 0; s < 12; s++) {
      sum += DOP_B[s] * k[s][j];
      err += DOP_E5[s] * k[s][j];
    }
    yNext[j] = y[j] + h * sum;
    const scale = tolerance * (1 + Math.abs(y[j]));
    errorSq += ((h * err) / scale) ** 2;
  }
  const error = Math.sqrt(errorSq / n);
  const factor = error === 0 ? 10 : Math.min(10, Math.max(0.2, 0.9 * error ** -0.125));
  return { y: yNext, error, hNext: h * factor };
}

export interface IntegrationSample {
  t: number;
  y: number[];
}

export interface Dop853Options {
  tolerance?: number;
  maxStep?: number;
  minStep?: number;
  captureEvery?: number;
  initialStep?: number;
}

export interface Dop853Result {
  samples: IntegrationSample[];
  steps: number;
  rejected: number;
}

/** Adaptive 8th-order Dormand-Prince integration over [t0, t1] (either direction). */
export function integrateDop853(
  rhs: Rhs,
  y0: number[],
  t0: number,
  t1: number,
  options: Dop853Options = {},
): Dop853Result {
  const tolerance = options.tolerance ?? 1e-11;
  const span = Math.abs(t1 - t0);
  const direction = Math.sign(t1 - t0) || 1;
  const maxStep = options.maxStep ?? span / 40;
  const minStep = options.minStep ?? 1e-13;
  const captureEvery = options.captureEvery ?? 1;
  let t = t0;
  let y = y0.slice();
  let h = Math.min(options.initialStep ?? maxStep, span) * direction;
  const samples: IntegrationSample[] = [{ t, y: y.slice() }];
  let steps = 0;
  let rejected = 0;
  let accepted = 0;
  while ((t1 - t) * direction > 1e-15 && steps < 500000) {
    if ((t + h - t1) * direction > 0) h = t1 - t;
    const attempt = dop853Step(rhs, t, y, h, tolerance);
    steps++;
    if (attempt.error > 1 && Math.abs(h) > minStep) {
      rejected++;
      h = attempt.hNext;
      continue;
    }
    t += h;
    y = attempt.y;
    accepted++;
    if (accepted % captureEvery === 0 || (t1 - t) * direction <= 1e-15) samples.push({ t, y: y.slice() });
    h = attempt.hNext;
    if ((t1 - t) * direction < Math.abs(h)) h = t1 - t;
  }
  return { samples, steps, rejected };
}
