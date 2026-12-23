/**
 * Self-contained Vallado SGP4/SDP4 propagator.
 *
 * Implements the 2006 Vallado–Crawford–Hujsak–Kelso formulation
 * (AIAA 2006-6753, "Revisiting Spacetrack Report #3"): near-Earth SGP4 for
 * periods under 225 minutes and SDP4 (lunar–solar periodics plus 12 h / 24 h
 * geopotential resonance) for deep-space orbits.
 *
 * The kernel is a faithful TypeScript port of the MIT-licensed satellite.js
 * implementation of the same reference algorithm, kept in-repo so that the
 * TypeScript, Rust, Go and Python runtimes can each be tested against the same
 * shared vector fixture (`shared/sgp4-vectors.json`). Units follow the
 * reference: position km, velocity km/s, angles rad, mean motion rad/min.
 */

const PI = Math.PI;
const TWO_PI = 2 * PI;
const DEG2RAD = PI / 180;

const MU = 398600.8; // km^3 / s^2
const EARTH_RADIUS = 6378.135; // km
const XKE = 60 / Math.sqrt((EARTH_RADIUS * EARTH_RADIUS * EARTH_RADIUS) / MU);
const VKM_PER_SEC = (EARTH_RADIUS * XKE) / 60;
const TUMIN = 1 / XKE;
const J2 = 0.001082616;
const J3 = -0.00000253881;
const J4 = -0.00000165597;
const J3OJ2 = J3 / J2;
const X2O3 = 2 / 3;
const XPDOTP = 1440 / TWO_PI;

export interface Sgp4Vec3 {
  x: number;
  y: number;
  z: number;
}

export interface Sgp4Result {
  position: Sgp4Vec3;
  velocity: Sgp4Vec3;
}

/** Full SGP4/SDP4 state record, mirroring the Vallado `elsetrec`. */
export interface Sgp4Record {
  error: number;
  bstar: number;
  ecco: number;
  argpo: number;
  inclo: number;
  mo: number;
  no: number;
  nodeo: number;
  epochDays1950: number;
  // near-earth
  isimp: number;
  method: 'n' | 'd';
  aycof: number;
  con41: number;
  cc1: number;
  cc4: number;
  cc5: number;
  d2: number;
  d3: number;
  d4: number;
  delmo: number;
  eta: number;
  argpdot: number;
  omgcof: number;
  sinmao: number;
  t: number;
  t2cof: number;
  t3cof: number;
  t4cof: number;
  t5cof: number;
  x1mth2: number;
  x7thm1: number;
  mdot: number;
  nodedot: number;
  xlcof: number;
  xmcof: number;
  nodecf: number;
  // deep space
  irez: number;
  d2201: number;
  d2211: number;
  d3210: number;
  d3222: number;
  d4410: number;
  d4422: number;
  d5220: number;
  d5232: number;
  d5421: number;
  d5433: number;
  dedt: number;
  del1: number;
  del2: number;
  del3: number;
  didt: number;
  dmdt: number;
  dnodt: number;
  domdt: number;
  e3: number;
  ee2: number;
  peo: number;
  pgho: number;
  pho: number;
  pinco: number;
  plo: number;
  se2: number;
  se3: number;
  sgh2: number;
  sgh3: number;
  sgh4: number;
  sh2: number;
  sh3: number;
  si2: number;
  si3: number;
  sl2: number;
  sl3: number;
  sl4: number;
  gsto: number;
  xfact: number;
  xgh2: number;
  xgh3: number;
  xgh4: number;
  xh2: number;
  xh3: number;
  xi2: number;
  xi3: number;
  xl2: number;
  xl3: number;
  xl4: number;
  xlamo: number;
  zmol: number;
  zmos: number;
  atime: number;
  xli: number;
  xni: number;
}

function days2mdhms(year: number, days: number): { mon: number; day: number; hr: number; minute: number; sec: number } {
  const lmonth = [31, year % 4 === 0 ? 29 : 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31];
  const dayofyr = Math.floor(days);
  let i = 1;
  let inttemp = 0;
  while (dayofyr > inttemp + lmonth[i - 1] && i < 12) {
    inttemp += lmonth[i - 1];
    i += 1;
  }
  const mon = i;
  const day = dayofyr - inttemp;
  let temp = (days - dayofyr) * 24;
  const hr = Math.floor(temp);
  temp = (temp - hr) * 60;
  const minute = Math.floor(temp);
  const sec = (temp - minute) * 60;
  return { mon, day, hr, minute, sec };
}

function jday(year: number, mon: number, day: number, hr: number, minute: number, sec: number): number {
  return (
    367 * year
    - Math.floor(7 * (year + Math.floor((mon + 9) / 12)) * 0.25)
    + Math.floor((275 * mon) / 9)
    + day
    + 1721013.5
    + ((sec / 60 + minute) / 60 + hr) / 24
  );
}

function gstime(jdut1: number): number {
  const tut1 = (jdut1 - 2451545.0) / 36525.0;
  let temp =
    -6.2e-6 * tut1 * tut1 * tut1
    + 0.093104 * tut1 * tut1
    + (876600.0 * 3600 + 8640184.812866) * tut1
    + 67310.54841;
  temp = ((temp * DEG2RAD) / 240) % TWO_PI;
  if (temp < 0) temp += TWO_PI;
  return temp;
}

/** Convert a TLE pair into an initialized SGP4 record. */
export function twoline2satrec(line1: string, line2: string): Sgp4Record {
  const epochyr = parseInt(line1.substring(18, 20), 10);
  const epochdays = parseFloat(line1.substring(20, 32));
  const bstar = parseFloat(`${line1.substring(53, 54)}.${line1.substring(54, 59)}E${line1.substring(59, 61)}`);
  const inclo = parseFloat(line2.substring(8, 16)) * DEG2RAD;
  const nodeo = parseFloat(line2.substring(17, 25)) * DEG2RAD;
  const ecco = parseFloat(`.${line2.substring(26, 33).replace(/\s/g, '0')}`);
  const argpo = parseFloat(line2.substring(34, 42)) * DEG2RAD;
  const mo = parseFloat(line2.substring(43, 51)) * DEG2RAD;
  const no = parseFloat(line2.substring(52, 63)) / XPDOTP;
  const year = epochyr < 57 ? epochyr + 2000 : epochyr + 1900;
  const { mon, day, hr, minute, sec } = days2mdhms(year, epochdays);
  const jdsatepoch = jday(year, mon, day, hr, minute, sec);
  const record: Sgp4Record = {
    error: 0,
    bstar,
    ecco,
    argpo,
    inclo,
    mo,
    no,
    nodeo,
    epochDays1950: jdsatepoch - 2433281.5,
  } as Sgp4Record;
  sgp4init(record);
  return record;
}

function initl(record: Sgp4Record): {
  no: number;
  ao: number;
  con41: number;
  con42: number;
  cosio: number;
  cosio2: number;
  eccsq: number;
  omeosq: number;
  posq: number;
  rp: number;
  rteosq: number;
  sinio: number;
  gsto: number;
} {
  const ecco = record.ecco;
  const inclo = record.inclo;
  let no = record.no;
  const eccsq = ecco * ecco;
  const omeosq = 1 - eccsq;
  const rteosq = Math.sqrt(omeosq);
  const cosio = Math.cos(inclo);
  const cosio2 = cosio * cosio;
  const ak = Math.pow(XKE / no, X2O3);
  const d1 = (0.75 * J2 * (3 * cosio2 - 1)) / (rteosq * omeosq);
  let del = d1 / (ak * ak);
  const adel = ak * (1 - del * del - del * (1 / 3 + (134 * del * del) / 81));
  del = d1 / (adel * adel);
  no /= 1 + del;
  const ao = Math.pow(XKE / no, X2O3);
  const sinio = Math.sin(inclo);
  const po = ao * omeosq;
  const con42 = 1 - 5 * cosio2;
  const con41 = -con42 - cosio2 - cosio2;
  const posq = po * po;
  const rp = ao * (1 - ecco);
  const gsto = gstime(record.epochDays1950 + 2433281.5);
  return { no, ao, con41, con42, cosio, cosio2, eccsq, omeosq, posq, rp, rteosq, sinio, gsto };
}

function dscom(record: Sgp4Record): {
  snodm: number;
  cnodm: number;
  sinim: number;
  cosim: number;
  sinomm: number;
  cosomm: number;
  em: number;
  emsq: number;
  s1: number;
  s2: number;
  s3: number;
  s4: number;
  s5: number;
  ss1: number;
  ss2: number;
  ss3: number;
  ss4: number;
  ss5: number;
  sz1: number;
  sz3: number;
  sz11: number;
  sz13: number;
  sz21: number;
  sz23: number;
  sz31: number;
  sz33: number;
  nm: number;
  z1: number;
  z3: number;
  z11: number;
  z13: number;
  z21: number;
  z23: number;
  z31: number;
  z33: number;
} {
  const zes = 0.01675;
  const zel = 0.0549;
  const c1ss = 2.9864797e-6;
  const c1l = 4.7968065e-7;
  const zsinis = 0.39785416;
  const zcosis = 0.91744867;
  const zcosgs = 0.1945905;
  const zsings = -0.98088458;

  const nm = record.no;
  const em = record.ecco;
  const snodm = Math.sin(record.nodeo);
  const cnodm = Math.cos(record.nodeo);
  const sinomm = Math.sin(record.argpo);
  const cosomm = Math.cos(record.argpo);
  const sinim = Math.sin(record.inclo);
  const cosim = Math.cos(record.inclo);
  const emsq = em * em;
  const betasq = 1 - emsq;
  const rtemsq = Math.sqrt(betasq);

  record.peo = 0;
  record.pinco = 0;
  record.plo = 0;
  record.pgho = 0;
  record.pho = 0;

  const day = record.epochDays1950 + 18261.5 + record.t / 1440;
  const xnodce = (4.523602 - 9.2422029e-4 * day) % TWO_PI;
  const stem = Math.sin(xnodce);
  const ctem = Math.cos(xnodce);
  const zcosil = 0.91375164 - 0.03568096 * ctem;
  const zsinil = Math.sqrt(1 - zcosil * zcosil);
  const zsinhl = (0.089683511 * stem) / zsinil;
  const zcoshl = Math.sqrt(1 - zsinhl * zsinhl);
  const gam = 5.8351514 + 0.001944368 * day;
  let zx = (0.39785416 * stem) / zsinil;
  const zy = zcoshl * ctem + 0.91744867 * zsinhl * stem;
  zx = Math.atan2(zx, zy);
  zx += gam - xnodce;
  const zcosgl = Math.cos(zx);
  const zsingl = Math.sin(zx);

  let zcosg = zcosgs;
  let zsing = zsings;
  let zcosi = zcosis;
  let zsini = zsinis;
  let zcosh = cnodm;
  let zsinh = snodm;
  let cc = c1ss;
  const xnoi = 1 / nm;

  let a1 = 0;
  let a3 = 0;
  let a7 = 0;
  let a8 = 0;
  let a9 = 0;
  let a10 = 0;
  let a2 = 0;
  let a4 = 0;
  let a5 = 0;
  let a6 = 0;
  let x1 = 0;
  let x2 = 0;
  let x3 = 0;
  let x4 = 0;
  let x5 = 0;
  let x6 = 0;
  let x7 = 0;
  let x8 = 0;
  let z31 = 0;
  let z32 = 0;
  let z33 = 0;
  let z1 = 0;
  let z2 = 0;
  let z3 = 0;
  let z11 = 0;
  let z12 = 0;
  let z13 = 0;
  let z21 = 0;
  let z22 = 0;
  let z23 = 0;
  let s1 = 0;
  let s2 = 0;
  let s3 = 0;
  let s4 = 0;
  let s5 = 0;
  let s6 = 0;
  let s7 = 0;
  let ss1 = 0;
  let ss2 = 0;
  let ss3 = 0;
  let ss4 = 0;
  let ss5 = 0;
  let ss6 = 0;
  let ss7 = 0;
  let sz1 = 0;
  let sz2 = 0;
  let sz3 = 0;
  let sz11 = 0;
  let sz12 = 0;
  let sz13 = 0;
  let sz21 = 0;
  let sz22 = 0;
  let sz23 = 0;
  let sz31 = 0;
  let sz32 = 0;
  let sz33 = 0;

  for (let lsflg = 1; lsflg <= 2; lsflg += 1) {
    a1 = zcosg * zcosh + zsing * zcosi * zsinh;
    a3 = -zsing * zcosh + zcosg * zcosi * zsinh;
    a7 = -zcosg * zsinh + zsing * zcosi * zcosh;
    a8 = zsing * zsini;
    a9 = zsing * zsinh + zcosg * zcosi * zcosh;
    a10 = zcosg * zsini;
    a2 = cosim * a7 + sinim * a8;
    a4 = cosim * a9 + sinim * a10;
    a5 = -sinim * a7 + cosim * a8;
    a6 = -sinim * a9 + cosim * a10;
    x1 = a1 * cosomm + a2 * sinomm;
    x2 = a3 * cosomm + a4 * sinomm;
    x3 = -a1 * sinomm + a2 * cosomm;
    x4 = -a3 * sinomm + a4 * cosomm;
    x5 = a5 * sinomm;
    x6 = a6 * sinomm;
    x7 = a5 * cosomm;
    x8 = a6 * cosomm;
    z31 = 12 * x1 * x1 - 3 * x3 * x3;
    z32 = 24 * x1 * x2 - 6 * x3 * x4;
    z33 = 12 * x2 * x2 - 3 * x4 * x4;
    z1 = 3 * (a1 * a1 + a2 * a2) + z31 * emsq;
    z2 = 6 * (a1 * a3 + a2 * a4) + z32 * emsq;
    z3 = 3 * (a3 * a3 + a4 * a4) + z33 * emsq;
    z11 = -6 * a1 * a5 + emsq * (-24 * x1 * x7 - 6 * x3 * x5);
    z12 = -6 * (a1 * a6 + a3 * a5) + emsq * (-24 * (x2 * x7 + x1 * x8) + -6 * (x3 * x6 + x4 * x5));
    z13 = -6 * a3 * a6 + emsq * (-24 * x2 * x8 - 6 * x4 * x6);
    z21 = 6 * a2 * a5 + emsq * (24 * x1 * x5 - 6 * x3 * x7);
    z22 = 6 * (a4 * a5 + a2 * a6) + emsq * (24 * (x2 * x5 + x1 * x6) - 6 * (x4 * x7 + x3 * x8));
    z23 = 6 * a4 * a6 + emsq * (24 * x2 * x6 - 6 * x4 * x8);
    z1 = z1 + z1 + betasq * z31;
    z2 = z2 + z2 + betasq * z32;
    z3 = z3 + z3 + betasq * z33;
    s3 = cc * xnoi;
    s2 = (-0.5 * s3) / rtemsq;
    s4 = s3 * rtemsq;
    s1 = -15 * em * s4;
    s5 = x1 * x3 + x2 * x4;
    s6 = x2 * x3 + x1 * x4;
    s7 = x2 * x4 - x1 * x3;
    if (lsflg === 1) {
      ss1 = s1;
      ss2 = s2;
      ss3 = s3;
      ss4 = s4;
      ss5 = s5;
      ss6 = s6;
      ss7 = s7;
      sz1 = z1;
      sz2 = z2;
      sz3 = z3;
      sz11 = z11;
      sz12 = z12;
      sz13 = z13;
      sz21 = z21;
      sz22 = z22;
      sz23 = z23;
      sz31 = z31;
      sz32 = z32;
      sz33 = z33;
      zcosg = zcosgl;
      zsing = zsingl;
      zcosi = zcosil;
      zsini = zsinil;
      zcosh = zcoshl * cnodm + zsinhl * snodm;
      zsinh = snodm * zcoshl - cnodm * zsinhl;
      cc = c1l;
    }
  }
  record.zmol = (4.7199672 + (0.2299715 * day - gam)) % TWO_PI;
  record.zmos = (6.2565837 + 0.017201977 * day) % TWO_PI;

  record.se2 = 2 * ss1 * ss6;
  record.se3 = 2 * ss1 * ss7;
  record.si2 = 2 * ss2 * sz12;
  record.si3 = 2 * ss2 * (sz13 - sz11);
  record.sl2 = -2 * ss3 * sz2;
  record.sl3 = -2 * ss3 * (sz3 - sz1);
  record.sl4 = -2 * ss3 * (-21 - 9 * emsq) * zes;
  record.sgh2 = 2 * ss4 * sz32;
  record.sgh3 = 2 * ss4 * (sz33 - sz31);
  record.sgh4 = -18 * ss4 * zes;
  record.sh2 = -2 * ss2 * sz22;
  record.sh3 = -2 * ss2 * (sz23 - sz21);
  record.ee2 = 2 * s1 * s6;
  record.e3 = 2 * s1 * s7;
  record.xi2 = 2 * s2 * z12;
  record.xi3 = 2 * s2 * (z13 - z11);
  record.xl2 = -2 * s3 * z2;
  record.xl3 = -2 * s3 * (z3 - z1);
  record.xl4 = -2 * s3 * (-21 - 9 * emsq) * zel;
  record.xgh2 = 2 * s4 * z32;
  record.xgh3 = 2 * s4 * (z33 - z31);
  record.xgh4 = -18 * s4 * zel;
  record.xh2 = -2 * s2 * z22;
  record.xh3 = -2 * s2 * (z23 - z21);

  return {
    snodm, cnodm, sinim, cosim, sinomm, cosomm, em, emsq,
    s1, s2, s3, s4, s5, ss1, ss2, ss3, ss4, ss5,
    sz1, sz3, sz11, sz13, sz21, sz23, sz31, sz33,
    nm, z1, z3, z11, z13, z21, z23, z31, z33,
  };
}

function dpper(
  record: Sgp4Record,
  init: 'y' | 'n',
  ep: number,
  inclp: number,
  nodep: number,
  argpp: number,
  mp: number,
): { ep: number; inclp: number; nodep: number; argpp: number; mp: number } {
  const zns = 1.19459e-5;
  const zes = 0.01675;
  const znl = 1.5835218e-4;
  const zel = 0.0549;

  let zm = record.zmos + zns * record.t;
  if (init === 'y') zm = record.zmos;
  let zf = zm + 2 * zes * Math.sin(zm);
  let sinzf = Math.sin(zf);
  let f2 = 0.5 * sinzf * sinzf - 0.25;
  let f3 = -0.5 * sinzf * Math.cos(zf);
  const ses = record.se2 * f2 + record.se3 * f3;
  const sis = record.si2 * f2 + record.si3 * f3;
  const sls = record.sl2 * f2 + record.sl3 * f3 + record.sl4 * sinzf;
  const sghs = record.sgh2 * f2 + record.sgh3 * f3 + record.sgh4 * sinzf;
  const shs = record.sh2 * f2 + record.sh3 * f3;
  zm = record.zmol + znl * record.t;
  if (init === 'y') zm = record.zmol;
  zf = zm + 2 * zel * Math.sin(zm);
  sinzf = Math.sin(zf);
  f2 = 0.5 * sinzf * sinzf - 0.25;
  f3 = -0.5 * sinzf * Math.cos(zf);
  const sel = record.ee2 * f2 + record.e3 * f3;
  const sil = record.xi2 * f2 + record.xi3 * f3;
  const sll = record.xl2 * f2 + record.xl3 * f3 + record.xl4 * sinzf;
  const sghl = record.xgh2 * f2 + record.xgh3 * f3 + record.xgh4 * sinzf;
  const shll = record.xh2 * f2 + record.xh3 * f3;
  let pe = ses + sel;
  let pinc = sis + sil;
  let pl = sls + sll;
  let pgh = sghs + sghl;
  let ph = shs + shll;

  if (init === 'n') {
    pe -= record.peo;
    pinc -= record.pinco;
    pl -= record.plo;
    pgh -= record.pgho;
    ph -= record.pho;
    inclp += pinc;
    ep += pe;
    const sinip = Math.sin(inclp);
    const cosip = Math.cos(inclp);
    if (inclp >= 0.2) {
      ph /= sinip;
      pgh -= cosip * ph;
      argpp += pgh;
      nodep += ph;
      mp += pl;
    } else {
      const sinop = Math.sin(nodep);
      const cosop = Math.cos(nodep);
      let alfdp = sinip * sinop;
      let betdp = sinip * cosop;
      const dalf = ph * cosop + pinc * cosip * sinop;
      const dbet = -ph * sinop + pinc * cosip * cosop;
      alfdp += dalf;
      betdp += dbet;
      nodep %= TWO_PI;
      let xls = mp + argpp + cosip * nodep;
      const dls = pl + pgh - pinc * nodep * sinip;
      xls += dls;
      const xnoh = nodep;
      nodep = Math.atan2(alfdp, betdp);
      if (Math.abs(xnoh - nodep) > PI) {
        if (nodep < xnoh) nodep += TWO_PI;
        else nodep -= TWO_PI;
      }
      mp += pl;
      argpp = xls - mp - cosip * nodep;
    }
  }
  return { ep, inclp, nodep, argpp, mp };
}

function dsinit(record: Sgp4Record, deep: ReturnType<typeof dscom>, eccsq: number, xpidot: number): void {
  const cosim = deep.cosim;
  const sinim = deep.sinim;
  const emsq = deep.emsq;
  const argpo = record.argpo;
  const s1 = deep.s1;
  const s2 = deep.s2;
  const s3 = deep.s3;
  const s4 = deep.s4;
  const s5 = deep.s5;
  const ss1 = deep.ss1;
  const ss2 = deep.ss2;
  const ss3 = deep.ss3;
  const ss4 = deep.ss4;
  const ss5 = deep.ss5;
  const sz1 = deep.sz1;
  const sz3 = deep.sz3;
  const sz11 = deep.sz11;
  const sz13 = deep.sz13;
  const sz21 = deep.sz21;
  const sz23 = deep.sz23;
  const sz31 = deep.sz31;
  const sz33 = deep.sz33;
  const tc = 0;
  const gsto = record.gsto;
  const mo = record.mo;
  const mdot = record.mdot;
  const no = record.no;
  const nodeo = record.nodeo;
  const nodedot = record.nodedot;
  const z1 = deep.z1;
  const z3 = deep.z3;
  const z11 = deep.z11;
  const z13 = deep.z13;
  const z21 = deep.z21;
  const z23 = deep.z23;
  const z31 = deep.z31;
  const z33 = deep.z33;
  const ecco = record.ecco;

  let em = deep.em;
  let argpm = 0;
  let inclm = record.inclo;
  let mm = 0;
  let nm = deep.nm;
  let nodem = 0;

  const q22 = 1.7891679e-6;
  const q31 = 2.1460748e-6;
  const q33 = 2.2123015e-7;
  const root22 = 1.7891679e-6;
  const root44 = 7.3636953e-9;
  const root54 = 2.1765803e-9;
  const rptim = 4.37526908801129966e-3;
  const root32 = 3.7393792e-7;
  const root52 = 1.1428639e-7;
  const znl = 1.5835218e-4;
  const zns = 1.19459e-5;

  record.irez = 0;
  if (nm < 0.0052359877 && nm > 0.0034906585) record.irez = 1;
  if (nm >= 8.26e-3 && nm <= 9.24e-3 && em >= 0.5) record.irez = 2;

  const ses = ss1 * zns * ss5;
  const sis = ss2 * zns * (sz11 + sz13);
  const sls = -zns * ss3 * (sz1 + sz3 - 14 - 6 * emsq);
  let sghs = ss4 * zns * (sz31 + sz33 - 6);
  let shs = -zns * ss2 * (sz21 + sz23);
  if (inclm < 5.2359877e-2 || inclm > PI - 5.2359877e-2) shs = 0;
  if (sinim !== 0) shs /= sinim;
  const sgs = sghs - cosim * shs;

  record.dedt = ses + s1 * znl * s5;
  record.didt = sis + s2 * znl * (z11 + z13);
  record.dmdt = sls - znl * s3 * (z1 + z3 - 14 - 6 * emsq);
  const sghl = s4 * znl * (z31 + z33 - 6);
  let shll = -znl * s2 * (z21 + z23);
  if (inclm < 5.2359877e-2 || inclm > PI - 5.2359877e-2) shll = 0;
  record.domdt = sgs + sghl;
  record.dnodt = shs;
  if (sinim !== 0) {
    record.domdt -= (cosim / sinim) * shll;
    record.dnodt += shll / sinim;
  }

  const theta = (gsto + tc * rptim) % TWO_PI;
  em += record.dedt * record.t;
  inclm += record.didt * record.t;
  argpm += record.domdt * record.t;
  nodem += record.dnodt * record.t;
  mm += record.dmdt * record.t;

  if (record.irez !== 0) {
    const aonv = Math.pow(nm / XKE, X2O3);
    if (record.irez === 2) {
      let cosisq = cosim * cosim;
      const emo = em;
      em = ecco;
      const emsqLocal = eccsq;
      const eoc = em * emsqLocal;
      let g201 = -0.306 - (em - 0.64) * 0.44;
      let g211 = 0;
      let g310 = 0;
      let g322 = 0;
      let g410 = 0;
      let g422 = 0;
      let g520 = 0;
      let g521 = 0;
      let g532 = 0;
      let g533 = 0;
      if (em <= 0.65) {
        g211 = 3.616 - 13.247 * em + 16.29 * emsqLocal;
        g310 = -19.302 + 117.39 * em - 228.419 * emsqLocal + 156.591 * eoc;
        g322 = -18.9068 + 109.7927 * em - 214.6334 * emsqLocal + 146.5816 * eoc;
        g410 = -41.122 + 242.694 * em - 471.094 * emsqLocal + 313.953 * eoc;
        g422 = -146.407 + 841.88 * em - 1629.014 * emsqLocal + 1083.435 * eoc;
        g520 = -532.114 + 3017.977 * em - 5740.032 * emsqLocal + 3708.276 * eoc;
      } else {
        g211 = -72.099 + 331.819 * em - 508.738 * emsqLocal + 266.724 * eoc;
        g310 = -346.844 + 1582.851 * em - 2415.925 * emsqLocal + 1246.113 * eoc;
        g322 = -342.585 + 1554.908 * em - 2366.899 * emsqLocal + 1215.972 * eoc;
        g410 = -1052.797 + 4758.686 * em - 7193.992 * emsqLocal + 3651.957 * eoc;
        g422 = -3581.69 + 16178.11 * em - 24462.77 * emsqLocal + 12422.52 * eoc;
        if (em > 0.715) g520 = -5149.66 + 29936.92 * em - 54087.36 * emsqLocal + 31324.56 * eoc;
        else g520 = 1464.74 - 4664.75 * em + 3763.64 * emsqLocal;
      }
      if (em < 0.7) {
        g533 = -919.2277 + 4988.61 * em - 9064.77 * emsqLocal + 5542.21 * eoc;
        g521 = -822.71072 + 4568.6173 * em - 8491.4146 * emsqLocal + 5337.524 * eoc;
        g532 = -853.666 + 4690.25 * em - 8624.77 * emsqLocal + 5341.4 * eoc;
      } else {
        g533 = -37995.78 + 161616.52 * em - 229838.2 * emsqLocal + 109377.94 * eoc;
        g521 = -51752.104 + 218913.95 * em - 309468.16 * emsqLocal + 146349.42 * eoc;
        g532 = -40023.88 + 170470.89 * em - 242699.48 * emsqLocal + 115605.82 * eoc;
      }
      const sini2 = sinim * sinim;
      const f220 = 0.75 * (1 + 2 * cosim + cosisq);
      const f221 = 1.5 * sini2;
      const f321 = 1.875 * sinim * (1 - 2 * cosim - 3 * cosisq);
      const f322 = -1.875 * sinim * (1 + 2 * cosim - 3 * cosisq);
      const f441 = 35 * sini2 * f220;
      const f442 = 39.375 * sini2 * sini2;
      const f522 = 9.84375 * sinim * (sini2 * (1 - 2 * cosim - 5 * cosisq) + 0.33333333 * (-2 + 4 * cosim + 6 * cosisq));
      const f523 = sinim * (4.92187512 * sini2 * (-2 - 4 * cosim + 10 * cosisq) + 6.56250012 * (1 + 2 * cosim - 3 * cosisq));
      const f542 = 29.53125 * sinim * (2 - 8 * cosim + cosisq * (-12 + 8 * cosim + 10 * cosisq));
      const f543 = 29.53125 * sinim * (-2 - 8 * cosim + cosisq * (12 + 8 * cosim - 10 * cosisq));
      const xno2 = nm * nm;
      const ainv2 = aonv * aonv;
      let temp1 = 3 * xno2 * ainv2;
      let temp = temp1 * root22;
      record.d2201 = temp * f220 * g201;
      record.d2211 = temp * f221 * g211;
      temp1 *= aonv;
      temp = temp1 * root32;
      record.d3210 = temp * f321 * g310;
      record.d3222 = temp * f322 * g322;
      temp1 *= aonv;
      temp = 2 * temp1 * root44;
      record.d4410 = temp * f441 * g410;
      record.d4422 = temp * f442 * g422;
      temp1 *= aonv;
      temp = temp1 * root52;
      record.d5220 = temp * f522 * g520;
      record.d5232 = temp * f523 * g532;
      temp = 2 * temp1 * root54;
      record.d5421 = temp * f542 * g521;
      record.d5433 = temp * f543 * g533;
      record.xlamo = (mo + nodeo + nodeo - (theta + theta)) % TWO_PI;
      record.xfact = mdot + record.dmdt + 2 * (nodedot + record.dnodt - rptim) - no;
      em = emo;
    }
    if (record.irez === 1) {
      const g200 = 1 + emsq * (-2.5 + 0.8125 * emsq);
      const g310 = 1 + 2 * emsq;
      const g300 = 1 + emsq * (-6 + 6.60937 * emsq);
      const f220 = 0.75 * (1 + cosim) * (1 + cosim);
      const f311 = 0.9375 * sinim * sinim * (1 + 3 * cosim) - 0.75 * (1 + cosim);
      let f330 = 1 + cosim;
      f330 *= 1.875 * f330 * f330;
      record.del1 = 3 * nm * nm * aonv * aonv;
      record.del2 = 2 * record.del1 * f220 * g200 * q22;
      record.del3 = 3 * record.del1 * f330 * g300 * q33 * aonv;
      record.del1 = record.del1 * f311 * g310 * q31 * aonv;
      record.xlamo = (mo + nodeo + argpo - theta) % TWO_PI;
      record.xfact = mdot + xpidot + record.dmdt + record.domdt + record.dnodt - (no + rptim);
    }
    record.xli = record.xlamo;
    record.xni = no;
    record.atime = 0;
  }
}

function dspace(record: Sgp4Record, em: number, argpm: number, inclm: number, mm: number, nodem: number, nm: number): {
  em: number; argpm: number; inclm: number; mm: number; nodem: number; nm: number;
} {
  const fasx2 = 0.13130908;
  const fasx4 = 2.8843198;
  const fasx6 = 0.37448087;
  const g22 = 5.7686396;
  const g32 = 0.95240898;
  const g44 = 1.8014998;
  const g52 = 1.050833;
  const g54 = 4.4108898;
  const rptim = 4.37526908801129966e-3;
  const stepp = 720;
  const stepn = -720;
  const step2 = 259200;
  let dndt = 0;
  let ft = 0;
  let xndt = 0;
  let xldot = 0;
  let xnddt = 0;

  const theta = (record.gsto + record.t * rptim) % TWO_PI;
  em += record.dedt * record.t;
  inclm += record.didt * record.t;
  argpm += record.domdt * record.t;
  nodem += record.dnodt * record.t;
  mm += record.dmdt * record.t;

  if (record.irez !== 0) {
    if (record.atime === 0 || record.t * record.atime <= 0 || Math.abs(record.t) < Math.abs(record.atime)) {
      record.atime = 0;
      record.xni = record.no;
      record.xli = record.xlamo;
    }
    const delt = record.t > 0 ? stepp : stepn;
    let iretn = 381;
    while (iretn === 381) {
      if (record.irez !== 2) {
        xndt =
          record.del1 * Math.sin(record.xli - fasx2)
          + record.del2 * Math.sin(2 * (record.xli - fasx4))
          + record.del3 * Math.sin(3 * (record.xli - fasx6));
        xldot = record.xni + record.xfact;
        xnddt =
          record.del1 * Math.cos(record.xli - fasx2)
          + 2 * record.del2 * Math.cos(2 * (record.xli - fasx4))
          + 3 * record.del3 * Math.cos(3 * (record.xli - fasx6));
        xnddt *= xldot;
      } else {
        const xomi = record.argpo + record.argpdot * record.atime;
        const x2omi = xomi + xomi;
        const x2li = record.xli + record.xli;
        xndt =
          record.d2201 * Math.sin(x2omi + record.xli - g22)
          + record.d2211 * Math.sin(record.xli - g22)
          + record.d3210 * Math.sin(xomi + record.xli - g32)
          + record.d3222 * Math.sin(-xomi + record.xli - g32)
          + record.d4410 * Math.sin(x2omi + x2li - g44)
          + record.d4422 * Math.sin(x2li - g44)
          + record.d5220 * Math.sin(xomi + record.xli - g52)
          + record.d5232 * Math.sin(-xomi + record.xli - g52)
          + record.d5421 * Math.sin(xomi + x2li - g54)
          + record.d5433 * Math.sin(-xomi + x2li - g54);
        xldot = record.xni + record.xfact;
        xnddt =
          record.d2201 * Math.cos(x2omi + record.xli - g22)
          + record.d2211 * Math.cos(record.xli - g22)
          + record.d3210 * Math.cos(xomi + record.xli - g32)
          + record.d3222 * Math.cos(-xomi + record.xli - g32)
          + record.d5220 * Math.cos(xomi + record.xli - g52)
          + record.d5232 * Math.cos(-xomi + record.xli - g52)
          + 2 * (record.d4410 * Math.cos(x2omi + x2li - g44)
            + record.d4422 * Math.cos(x2li - g44)
            + record.d5421 * Math.cos(xomi + x2li - g54)
            + record.d5433 * Math.cos(-xomi + x2li - g54));
        xnddt *= xldot;
      }
      if (Math.abs(record.t - record.atime) >= stepp) {
        iretn = 381;
      } else {
        ft = record.t - record.atime;
        iretn = 0;
      }
      if (iretn === 381) {
        record.xli += xldot * delt + xndt * step2;
        record.xni += xndt * delt + xnddt * step2;
        record.atime += delt;
      }
    }
    nm = record.xni + xndt * ft + xnddt * ft * ft * 0.5;
    const xl = record.xli + xldot * ft + xndt * ft * ft * 0.5;
    if (record.irez !== 1) {
      mm = xl - 2 * nodem + 2 * theta;
      dndt = nm - record.no;
    } else {
      mm = xl - nodem - argpm + theta;
      dndt = nm - record.no;
    }
    nm = record.no + dndt;
  }
  return { em, argpm, inclm, mm, nodem, nm };
}

function sgp4init(record: Sgp4Record): void {
  record.isimp = 0;
  record.method = 'n';
  record.aycof = 0;
  record.con41 = 0;
  record.cc1 = 0;
  record.cc4 = 0;
  record.cc5 = 0;
  record.d2 = 0;
  record.d3 = 0;
  record.d4 = 0;
  record.delmo = 0;
  record.eta = 0;
  record.argpdot = 0;
  record.omgcof = 0;
  record.sinmao = 0;
  record.t = 0;
  record.t2cof = 0;
  record.t3cof = 0;
  record.t4cof = 0;
  record.t5cof = 0;
  record.x1mth2 = 0;
  record.x7thm1 = 0;
  record.mdot = 0;
  record.nodedot = 0;
  record.xlcof = 0;
  record.xmcof = 0;
  record.nodecf = 0;
  record.irez = 0;
  record.d2201 = 0;
  record.d2211 = 0;
  record.d3210 = 0;
  record.d3222 = 0;
  record.d4410 = 0;
  record.d4422 = 0;
  record.d5220 = 0;
  record.d5232 = 0;
  record.d5421 = 0;
  record.d5433 = 0;
  record.dedt = 0;
  record.del1 = 0;
  record.del2 = 0;
  record.del3 = 0;
  record.didt = 0;
  record.dmdt = 0;
  record.dnodt = 0;
  record.domdt = 0;
  record.e3 = 0;
  record.ee2 = 0;
  record.peo = 0;
  record.pgho = 0;
  record.pho = 0;
  record.pinco = 0;
  record.plo = 0;
  record.se2 = 0;
  record.se3 = 0;
  record.sgh2 = 0;
  record.sgh3 = 0;
  record.sgh4 = 0;
  record.sh2 = 0;
  record.sh3 = 0;
  record.si2 = 0;
  record.si3 = 0;
  record.sl2 = 0;
  record.sl3 = 0;
  record.sl4 = 0;
  record.gsto = 0;
  record.xfact = 0;
  record.xgh2 = 0;
  record.xgh3 = 0;
  record.xgh4 = 0;
  record.xh2 = 0;
  record.xh3 = 0;
  record.xi2 = 0;
  record.xi3 = 0;
  record.xl2 = 0;
  record.xl3 = 0;
  record.xl4 = 0;
  record.xlamo = 0;
  record.zmol = 0;
  record.zmos = 0;
  record.atime = 0;
  record.xli = 0;
  record.xni = 0;

  const ss = 78 / EARTH_RADIUS + 1;
  const qzms2ttemp = (120 - 78) / EARTH_RADIUS;
  const qzms2t = qzms2ttemp * qzms2ttemp * qzms2ttemp * qzms2ttemp;

  const init = initl(record);
  record.no = init.no;
  record.con41 = init.con41;
  record.gsto = init.gsto;
  const a = Math.pow(record.no * TUMIN, -2 / 3);
  const alta = a * (1 + record.ecco) - 1;
  const altp = a * (1 - record.ecco) - 1;
  record.error = 0;

  if (init.omeosq >= 0 || record.no >= 0) {
    record.isimp = 0;
    if (init.rp < 220 / EARTH_RADIUS + 1) record.isimp = 1;
    let sfour = ss;
    let qzms24 = qzms2t;
    const perige = (init.rp - 1) * EARTH_RADIUS;
    if (perige < 156) {
      sfour = perige - 78;
      if (perige < 98) sfour = 20;
      const qzms24temp = (120 - sfour) / EARTH_RADIUS;
      qzms24 = qzms24temp * qzms24temp * qzms24temp * qzms24temp;
      sfour = sfour / EARTH_RADIUS + 1;
    }
    const pinvsq = 1 / init.posq;
    const tsi = 1 / (init.ao - sfour);
    record.eta = init.ao * record.ecco * tsi;
    const etasq = record.eta * record.eta;
    const eeta = record.ecco * record.eta;
    const psisq = Math.abs(1 - etasq);
    const coef = qzms24 * Math.pow(tsi, 4);
    const coef1 = coef / Math.pow(psisq, 3.5);
    const cc2 =
      coef1 * record.no
      * (init.ao * (1 + 1.5 * etasq + eeta * (4 + etasq))
        + ((0.375 * J2 * tsi) / psisq) * record.con41 * (8 + 3 * etasq * (8 + etasq)));
    record.cc1 = record.bstar * cc2;
    let cc3 = 0;
    if (record.ecco > 1e-4) cc3 = (-2 * coef * tsi * J3OJ2 * record.no * init.sinio) / record.ecco;
    record.x1mth2 = 1 - init.cosio2;
    record.cc4 =
      2 * record.no * coef1 * init.ao * init.omeosq
      * (record.eta * (2 + 0.5 * etasq)
        + record.ecco * (0.5 + 2 * etasq)
        - ((J2 * tsi) / (init.ao * psisq))
          * (-3 * record.con41 * (1 - 2 * eeta + etasq * (1.5 - 0.5 * eeta))
            + 0.75 * record.x1mth2 * (2 * etasq - eeta * (1 + etasq)) * Math.cos(2 * record.argpo)));
    record.cc5 = 2 * coef1 * init.ao * init.omeosq * (1 + 2.75 * (etasq + eeta) + eeta * etasq);
    const cosio4 = init.cosio2 * init.cosio2;
    const temp1 = 1.5 * J2 * pinvsq * record.no;
    const temp2 = 0.5 * temp1 * J2 * pinvsq;
    const temp3 = -0.46875 * J4 * pinvsq * pinvsq * record.no;
    record.mdot =
      record.no
      + 0.5 * temp1 * init.rteosq * record.con41
      + 0.0625 * temp2 * init.rteosq * (13 - 78 * init.cosio2 + 137 * cosio4);
    record.argpdot =
      -0.5 * temp1 * init.con42
      + 0.0625 * temp2 * (7 - 114 * init.cosio2 + 395 * cosio4)
      + temp3 * (3 - 36 * init.cosio2 + 49 * cosio4);
    const xhdot1 = -temp1 * init.cosio;
    record.nodedot = xhdot1 + (0.5 * temp2 * (4 - 19 * init.cosio2) + 2 * temp3 * (3 - 7 * init.cosio2)) * init.cosio;
    const xpidot = record.argpdot + record.nodedot;
    record.omgcof = record.bstar * cc3 * Math.cos(record.argpo);
    record.xmcof = 0;
    if (record.ecco > 1e-4) record.xmcof = (-X2O3 * coef * record.bstar) / eeta;
    record.nodecf = 3.5 * init.omeosq * xhdot1 * record.cc1;
    record.t2cof = 1.5 * record.cc1;
    if (Math.abs(init.cosio + 1) > 1.5e-12) {
      record.xlcof = (-0.25 * J3OJ2 * init.sinio * (3 + 5 * init.cosio)) / (1 + init.cosio);
    } else {
      record.xlcof = (-0.25 * J3OJ2 * init.sinio * (3 + 5 * init.cosio)) / 1.5e-12;
    }
    record.aycof = -0.5 * J3OJ2 * init.sinio;
    const delmotemp = 1 + record.eta * Math.cos(record.mo);
    record.delmo = delmotemp * delmotemp * delmotemp;
    record.sinmao = Math.sin(record.mo);
    record.x7thm1 = 7 * init.cosio2 - 1;

    if ((2 * PI) / record.no >= 225) {
      record.method = 'd';
      record.isimp = 1;
      const deep = dscom(record);
      const periodic = dpper(record, 'y', record.ecco, record.inclo, record.nodeo, record.argpo, record.mo);
      record.ecco = periodic.ep;
      record.inclo = periodic.inclp;
      record.nodeo = periodic.nodep;
      record.argpo = periodic.argpp;
      record.mo = periodic.mp;
      dsinit(record, deep, init.eccsq, xpidot);
    }
    if (record.isimp !== 1) {
      const cc1sq = record.cc1 * record.cc1;
      record.d2 = 4 * init.ao * tsi * cc1sq;
      const temp = (record.d2 * tsi * record.cc1) / 3;
      record.d3 = (17 * init.ao + sfour) * temp;
      record.d4 = 0.5 * temp * init.ao * tsi * (221 * init.ao + 31 * sfour) * record.cc1;
      record.t3cof = record.d2 + 2 * cc1sq;
      record.t4cof = 0.25 * (3 * record.d3 + record.cc1 * (12 * record.d2 + 10 * cc1sq));
      record.t5cof = 0.2 * (3 * record.d4 + 12 * record.cc1 * record.d3 + 6 * record.d2 * record.d2 + 15 * cc1sq * (2 * record.d2 + cc1sq));
    }
    // Suppress unused-variable diagnostics for values only needed by parity.
    void alta;
    void altp;
  }
  sgp4(record, 0);
}

/** Propagate an initialized record by `tsince` minutes from epoch. */
export function sgp4(record: Sgp4Record, tsince: number): Sgp4Result | { error: number } {
  const temp4 = 1.5e-12;
  record.t = tsince;
  record.error = 0;

  const xmdf = record.mo + record.mdot * record.t;
  const argpdf = record.argpo + record.argpdot * record.t;
  const nodedf = record.nodeo + record.nodedot * record.t;
  let argpm = argpdf;
  let mm = xmdf;
  const t2 = record.t * record.t;
  let nodem = nodedf + record.nodecf * t2;
  let tempa = 1 - record.cc1 * record.t;
  let tempe = record.bstar * record.cc4 * record.t;
  let templ = record.t2cof * t2;

  if (record.isimp !== 1) {
    const delomg = record.omgcof * record.t;
    const delmtemp = 1 + record.eta * Math.cos(xmdf);
    const delm = record.xmcof * (delmtemp * delmtemp * delmtemp - record.delmo);
    const temp = delomg + delm;
    mm = xmdf + temp;
    argpm = argpdf - temp;
    const t3 = t2 * record.t;
    const t4 = t3 * record.t;
    tempa = tempa - record.d2 * t2 - record.d3 * t3 - record.d4 * t4;
    tempe += record.bstar * record.cc5 * (Math.sin(mm) - record.sinmao);
    templ = templ + record.t3cof * t3 + t4 * (record.t4cof + record.t * record.t5cof);
  }

  let nm = record.no;
  let em = record.ecco;
  let inclm = record.inclo;
  if (record.method === 'd') {
    const space = dspace(record, em, argpm, inclm, mm, nodem, nm);
    em = space.em;
    argpm = space.argpm;
    inclm = space.inclm;
    mm = space.mm;
    nodem = space.nodem;
    nm = space.nm;
  }
  if (nm <= 0) {
    record.error = 2;
    return { error: 2 };
  }
  let am = Math.pow(XKE / nm, X2O3) * tempa * tempa;
  nm = XKE / Math.pow(am, 1.5);
  em -= tempe;
  if (em >= 1 || em < -0.001) {
    record.error = 1;
    return { error: 1 };
  }
  if (em < 1e-6) em = 1e-6;

  mm += record.no * templ;
  let xlm = mm + argpm + nodem;
  nodem %= TWO_PI;
  argpm %= TWO_PI;
  xlm %= TWO_PI;
  mm = (xlm - argpm - nodem) % TWO_PI;

  const sinim = Math.sin(inclm);
  let cosim = Math.cos(inclm);

  let ep = em;
  let xincp = inclm;
  let argpp = argpm;
  let nodep = nodem;
  let mp = mm;
  let sinip = sinim;
  let cosip = cosim;

  if (record.method === 'd') {
    const periodic = dpper(record, 'n', ep, xincp, nodep, argpp, mp);
    ep = periodic.ep;
    nodep = periodic.nodep;
    argpp = periodic.argpp;
    mp = periodic.mp;
    xincp = periodic.inclp;
    if (xincp < 0) {
      xincp = -xincp;
      nodep += PI;
      argpp -= PI;
    }
    if (ep < 0 || ep > 1) {
      record.error = 3;
      return { error: 3 };
    }
  }

  if (record.method === 'd') {
    sinip = Math.sin(xincp);
    cosip = Math.cos(xincp);
    record.aycof = -0.5 * J3OJ2 * sinip;
    if (Math.abs(cosip + 1) > 1.5e-12) {
      record.xlcof = (-0.25 * J3OJ2 * sinip * (3 + 5 * cosip)) / (1 + cosip);
    } else {
      record.xlcof = (-0.25 * J3OJ2 * sinip * (3 + 5 * cosip)) / temp4;
    }
  }

  const axnl = ep * Math.cos(argpp);
  let temp = 1 / (am * (1 - ep * ep));
  const aynl = ep * Math.sin(argpp) + temp * record.aycof;
  const xl = mp + argpp + nodep + temp * record.xlcof * axnl;

  const u = (xl - nodep) % TWO_PI;
  let eo1 = u;
  let tem5 = 9999.9;
  let ktr = 1;
  let sineo1 = 0;
  let coseo1 = 0;
  while (Math.abs(tem5) >= 1e-12 && ktr <= 10) {
    sineo1 = Math.sin(eo1);
    coseo1 = Math.cos(eo1);
    tem5 = 1 - coseo1 * axnl - sineo1 * aynl;
    tem5 = (u - aynl * coseo1 + axnl * sineo1 - eo1) / tem5;
    if (Math.abs(tem5) >= 0.95) {
      if (tem5 > 0) tem5 = 0.95;
      else tem5 = -0.95;
    }
    eo1 += tem5;
    ktr += 1;
  }

  const ecose = axnl * coseo1 + aynl * sineo1;
  const esine = axnl * sineo1 - aynl * coseo1;
  const el2 = axnl * axnl + aynl * aynl;
  const pl = am * (1 - el2);
  if (pl < 0) {
    record.error = 4;
    return { error: 4 };
  }
  const rl = am * (1 - ecose);
  const rdotl = (Math.sqrt(am) * esine) / rl;
  const rvdotl = Math.sqrt(pl) / rl;
  const betal = Math.sqrt(1 - el2);
  temp = esine / (1 + betal);
  const sinu = (am / rl) * (sineo1 - aynl - axnl * temp);
  const cosu = (am / rl) * (coseo1 - axnl + aynl * temp);
  let su = Math.atan2(sinu, cosu);
  const sin2u = (cosu + cosu) * sinu;
  const cos2u = 1 - 2 * sinu * sinu;
  temp = 1 / pl;
  const temp1 = 0.5 * J2 * temp;
  const temp2 = temp1 * temp;

  if (record.method === 'd') {
    const cosisq = cosip * cosip;
    record.con41 = 3 * cosisq - 1;
    record.x1mth2 = 1 - cosisq;
    record.x7thm1 = 7 * cosisq - 1;
  }

  const mrt = rl * (1 - 1.5 * temp2 * betal * record.con41) + 0.5 * temp1 * record.x1mth2 * cos2u;
  if (mrt < 1) {
    record.error = 6;
    return { error: 6 };
  }
  su -= 0.25 * temp2 * record.x7thm1 * sin2u;
  const xnode = nodep + 1.5 * temp2 * cosip * sin2u;
  const xinc = xincp + 1.5 * temp2 * cosip * sinip * cos2u;
  const mvt = rdotl - (nm * temp1 * record.x1mth2 * sin2u) / XKE;
  const rvdot = rvdotl + (nm * temp1 * (record.x1mth2 * cos2u + 1.5 * record.con41)) / XKE;

  const sinsu = Math.sin(su);
  const cossu = Math.cos(su);
  const snod = Math.sin(xnode);
  const cnod = Math.cos(xnode);
  const sini = Math.sin(xinc);
  const cosi = Math.cos(xinc);
  const xmx = -snod * cosi;
  const xmy = cnod * cosi;
  const ux = xmx * sinsu + cnod * cossu;
  const uy = xmy * sinsu + snod * cossu;
  const uz = sini * sinsu;
  const vx = xmx * cossu - cnod * sinsu;
  const vy = xmy * cossu - snod * sinsu;
  const vz = sini * cossu;

  return {
    position: { x: mrt * ux * EARTH_RADIUS, y: mrt * uy * EARTH_RADIUS, z: mrt * uz * EARTH_RADIUS },
    velocity: {
      x: (mvt * ux + rvdot * vx) * VKM_PER_SEC,
      y: (mvt * uy + rvdot * vy) * VKM_PER_SEC,
      z: (mvt * uz + rvdot * vz) * VKM_PER_SEC,
    },
  };
}

/** True when the record took the SDP4 deep-space branch. */
export function isDeepSpace(record: Sgp4Record): boolean {
  return record.method === 'd';
}
