//! Vallado SGP4/SDP4 propagation kernel (Rust parity surface).
//!
//! Port of the reference formulation in Vallado, Crawford, Hujsak and Kelso,
//! "Revisiting Spacetrack Report #3" (AIAA 2006-6753): near-Earth SGP4 for
//! periods under 225 minutes and SDP4 (lunar-solar periodics plus 12 h / 24 h
//! geopotential resonance) for deep-space orbits. The TypeScript, Python and Go
//! kernels in this repository are bit-comparable ports checked against
//! shared/sgp4-vectors.json.
//!
//! Units: km, km/s, rad, minutes.

use std::f64::consts::PI;

const TWO_PI: f64 = 2.0 * PI;
const DEG2RAD: f64 = PI / 180.0;
const MU: f64 = 398600.8;
const EARTH_RADIUS: f64 = 6378.135;
const J2: f64 = 0.001082616;
const J3: f64 = -0.00000253881;
const J4: f64 = -0.00000165597;
const X2O3: f64 = 2.0 / 3.0;

fn xke() -> f64 {
    60.0 / (EARTH_RADIUS * EARTH_RADIUS * EARTH_RADIUS / MU).sqrt()
}
fn vkm_per_sec() -> f64 {
    EARTH_RADIUS * xke() / 60.0
}
fn j3oj2() -> f64 {
    J3 / J2
}
fn xpdotp() -> f64 {
    1440.0 / TWO_PI
}

/// Position (km) or velocity (km/s).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

/// Full SGP4/SDP4 state, mirroring Vallado's elsetrec.
#[derive(Clone, Copy, Debug, Default)]
pub struct Record {
    pub error: i32,
    pub bstar: f64,
    pub ecco: f64,
    pub argpo: f64,
    pub inclo: f64,
    pub mo: f64,
    pub no: f64,
    pub nodeo: f64,
    pub epoch_days_1950: f64,

    pub isimp: i32,
    pub method: char,
    pub aycof: f64,
    pub con41: f64,
    pub cc1: f64,
    pub cc4: f64,
    pub cc5: f64,
    pub d2: f64,
    pub d3: f64,
    pub d4: f64,
    pub delmo: f64,
    pub eta: f64,
    pub argpdot: f64,
    pub omgcof: f64,
    pub sinmao: f64,
    pub t: f64,
    pub t2cof: f64,
    pub t3cof: f64,
    pub t4cof: f64,
    pub t5cof: f64,
    pub x1mth2: f64,
    pub x7thm1: f64,
    pub mdot: f64,
    pub nodedot: f64,
    pub xlcof: f64,
    pub xmcof: f64,
    pub nodecf: f64,

    pub irez: i32,
    pub d2201: f64,
    pub d2211: f64,
    pub d3210: f64,
    pub d3222: f64,
    pub d4410: f64,
    pub d4422: f64,
    pub d5220: f64,
    pub d5232: f64,
    pub d5421: f64,
    pub d5433: f64,
    pub dedt: f64,
    pub del1: f64,
    pub del2: f64,
    pub del3: f64,
    pub didt: f64,
    pub dmdt: f64,
    pub dnodt: f64,
    pub domdt: f64,
    pub e3: f64,
    pub ee2: f64,
    pub peo: f64,
    pub pgho: f64,
    pub pho: f64,
    pub pinco: f64,
    pub plo: f64,
    pub se2: f64,
    pub se3: f64,
    pub sgh2: f64,
    pub sgh3: f64,
    pub sgh4: f64,
    pub sh2: f64,
    pub sh3: f64,
    pub si2: f64,
    pub si3: f64,
    pub sl2: f64,
    pub sl3: f64,
    pub sl4: f64,
    pub gsto: f64,
    pub xfact: f64,
    pub xgh2: f64,
    pub xgh3: f64,
    pub xgh4: f64,
    pub xh2: f64,
    pub xh3: f64,
    pub xi2: f64,
    pub xi3: f64,
    pub xl2: f64,
    pub xl3: f64,
    pub xl4: f64,
    pub xlamo: f64,
    pub zmol: f64,
    pub zmos: f64,
    pub atime: f64,
    pub xli: f64,
    pub xni: f64,
}

struct Initl {
    no: f64,
    ao: f64,
    con41: f64,
    con42: f64,
    cosio: f64,
    cosio2: f64,
    eccsq: f64,
    omeosq: f64,
    posq: f64,
    rp: f64,
    rteosq: f64,
    sinio: f64,
    gsto: f64,
}

#[allow(dead_code)]
struct Dscom {
    snodm: f64,
    cosim: f64,
    sinim: f64,
    em: f64,
    emsq: f64,
    s1: f64,
    s2: f64,
    s3: f64,
    s4: f64,
    s5: f64,
    ss1: f64,
    ss2: f64,
    ss3: f64,
    ss4: f64,
    ss5: f64,
    sz1: f64,
    sz3: f64,
    sz11: f64,
    sz13: f64,
    sz21: f64,
    sz23: f64,
    sz31: f64,
    sz33: f64,
    nm: f64,
    z1: f64,
    z3: f64,
    z11: f64,
    z13: f64,
    z21: f64,
    z23: f64,
    z31: f64,
    z33: f64,
}

fn days2mdhms(year: i32, days: f64) -> (i32, i32, i32, i32, f64) {
    let leap = if year % 4 == 0 { 29 } else { 28 };
    let lmonth = [31, leap, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31];
    let dayofyr = days.floor() as i32;
    let mut i = 1usize;
    let mut inttemp = 0;
    while dayofyr > inttemp + lmonth[i - 1] && i < 12 {
        inttemp += lmonth[i - 1];
        i += 1;
    }
    let mon = i as i32;
    let day = dayofyr - inttemp;
    let mut temp = (days - dayofyr as f64) * 24.0;
    let hr = temp.floor() as i32;
    temp = (temp - hr as f64) * 60.0;
    let minute = temp.floor() as i32;
    let sec = (temp - minute as f64) * 60.0;
    (mon, day, hr, minute, sec)
}

fn jday(year: i32, mon: i32, day: i32, hr: i32, minute: i32, sec: f64) -> f64 {
    367.0 * year as f64
        - (7.0 * (year as f64 + ((mon as f64 + 9.0) / 12.0).floor()) * 0.25).floor()
        + (275.0 * mon as f64 / 9.0).floor()
        + day as f64
        + 1721013.5
        + ((sec / 60.0 + minute as f64) / 60.0 + hr as f64) / 24.0
}

fn gstime(jdut1: f64) -> f64 {
    let tut1 = (jdut1 - 2451545.0) / 36525.0;
    let mut temp = -6.2e-6 * tut1 * tut1 * tut1
        + 0.093104 * tut1 * tut1
        + (876600.0 * 3600.0 + 8640184.812866) * tut1
        + 67310.54841;
    temp = (temp * DEG2RAD / 240.0) % TWO_PI;
    if temp < 0.0 {
        temp += TWO_PI;
    }
    temp
}

fn parse_field(text: &str) -> f64 {
    text.trim().parse::<f64>().unwrap_or(0.0)
}

impl Record {
    /// Parse a TLE pair and return an initialized record.
    pub fn from_tle(line1: &str, line2: &str) -> Record {
        let epochyr: i32 = line1[18..20].trim().parse().unwrap_or(0);
        let epochdays = parse_field(&line1[20..32]);
        let bstar = format!("{}.{}E{}", &line1[53..54], &line1[54..59], &line1[59..61])
            .trim()
            .parse::<f64>()
            .unwrap_or(0.0);
        let inclo = parse_field(&line2[8..16]);
        let nodeo = parse_field(&line2[17..25]);
        let ecco = format!(".{}", line2[26..33].replace(' ', "0")).parse::<f64>().unwrap_or(0.0);
        let argpo = parse_field(&line2[34..42]);
        let mo = parse_field(&line2[43..51]);
        let no = parse_field(&line2[52..63]);
        let year = if epochyr < 57 { epochyr + 2000 } else { epochyr + 1900 };
        let (mon, day, hr, minute, sec) = days2mdhms(year, epochdays);
        let mut record = Record {
            bstar,
            ecco,
            argpo: argpo * DEG2RAD,
            inclo: inclo * DEG2RAD,
            mo: mo * DEG2RAD,
            no: no / xpdotp(),
            nodeo: nodeo * DEG2RAD,
            epoch_days_1950: jday(year, mon, day, hr, minute, sec) - 2433281.5,
            ..Record::default()
        };
        record.sgp4init();
        record
    }

    /// True when the record took the SDP4 deep-space branch.
    pub fn is_deep_space(&self) -> bool {
        self.method == 'd'
    }

    fn initl(&self) -> Initl {
        let ecco = self.ecco;
        let mut no = self.no;
        let eccsq = ecco * ecco;
        let omeosq = 1.0 - eccsq;
        let rteosq = omeosq.sqrt();
        let cosio = self.inclo.cos();
        let cosio2 = cosio * cosio;
        let ak = (xke() / no).powf(X2O3);
        let d1 = 0.75 * J2 * (3.0 * cosio2 - 1.0) / (rteosq * omeosq);
        let mut del = d1 / (ak * ak);
        let adel = ak * (1.0 - del * del - del * (1.0 / 3.0 + 134.0 * del * del / 81.0));
        del = d1 / (adel * adel);
        no /= 1.0 + del;
        let ao = (xke() / no).powf(X2O3);
        let sinio = self.inclo.sin();
        let po = ao * omeosq;
        let con42 = 1.0 - 5.0 * cosio2;
        let con41 = -con42 - cosio2 - cosio2;
        let posq = po * po;
        let rp = ao * (1.0 - ecco);
        let gsto = gstime(self.epoch_days_1950 + 2433281.5);
        Initl { no, ao, con41, con42, cosio, cosio2, eccsq, omeosq, posq, rp, rteosq, sinio, gsto }
    }

    fn dscom(&mut self) -> Dscom {
        const ZES: f64 = 0.01675;
        const ZEL: f64 = 0.05490;
        const C1SS: f64 = 2.9864797e-6;
        const C1L: f64 = 4.7968065e-7;
        const ZSINIS: f64 = 0.39785416;
        const ZCOSIS: f64 = 0.91744867;
        const ZCOSGS: f64 = 0.1945905;
        const ZSINGS: f64 = -0.98088458;

        let nm = self.no;
        let em = self.ecco;
        let snodm = self.nodeo.sin();
        let cnodm = self.nodeo.cos();
        let sinomm = self.argpo.sin();
        let cosomm = self.argpo.cos();
        let sinim = self.inclo.sin();
        let cosim = self.inclo.cos();
        let emsq = em * em;
        let betasq = 1.0 - emsq;
        let rtemsq = betasq.sqrt();

        self.peo = 0.0;
        self.pinco = 0.0;
        self.plo = 0.0;
        self.pgho = 0.0;
        self.pho = 0.0;

        let day = self.epoch_days_1950 + 18261.5 + self.t / 1440.0;
        let xnodce = (4.5236020 - 9.2422029e-4 * day) % TWO_PI;
        let stem = xnodce.sin();
        let ctem = xnodce.cos();
        let zcosil = 0.91375164 - 0.03568096 * ctem;
        let zsinil = (1.0 - zcosil * zcosil).sqrt();
        let zsinhl = 0.089683511 * stem / zsinil;
        let zcoshl = (1.0 - zsinhl * zsinhl).sqrt();
        let gam = 5.8351514 + 0.0019443680 * day;
        let mut zx = 0.39785416 * stem / zsinil;
        let zy = zcoshl * ctem + 0.91744867 * zsinhl * stem;
        zx = zx.atan2(zy);
        zx += gam - xnodce;
        let zcosgl = zx.cos();
        let zsingl = zx.sin();

        let mut zcosg = ZCOSGS;
        let mut zsing = ZSINGS;
        let mut zcosi = ZCOSIS;
        let mut zsini = ZSINIS;
        let mut zcosh = cnodm;
        let mut zsinh = snodm;
        let mut cc = C1SS;
        let xnoi = 1.0 / nm;

        let (mut ss1, mut ss2, mut ss3, mut ss4, mut ss5, mut ss6, mut ss7) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        let (mut sz1, mut sz2, mut sz3, mut sz11, mut sz12, mut sz13) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        let (mut sz21, mut sz22, mut sz23, mut sz31, mut sz32, mut sz33) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        let (mut z1, mut z2, mut z3, mut z11, mut z12, mut z13) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        let (mut z21, mut z22, mut z23, mut z31, mut z32, mut z33) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        let (mut s1, mut s2, mut s3, mut s4, mut s5, mut s6, mut s7) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        for lsflg in 1..=2 {
            let a1 = zcosg * zcosh + zsing * zcosi * zsinh;
            let a3 = -zsing * zcosh + zcosg * zcosi * zsinh;
            let a7 = -zcosg * zsinh + zsing * zcosi * zcosh;
            let a8 = zsing * zsini;
            let a9 = zsing * zsinh + zcosg * zcosi * zcosh;
            let a10 = zcosg * zsini;
            let a2 = cosim * a7 + sinim * a8;
            let a4 = cosim * a9 + sinim * a10;
            let a5 = -sinim * a7 + cosim * a8;
            let a6 = -sinim * a9 + cosim * a10;
            let x1 = a1 * cosomm + a2 * sinomm;
            let x2 = a3 * cosomm + a4 * sinomm;
            let x3 = -a1 * sinomm + a2 * cosomm;
            let x4 = -a3 * sinomm + a4 * cosomm;
            let x5 = a5 * sinomm;
            let x6 = a6 * sinomm;
            let x7 = a5 * cosomm;
            let x8 = a6 * cosomm;
            z31 = 12.0 * x1 * x1 - 3.0 * x3 * x3;
            z32 = 24.0 * x1 * x2 - 6.0 * x3 * x4;
            z33 = 12.0 * x2 * x2 - 3.0 * x4 * x4;
            z1 = 3.0 * (a1 * a1 + a2 * a2) + z31 * emsq;
            z2 = 6.0 * (a1 * a3 + a2 * a4) + z32 * emsq;
            z3 = 3.0 * (a3 * a3 + a4 * a4) + z33 * emsq;
            z11 = -6.0 * a1 * a5 + emsq * (-24.0 * x1 * x7 - 6.0 * x3 * x5);
            z12 = -6.0 * (a1 * a6 + a3 * a5) + emsq * (-24.0 * (x2 * x7 + x1 * x8) + -6.0 * (x3 * x6 + x4 * x5));
            z13 = -6.0 * a3 * a6 + emsq * (-24.0 * x2 * x8 - 6.0 * x4 * x6);
            z21 = 6.0 * a2 * a5 + emsq * (24.0 * x1 * x5 - 6.0 * x3 * x7);
            z22 = 6.0 * (a4 * a5 + a2 * a6) + emsq * (24.0 * (x2 * x5 + x1 * x6) - 6.0 * (x4 * x7 + x3 * x8));
            z23 = 6.0 * a4 * a6 + emsq * (24.0 * x2 * x6 - 6.0 * x4 * x8);
            z1 = z1 + z1 + betasq * z31;
            z2 = z2 + z2 + betasq * z32;
            z3 = z3 + z3 + betasq * z33;
            s3 = cc * xnoi;
            s2 = -0.5 * s3 / rtemsq;
            s4 = s3 * rtemsq;
            s1 = -15.0 * em * s4;
            s5 = x1 * x3 + x2 * x4;
            s6 = x2 * x3 + x1 * x4;
            s7 = x2 * x4 - x1 * x3;
            if lsflg == 1 {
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
                cc = C1L;
            }
        }
        self.zmol = (4.7199672 + (0.22997150 * day - gam)) % TWO_PI;
        self.zmos = (6.2565837 + 0.017201977 * day) % TWO_PI;

        self.se2 = 2.0 * ss1 * ss6;
        self.se3 = 2.0 * ss1 * ss7;
        self.si2 = 2.0 * ss2 * sz12;
        self.si3 = 2.0 * ss2 * (sz13 - sz11);
        self.sl2 = -2.0 * ss3 * sz2;
        self.sl3 = -2.0 * ss3 * (sz3 - sz1);
        self.sl4 = -2.0 * ss3 * (-21.0 - 9.0 * emsq) * ZES;
        self.sgh2 = 2.0 * ss4 * sz32;
        self.sgh3 = 2.0 * ss4 * (sz33 - sz31);
        self.sgh4 = -18.0 * ss4 * ZES;
        self.sh2 = -2.0 * ss2 * sz22;
        self.sh3 = -2.0 * ss2 * (sz23 - sz21);
        self.ee2 = 2.0 * s1 * s6;
        self.e3 = 2.0 * s1 * s7;
        self.xi2 = 2.0 * s2 * z12;
        self.xi3 = 2.0 * s2 * (z13 - z11);
        self.xl2 = -2.0 * s3 * z2;
        self.xl3 = -2.0 * s3 * (z3 - z1);
        self.xl4 = -2.0 * s3 * (-21.0 - 9.0 * emsq) * ZEL;
        self.xgh2 = 2.0 * s4 * z32;
        self.xgh3 = 2.0 * s4 * (z33 - z31);
        self.xgh4 = -18.0 * s4 * ZEL;
        self.xh2 = -2.0 * s2 * z22;
        self.xh3 = -2.0 * s2 * (z23 - z21);

        Dscom {
            snodm, cosim: self.inclo.cos(), sinim: self.inclo.sin(), em, emsq,
            s1, s2, s3, s4, s5, ss1, ss2, ss3, ss4, ss5,
            sz1, sz3, sz11, sz13, sz21, sz23, sz31, sz33,
            nm, z1, z3, z11, z13, z21, z23, z31, z33,
        }
    }

    fn dpper(&self, init: char, mut ep: f64, mut inclp: f64, mut nodep: f64, mut argpp: f64, mut mp: f64) -> (f64, f64, f64, f64, f64) {
        const ZNS: f64 = 1.19459e-5;
        const ZES: f64 = 0.01675;
        const ZNL: f64 = 1.5835218e-4;
        const ZEL: f64 = 0.05490;
        let mut zm = self.zmos + ZNS * self.t;
        if init == 'y' {
            zm = self.zmos;
        }
        let mut zf = zm + 2.0 * ZES * zm.sin();
        let mut sinzf = zf.sin();
        let mut f2 = 0.5 * sinzf * sinzf - 0.25;
        let mut f3 = -0.5 * sinzf * zf.cos();
        let ses = self.se2 * f2 + self.se3 * f3;
        let sis = self.si2 * f2 + self.si3 * f3;
        let sls = self.sl2 * f2 + self.sl3 * f3 + self.sl4 * sinzf;
        let sghs = self.sgh2 * f2 + self.sgh3 * f3 + self.sgh4 * sinzf;
        let shs = self.sh2 * f2 + self.sh3 * f3;
        zm = self.zmol + ZNL * self.t;
        if init == 'y' {
            zm = self.zmol;
        }
        zf = zm + 2.0 * ZEL * zm.sin();
        sinzf = zf.sin();
        f2 = 0.5 * sinzf * sinzf - 0.25;
        f3 = -0.5 * sinzf * zf.cos();
        let sel = self.ee2 * f2 + self.e3 * f3;
        let sil = self.xi2 * f2 + self.xi3 * f3;
        let sll = self.xl2 * f2 + self.xl3 * f3 + self.xl4 * sinzf;
        let sghl = self.xgh2 * f2 + self.xgh3 * f3 + self.xgh4 * sinzf;
        let shll = self.xh2 * f2 + self.xh3 * f3;
        let mut pe = ses + sel;
        let mut pinc = sis + sil;
        let mut pl = sls + sll;
        let mut pgh = sghs + sghl;
        let mut ph = shs + shll;
        if init == 'n' {
            pe -= self.peo;
            pinc -= self.pinco;
            pl -= self.plo;
            pgh -= self.pgho;
            ph -= self.pho;
            inclp += pinc;
            ep += pe;
            let sinip = inclp.sin();
            let cosip = inclp.cos();
            if inclp >= 0.2 {
                ph /= sinip;
                pgh -= cosip * ph;
                argpp += pgh;
                nodep += ph;
                mp += pl;
            } else {
                let sinop = nodep.sin();
                let cosop = nodep.cos();
                let mut alfdp = sinip * sinop;
                let mut betdp = sinip * cosop;
                let dalf = ph * cosop + pinc * cosip * sinop;
                let dbet = -ph * sinop + pinc * cosip * cosop;
                alfdp += dalf;
                betdp += dbet;
                nodep %= TWO_PI;
                let mut xls = mp + argpp + cosip * nodep;
                let dls = pl + pgh - pinc * nodep * sinip;
                xls += dls;
                let xnoh = nodep;
                nodep = alfdp.atan2(betdp);
                if (xnoh - nodep).abs() > PI {
                    if nodep < xnoh {
                        nodep += TWO_PI;
                    } else {
                        nodep -= TWO_PI;
                    }
                }
                mp += pl;
                argpp = xls - mp - cosip * nodep;
            }
        }
        (ep, inclp, nodep, argpp, mp)
    }

    fn dsinit(&mut self, deep: &Dscom, eccsq: f64, xpidot: f64) {
        let cosim = deep.cosim;
        let sinim = deep.sinim;
        let emsq = deep.emsq;
        let em0 = deep.em;
        let argpo = self.argpo;
        let (s1, s2, s3, s4, s5) = (deep.s1, deep.s2, deep.s3, deep.s4, deep.s5);
        let (ss1, ss2, ss3, ss4, ss5) = (deep.ss1, deep.ss2, deep.ss3, deep.ss4, deep.ss5);
        let (sz1, sz3) = (deep.sz1, deep.sz3);
        let (sz11, sz13, sz21, sz23) = (deep.sz11, deep.sz13, deep.sz21, deep.sz23);
        let (sz31, sz33) = (deep.sz31, deep.sz33);
        let tc = 0.0;
        let gsto = self.gsto;
        let mo = self.mo;
        let mdot = self.mdot;
        let no = self.no;
        let nodeo = self.nodeo;
        let nodedot = self.nodedot;
        let (z1, z3) = (deep.z1, deep.z3);
        let (z11, z13, z21, z23) = (deep.z11, deep.z13, deep.z21, deep.z23);
        let (z31, z33) = (deep.z31, deep.z33);
        let ecco = self.ecco;

        let inclm = self.inclo;
        let nm = deep.nm;

        const Q22: f64 = 1.7891679e-6;
        const Q31: f64 = 2.1460748e-6;
        const Q33: f64 = 2.2123015e-7;
        const ROOT22: f64 = 1.7891679e-6;
        const ROOT44: f64 = 7.3636953e-9;
        const ROOT54: f64 = 2.1765803e-9;
        const RPTIM: f64 = 4.37526908801129966e-3;
        const ROOT32: f64 = 3.7393792e-7;
        const ROOT52: f64 = 1.1428639e-7;
        const ZNL: f64 = 1.5835218e-4;
        const ZNS: f64 = 1.19459e-5;

        self.irez = 0;
        if nm < 0.0052359877 && nm > 0.0034906585 {
            self.irez = 1;
        }
        if nm >= 8.26e-3 && nm <= 9.24e-3 && em0 >= 0.5 {
            self.irez = 2;
        }

        let ses = ss1 * ZNS * ss5;
        let sis = ss2 * ZNS * (sz11 + sz13);
        let sls = -ZNS * ss3 * (sz1 + sz3 - 14.0 - 6.0 * emsq);
        let sghs = ss4 * ZNS * (sz31 + sz33 - 6.0);
        let mut shs = -ZNS * ss2 * (sz21 + sz23);
        if inclm < 5.2359877e-2 || inclm > PI - 5.2359877e-2 {
            shs = 0.0;
        }
        if sinim != 0.0 {
            shs /= sinim;
        }
        let sgs = sghs - cosim * shs;

        self.dedt = ses + s1 * ZNL * s5;
        self.didt = sis + s2 * ZNL * (z11 + z13);
        self.dmdt = sls - ZNL * s3 * (z1 + z3 - 14.0 - 6.0 * emsq);
        let sghl = s4 * ZNL * (z31 + z33 - 6.0);
        let mut shll = -ZNL * s2 * (z21 + z23);
        if inclm < 5.2359877e-2 || inclm > PI - 5.2359877e-2 {
            shll = 0.0;
        }
        self.domdt = sgs + sghl;
        self.dnodt = shs;
        if sinim != 0.0 {
            self.domdt -= cosim / sinim * shll;
            self.dnodt += shll / sinim;
        }

        let theta = (gsto + tc * RPTIM) % TWO_PI;

        if self.irez != 0 {
            let aonv = (nm / xke()).powf(X2O3);
            if self.irez == 2 {
                let cosisq = cosim * cosim;
                let em = ecco;
                let emsql = eccsq;
                let eoc = em * emsql;
                let (g201, g211, g310, g322, g410, g422, g520, g521, g532, g533): (f64, f64, f64, f64, f64, f64, f64, f64, f64, f64);
                if em <= 0.65 {
                    g211 = 3.616 - 13.2470 * em + 16.2900 * emsql;
                    g310 = -19.302 + 117.3900 * em - 228.4190 * emsql + 156.5910 * eoc;
                    g322 = -18.9068 + 109.7927 * em - 214.6334 * emsql + 146.5816 * eoc;
                    g410 = -41.122 + 242.6940 * em - 471.0940 * emsql + 313.9530 * eoc;
                    g422 = -146.407 + 841.8800 * em - 1629.014 * emsql + 1083.4350 * eoc;
                    g520 = -532.114 + 3017.977 * em - 5740.032 * emsql + 3708.2760 * eoc;
                } else {
                    g211 = -72.099 + 331.819 * em - 508.738 * emsql + 266.724 * eoc;
                    g310 = -346.844 + 1582.851 * em - 2415.925 * emsql + 1246.113 * eoc;
                    g322 = -342.585 + 1554.908 * em - 2366.899 * emsql + 1215.972 * eoc;
                    g410 = -1052.797 + 4758.686 * em - 7193.992 * emsql + 3651.957 * eoc;
                    g422 = -3581.690 + 16178.110 * em - 24462.770 * emsql + 12422.520 * eoc;
                    if em > 0.715 {
                        g520 = -5149.66 + 29936.92 * em - 54087.36 * emsql + 31324.56 * eoc;
                    } else {
                        g520 = 1464.74 - 4664.75 * em + 3763.64 * emsql;
                    }
                }
                if em < 0.7 {
                    g533 = -919.22770 + 4988.6100 * em - 9064.7700 * emsql + 5542.21 * eoc;
                    g521 = -822.71072 + 4568.6173 * em - 8491.4146 * emsql + 5337.524 * eoc;
                    g532 = -853.66600 + 4690.2500 * em - 8624.7700 * emsql + 5341.4 * eoc;
                } else {
                    g533 = -37995.780 + 161616.52 * em - 229838.20 * emsql + 109377.94 * eoc;
                    g521 = -51752.104 + 218913.95 * em - 309468.16 * emsql + 146349.42 * eoc;
                    g532 = -40023.880 + 170470.89 * em - 242699.48 * emsql + 115605.82 * eoc;
                }
                g201 = -0.306 - (em - 0.64) * 0.440;
                let sini2 = sinim * sinim;
                let f220 = 0.75 * (1.0 + 2.0 * cosim + cosisq);
                let f221 = 1.5 * sini2;
                let f321 = 1.875 * sinim * (1.0 - 2.0 * cosim - 3.0 * cosisq);
                let f322 = -1.875 * sinim * (1.0 + 2.0 * cosim - 3.0 * cosisq);
                let f441 = 35.0 * sini2 * f220;
                let f442 = 39.3750 * sini2 * sini2;
                let f522 = 9.84375 * sinim * (sini2 * (1.0 - 2.0 * cosim - 5.0 * cosisq) + 0.33333333 * (-2.0 + 4.0 * cosim + 6.0 * cosisq));
                let f523 = sinim * (4.92187512 * sini2 * (-2.0 - 4.0 * cosim + 10.0 * cosisq) + 6.56250012 * (1.0 + 2.0 * cosim - 3.0 * cosisq));
                let f542 = 29.53125 * sinim * (2.0 - 8.0 * cosim + cosisq * (-12.0 + 8.0 * cosim + 10.0 * cosisq));
                let f543 = 29.53125 * sinim * (-2.0 - 8.0 * cosim + cosisq * (12.0 + 8.0 * cosim - 10.0 * cosisq));
                let xno2 = nm * nm;
                let ainv2 = aonv * aonv;
                let mut temp1 = 3.0 * xno2 * ainv2;
                let mut temp = temp1 * ROOT22;
                self.d2201 = temp * f220 * g201;
                self.d2211 = temp * f221 * g211;
                temp1 *= aonv;
                temp = temp1 * ROOT32;
                self.d3210 = temp * f321 * g310;
                self.d3222 = temp * f322 * g322;
                temp1 *= aonv;
                temp = 2.0 * temp1 * ROOT44;
                self.d4410 = temp * f441 * g410;
                self.d4422 = temp * f442 * g422;
                temp1 *= aonv;
                temp = temp1 * ROOT52;
                self.d5220 = temp * f522 * g520;
                self.d5232 = temp * f523 * g532;
                temp = 2.0 * temp1 * ROOT54;
                self.d5421 = temp * f542 * g521;
                self.d5433 = temp * f543 * g533;
                self.xlamo = (mo + nodeo + nodeo - (theta + theta)) % TWO_PI;
                self.xfact = mdot + self.dmdt + 2.0 * (nodedot + self.dnodt - RPTIM) - no;
            }
            if self.irez == 1 {
                let g200 = 1.0 + emsq * (-2.5 + 0.8125 * emsq);
                let g310 = 1.0 + 2.0 * emsq;
                let g300 = 1.0 + emsq * (-6.0 + 6.60937 * emsq);
                let f220 = 0.75 * (1.0 + cosim) * (1.0 + cosim);
                let f311 = 0.9375 * sinim * sinim * (1.0 + 3.0 * cosim) - 0.75 * (1.0 + cosim);
                let mut f330 = 1.0 + cosim;
                f330 *= 1.875 * f330 * f330;
                self.del1 = 3.0 * nm * nm * aonv * aonv;
                self.del2 = 2.0 * self.del1 * f220 * g200 * Q22;
                self.del3 = 3.0 * self.del1 * f330 * g300 * Q33 * aonv;
                self.del1 = self.del1 * f311 * g310 * Q31 * aonv;
                self.xlamo = (mo + nodeo + argpo - theta) % TWO_PI;
                self.xfact = mdot + xpidot + self.dmdt + self.domdt + self.dnodt - (no + RPTIM);
            }
            self.xli = self.xlamo;
            self.xni = no;
            self.atime = 0.0;
        }
    }

    fn dspace(&mut self, mut em: f64, mut argpm: f64, mut inclm: f64, mut mm: f64, mut nodem: f64, mut nm: f64) -> (f64, f64, f64, f64, f64, f64) {
        const FASX2: f64 = 0.13130908;
        const FASX4: f64 = 2.8843198;
        const FASX6: f64 = 0.37448087;
        const G22: f64 = 5.7686396;
        const G32: f64 = 0.95240898;
        const G44: f64 = 1.8014998;
        const G52: f64 = 1.0508330;
        const G54: f64 = 4.4108898;
        const RPTIM: f64 = 4.37526908801129966e-3;
        const STEPP: f64 = 720.0;
        const STEPN: f64 = -720.0;
        const STEP2: f64 = 259200.0;
        let dndt;
        let mut ft = 0.0;
        let mut xndt = 0.0;
        let mut xldot = 0.0;
        let mut xnddt = 0.0;

        let theta = (self.gsto + self.t * RPTIM) % TWO_PI;
        em += self.dedt * self.t;
        inclm += self.didt * self.t;
        argpm += self.domdt * self.t;
        nodem += self.dnodt * self.t;
        mm += self.dmdt * self.t;

        if self.irez != 0 {
            if self.atime == 0.0 || self.t * self.atime <= 0.0 || self.t.abs() < self.atime.abs() {
                self.atime = 0.0;
                self.xni = self.no;
                self.xli = self.xlamo;
            }
            let delt = if self.t > 0.0 { STEPP } else { STEPN };
            let mut iretn = 381;
            while iretn == 381 {
                if self.irez != 2 {
                    xndt = self.del1 * (self.xli - FASX2).sin()
                        + self.del2 * (2.0 * (self.xli - FASX4)).sin()
                        + self.del3 * (3.0 * (self.xli - FASX6)).sin();
                    xldot = self.xni + self.xfact;
                    xnddt = self.del1 * (self.xli - FASX2).cos()
                        + 2.0 * self.del2 * (2.0 * (self.xli - FASX4)).cos()
                        + 3.0 * self.del3 * (3.0 * (self.xli - FASX6)).cos();
                    xnddt *= xldot;
                } else {
                    let xomi = self.argpo + self.argpdot * self.atime;
                    let x2omi = xomi + xomi;
                    let x2li = self.xli + self.xli;
                    xndt = self.d2201 * (x2omi + self.xli - G22).sin()
                        + self.d2211 * (self.xli - G22).sin()
                        + self.d3210 * (xomi + self.xli - G32).sin()
                        + self.d3222 * (-xomi + self.xli - G32).sin()
                        + self.d4410 * (x2omi + x2li - G44).sin()
                        + self.d4422 * (x2li - G44).sin()
                        + self.d5220 * (xomi + self.xli - G52).sin()
                        + self.d5232 * (-xomi + self.xli - G52).sin()
                        + self.d5421 * (xomi + x2li - G54).sin()
                        + self.d5433 * (-xomi + x2li - G54).sin();
                    xldot = self.xni + self.xfact;
                    xnddt = self.d2201 * (x2omi + self.xli - G22).cos()
                        + self.d2211 * (self.xli - G22).cos()
                        + self.d3210 * (xomi + self.xli - G32).cos()
                        + self.d3222 * (-xomi + self.xli - G32).cos()
                        + self.d5220 * (xomi + self.xli - G52).cos()
                        + self.d5232 * (-xomi + self.xli - G52).cos()
                        + 2.0 * (self.d4410 * (x2omi + x2li - G44).cos()
                            + self.d4422 * (x2li - G44).cos()
                            + self.d5421 * (xomi + x2li - G54).cos()
                            + self.d5433 * (-xomi + x2li - G54).cos());
                    xnddt *= xldot;
                }
                if (self.t - self.atime).abs() >= STEPP {
                    iretn = 381;
                } else {
                    ft = self.t - self.atime;
                    iretn = 0;
                }
                if iretn == 381 {
                    self.xli += xldot * delt + xndt * STEP2;
                    self.xni += xndt * delt + xnddt * STEP2;
                    self.atime += delt;
                }
            }
            nm = self.xni + xndt * ft + xnddt * ft * ft * 0.5;
            let xl = self.xli + xldot * ft + xndt * ft * ft * 0.5;
            if self.irez != 1 {
                mm = xl - 2.0 * nodem + 2.0 * theta;
                dndt = nm - self.no;
            } else {
                mm = xl - nodem - argpm + theta;
                dndt = nm - self.no;
            }
            nm = self.no + dndt;
        }
        (em, argpm, inclm, mm, nodem, nm)
    }

    fn sgp4init(&mut self) {
        self.isimp = 0;
        self.method = 'n';
        self.t = 0.0;

        let ss = 78.0 / EARTH_RADIUS + 1.0;
        let qzms2ttemp = (120.0 - 78.0) / EARTH_RADIUS;
        let qzms2t = qzms2ttemp * qzms2ttemp * qzms2ttemp * qzms2ttemp;

        let init = self.initl();
        self.no = init.no;
        self.con41 = init.con41;
        self.gsto = init.gsto;
        self.error = 0;

        if init.omeosq >= 0.0 || self.no >= 0.0 {
            self.isimp = 0;
            if init.rp < 220.0 / EARTH_RADIUS + 1.0 {
                self.isimp = 1;
            }
            let mut sfour = ss;
            let mut qzms24 = qzms2t;
            let perige = (init.rp - 1.0) * EARTH_RADIUS;
            if perige < 156.0 {
                sfour = perige - 78.0;
                if perige < 98.0 {
                    sfour = 20.0;
                }
                let qzms24temp = (120.0 - sfour) / EARTH_RADIUS;
                qzms24 = qzms24temp * qzms24temp * qzms24temp * qzms24temp;
                sfour = sfour / EARTH_RADIUS + 1.0;
            }
            let pinvsq = 1.0 / init.posq;
            let tsi = 1.0 / (init.ao - sfour);
            self.eta = init.ao * self.ecco * tsi;
            let etasq = self.eta * self.eta;
            let eeta = self.ecco * self.eta;
            let psisq = (1.0 - etasq).abs();
            let coef = qzms24 * tsi.powi(4);
            let coef1 = coef / psisq.powf(3.5);
            let cc2 = coef1 * self.no
                * (init.ao * (1.0 + 1.5 * etasq + eeta * (4.0 + etasq))
                    + 0.375 * J2 * tsi / psisq * self.con41 * (8.0 + 3.0 * etasq * (8.0 + etasq)));
            self.cc1 = self.bstar * cc2;
            let mut cc3 = 0.0;
            if self.ecco > 1.0e-4 {
                cc3 = -2.0 * coef * tsi * j3oj2() * self.no * init.sinio / self.ecco;
            }
            self.x1mth2 = 1.0 - init.cosio2;
            self.cc4 = 2.0 * self.no * coef1 * init.ao * init.omeosq
                * (self.eta * (2.0 + 0.5 * etasq)
                    + self.ecco * (0.5 + 2.0 * etasq)
                    - J2 * tsi / (init.ao * psisq)
                        * (-3.0 * self.con41 * (1.0 - 2.0 * eeta + etasq * (1.5 - 0.5 * eeta))
                            + 0.75 * self.x1mth2 * (2.0 * etasq - eeta * (1.0 + etasq)) * (2.0 * self.argpo).cos()));
            self.cc5 = 2.0 * coef1 * init.ao * init.omeosq * (1.0 + 2.75 * (etasq + eeta) + eeta * etasq);
            let cosio4 = init.cosio2 * init.cosio2;
            let temp1 = 1.5 * J2 * pinvsq * self.no;
            let temp2 = 0.5 * temp1 * J2 * pinvsq;
            let temp3 = -0.46875 * J4 * pinvsq * pinvsq * self.no;
            self.mdot = self.no
                + 0.5 * temp1 * init.rteosq * self.con41
                + 0.0625 * temp2 * init.rteosq * (13.0 - 78.0 * init.cosio2 + 137.0 * cosio4);
            self.argpdot = -0.5 * temp1 * init.con42
                + 0.0625 * temp2 * (7.0 - 114.0 * init.cosio2 + 395.0 * cosio4)
                + temp3 * (3.0 - 36.0 * init.cosio2 + 49.0 * cosio4);
            let xhdot1 = -temp1 * init.cosio;
            self.nodedot = xhdot1
                + (0.5 * temp2 * (4.0 - 19.0 * init.cosio2) + 2.0 * temp3 * (3.0 - 7.0 * init.cosio2)) * init.cosio;
            let xpidot = self.argpdot + self.nodedot;
            self.omgcof = self.bstar * cc3 * self.argpo.cos();
            self.xmcof = 0.0;
            if self.ecco > 1.0e-4 {
                self.xmcof = -X2O3 * coef * self.bstar / eeta;
            }
            self.nodecf = 3.5 * init.omeosq * xhdot1 * self.cc1;
            self.t2cof = 1.5 * self.cc1;
            if (init.cosio + 1.0).abs() > 1.5e-12 {
                self.xlcof = -0.25 * j3oj2() * init.sinio * (3.0 + 5.0 * init.cosio) / (1.0 + init.cosio);
            } else {
                self.xlcof = -0.25 * j3oj2() * init.sinio * (3.0 + 5.0 * init.cosio) / 1.5e-12;
            }
            self.aycof = -0.5 * j3oj2() * init.sinio;
            let delmotemp = 1.0 + self.eta * self.mo.cos();
            self.delmo = delmotemp * delmotemp * delmotemp;
            self.sinmao = self.mo.sin();
            self.x7thm1 = 7.0 * init.cosio2 - 1.0;

            if 2.0 * PI / self.no >= 225.0 {
                self.method = 'd';
                self.isimp = 1;
                let deep = self.dscom();
                let (ep, inclp, nodep, argpp, mp) = self.dpper('y', self.ecco, self.inclo, self.nodeo, self.argpo, self.mo);
                self.ecco = ep;
                self.inclo = inclp;
                self.nodeo = nodep;
                self.argpo = argpp;
                self.mo = mp;
                self.dsinit(&deep, init.eccsq, xpidot);
            }
            if self.isimp != 1 {
                let cc1sq = self.cc1 * self.cc1;
                self.d2 = 4.0 * init.ao * tsi * cc1sq;
                let temp = self.d2 * tsi * self.cc1 / 3.0;
                self.d3 = (17.0 * init.ao + sfour) * temp;
                self.d4 = 0.5 * temp * init.ao * tsi * (221.0 * init.ao + 31.0 * sfour) * self.cc1;
                self.t3cof = self.d2 + 2.0 * cc1sq;
                self.t4cof = 0.25 * (3.0 * self.d3 + self.cc1 * (12.0 * self.d2 + 10.0 * cc1sq));
                self.t5cof = 0.2 * (3.0 * self.d4 + 12.0 * self.cc1 * self.d3 + 6.0 * self.d2 * self.d2 + 15.0 * cc1sq * (2.0 * self.d2 + cc1sq));
            }
        }
        self.sgp4(0.0);
    }

    /// Propagate by `tsince` minutes. Returns None on a Vallado error code.
    pub fn sgp4(&mut self, tsince: f64) -> Option<(Vec3, Vec3)> {
        const TEMP4: f64 = 1.5e-12;
        self.t = tsince;
        self.error = 0;

        let xmdf = self.mo + self.mdot * self.t;
        let argpdf = self.argpo + self.argpdot * self.t;
        let nodedf = self.nodeo + self.nodedot * self.t;
        let mut argpm = argpdf;
        let mut mm = xmdf;
        let t2 = self.t * self.t;
        let mut nodem = nodedf + self.nodecf * t2;
        let mut tempa = 1.0 - self.cc1 * self.t;
        let mut tempe = self.bstar * self.cc4 * self.t;
        let mut templ = self.t2cof * t2;

        if self.isimp != 1 {
            let delomg = self.omgcof * self.t;
            let delmtemp = 1.0 + self.eta * xmdf.cos();
            let delm = self.xmcof * (delmtemp * delmtemp * delmtemp - self.delmo);
            let temp = delomg + delm;
            mm = xmdf + temp;
            argpm = argpdf - temp;
            let t3 = t2 * self.t;
            let t4 = t3 * self.t;
            tempa = tempa - self.d2 * t2 - self.d3 * t3 - self.d4 * t4;
            tempe += self.bstar * self.cc5 * (mm.sin() - self.sinmao);
            templ = templ + self.t3cof * t3 + t4 * (self.t4cof + self.t * self.t5cof);
        }

        let mut nm = self.no;
        let mut em = self.ecco;
        let mut inclm = self.inclo;
        if self.method == 'd' {
            let (e, a, i, m, n, nn) = self.dspace(em, argpm, inclm, mm, nodem, nm);
            em = e;
            argpm = a;
            inclm = i;
            mm = m;
            nodem = n;
            nm = nn;
        }
        if nm <= 0.0 {
            self.error = 2;
            return None;
        }
        let am = (xke() / nm).powf(X2O3) * tempa * tempa;
        nm = xke() / am.powf(1.5);
        em -= tempe;
        if em >= 1.0 || em < -0.001 {
            self.error = 1;
            return None;
        }
        if em < 1.0e-6 {
            em = 1.0e-6;
        }

        mm += self.no * templ;
        let mut xlm = mm + argpm + nodem;
        nodem %= TWO_PI;
        argpm %= TWO_PI;
        xlm %= TWO_PI;
        mm = (xlm - argpm - nodem) % TWO_PI;

        let sinim = inclm.sin();
        let cosim = inclm.cos();

        let mut ep = em;
        let mut xincp = inclm;
        let mut argpp = argpm;
        let mut nodep = nodem;
        let mut mp = mm;
        let mut sinip = sinim;
        let mut cosip = cosim;

        if self.method == 'd' {
            let (e, i, n, a, m) = self.dpper('n', ep, xincp, nodep, argpp, mp);
            ep = e;
            xincp = i;
            nodep = n;
            argpp = a;
            mp = m;
            if xincp < 0.0 {
                xincp = -xincp;
                nodep += PI;
                argpp -= PI;
            }
            if ep < 0.0 || ep > 1.0 {
                self.error = 3;
                return None;
            }
        }

        if self.method == 'd' {
            sinip = xincp.sin();
            cosip = xincp.cos();
            self.aycof = -0.5 * j3oj2() * sinip;
            if (cosip + 1.0).abs() > 1.5e-12 {
                self.xlcof = -0.25 * j3oj2() * sinip * (3.0 + 5.0 * cosip) / (1.0 + cosip);
            } else {
                self.xlcof = -0.25 * j3oj2() * sinip * (3.0 + 5.0 * cosip) / TEMP4;
            }
        }

        let axnl = ep * argpp.cos();
        let mut temp = 1.0 / (am * (1.0 - ep * ep));
        let aynl = ep * argpp.sin() + temp * self.aycof;
        let xl = mp + argpp + nodep + temp * self.xlcof * axnl;

        let u = (xl - nodep) % TWO_PI;
        let mut eo1 = u;
        let mut tem5: f64 = 9999.9;
        let mut ktr = 1;
        let mut coseo1 = 0.0;
        let mut sineo1 = 0.0;
        while tem5.abs() >= 1.0e-12 && ktr <= 10 {
            sineo1 = eo1.sin();
            coseo1 = eo1.cos();
            tem5 = 1.0 - coseo1 * axnl - sineo1 * aynl;
            tem5 = (u - aynl * coseo1 + axnl * sineo1 - eo1) / tem5;
            if tem5.abs() >= 0.95 {
                tem5 = if tem5 > 0.0 { 0.95 } else { -0.95 };
            }
            eo1 += tem5;
            ktr += 1;
        }

        let ecose = axnl * coseo1 + aynl * sineo1;
        let esine = axnl * sineo1 - aynl * coseo1;
        let el2 = axnl * axnl + aynl * aynl;
        let pl = am * (1.0 - el2);
        if pl < 0.0 {
            self.error = 4;
            return None;
        }
        let rl = am * (1.0 - ecose);
        let rdotl = am.sqrt() * esine / rl;
        let rvdotl = pl.sqrt() / rl;
        let betal = (1.0 - el2).sqrt();
        temp = esine / (1.0 + betal);
        let sinu = am / rl * (sineo1 - aynl - axnl * temp);
        let cosu = am / rl * (coseo1 - axnl + aynl * temp);
        let mut su = sinu.atan2(cosu);
        let sin2u = (cosu + cosu) * sinu;
        let cos2u = 1.0 - 2.0 * sinu * sinu;
        temp = 1.0 / pl;
        let temp1 = 0.5 * J2 * temp;
        let temp2 = temp1 * temp;

        if self.method == 'd' {
            let cosisq = cosip * cosip;
            self.con41 = 3.0 * cosisq - 1.0;
            self.x1mth2 = 1.0 - cosisq;
            self.x7thm1 = 7.0 * cosisq - 1.0;
        }

        let mrt = rl * (1.0 - 1.5 * temp2 * betal * self.con41) + 0.5 * temp1 * self.x1mth2 * cos2u;
        if mrt < 1.0 {
            self.error = 6;
            return None;
        }
        su -= 0.25 * temp2 * self.x7thm1 * sin2u;
        let xnode = nodep + 1.5 * temp2 * cosip * sin2u;
        let xinc = xincp + 1.5 * temp2 * cosip * sinip * cos2u;
        let mvt = rdotl - nm * temp1 * self.x1mth2 * sin2u / xke();
        let rvdot = rvdotl + nm * temp1 * (self.x1mth2 * cos2u + 1.5 * self.con41) / xke();

        let sinsu = su.sin();
        let cossu = su.cos();
        let snod = xnode.sin();
        let cnod = xnode.cos();
        let sini = xinc.sin();
        let cosi = xinc.cos();
        let xmx = -snod * cosi;
        let xmy = cnod * cosi;
        let ux = xmx * sinsu + cnod * cossu;
        let uy = xmy * sinsu + snod * cossu;
        let uz = sini * sinsu;
        let vx = xmx * cossu - cnod * sinsu;
        let vy = xmy * cossu - snod * sinsu;
        let vz = sini * cossu;

        Some((
            Vec3 { x: mrt * ux * EARTH_RADIUS, y: mrt * uy * EARTH_RADIUS, z: mrt * uz * EARTH_RADIUS },
            Vec3 {
                x: (mvt * ux + rvdot * vx) * vkm_per_sec(),
                y: (mvt * uy + rvdot * vy) * vkm_per_sec(),
                z: (mvt * uz + rvdot * vz) * vkm_per_sec(),
            },
        ))
    }
}
