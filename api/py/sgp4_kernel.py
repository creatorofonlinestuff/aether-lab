"""Vallado SGP4/SDP4 propagation kernel (Python parity surface).

Mirrors src/sim/sgp4.ts against the shared fixture shared/sgp4-vectors.json:
near-Earth SGP4 for periods under 225 minutes and SDP4 (lunar-solar periodics
plus 12 h / 24 h geopotential resonance) for deep-space orbits.

The formulation follows Vallado, Crawford, Hujsak and Kelso, "Revisiting
Spacetrack Report #3" (AIAA 2006-6753). Units: km, km/s, rad, minutes.

Note: Python's ``%`` operator is a floored modulo, while the reference C
implementation uses ``fmod`` (remainder with the dividend's sign, as in
JavaScript, Go's math.Mod and Rust's ``%``). ``_fmod`` keeps the ports
bit-for-bit comparable.
"""

from __future__ import annotations

import math

PI = math.pi
TWO_PI = 2.0 * PI
DEG2RAD = PI / 180.0

MU = 398600.8  # km^3 / s^2
EARTH_RADIUS = 6378.135  # km
XKE = 60.0 / math.sqrt(EARTH_RADIUS * EARTH_RADIUS * EARTH_RADIUS / MU)
VKM_PER_SEC = EARTH_RADIUS * XKE / 60.0
TUMIN = 1.0 / XKE
J2 = 0.001082616
J3 = -0.00000253881
J4 = -0.00000165597
J3OJ2 = J3 / J2
X2O3 = 2.0 / 3.0
XPDOTP = 1440.0 / TWO_PI


def _fmod(value: float, modulus: float) -> float:
    """C-style remainder (sign of the dividend), matching fmod elsewhere."""
    return math.fmod(value, modulus)


def _days2mdhms(year, days):
    lmonth = [31, 29 if year % 4 == 0 else 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31]
    dayofyr = math.floor(days)
    i = 1
    inttemp = 0
    while dayofyr > inttemp + lmonth[i - 1] and i < 12:
        inttemp += lmonth[i - 1]
        i += 1
    mon = i
    day = dayofyr - inttemp
    temp = (days - dayofyr) * 24.0
    hr = math.floor(temp)
    temp = (temp - hr) * 60.0
    minute = math.floor(temp)
    sec = (temp - minute) * 60.0
    return mon, day, hr, minute, sec


def _jday(year, mon, day, hr, minute, sec):
    return (
        367.0 * year
        - math.floor(7 * (year + math.floor((mon + 9) / 12.0)) * 0.25)
        + math.floor(275 * mon / 9.0)
        + day
        + 1721013.5
        + ((sec / 60.0 + minute) / 60.0 + hr) / 24.0
    )


def _gstime(jdut1):
    tut1 = (jdut1 - 2451545.0) / 36525.0
    temp = (
        -6.2e-6 * tut1 * tut1 * tut1
        + 0.093104 * tut1 * tut1
        + (876600.0 * 3600 + 8640184.812866) * tut1
        + 67310.54841
    )
    temp = _fmod(temp * DEG2RAD / 240.0, TWO_PI)
    if temp < 0.0:
        temp += TWO_PI
    return temp


def twoline2satrec(line1, line2):
    """Parse a TLE pair and return an initialized SGP4 record (dict)."""
    epochyr = int(line1[18:20])
    epochdays = float(line1[20:32])
    bstar = float(f"{line1[53]}.{line1[54:59]}E{line1[59:61]}")
    inclo = float(line2[8:16]) * DEG2RAD
    nodeo = float(line2[17:25]) * DEG2RAD
    ecco = float("." + line2[26:33].replace(" ", "0"))
    argpo = float(line2[34:42]) * DEG2RAD
    mo = float(line2[43:51]) * DEG2RAD
    no = float(line2[52:63]) / XPDOTP
    year = epochyr + 2000 if epochyr < 57 else epochyr + 1900
    mon, day, hr, minute, sec = _days2mdhms(year, epochdays)
    jdsatepoch = _jday(year, mon, day, hr, minute, sec)
    record = {
        "error": 0,
        "bstar": bstar,
        "ecco": ecco,
        "argpo": argpo,
        "inclo": inclo,
        "mo": mo,
        "no": no,
        "nodeo": nodeo,
        "epochDays1950": jdsatepoch - 2433281.5,
    }
    _sgp4init(record)
    return record


def _initl(record):
    ecco = record["ecco"]
    inclo = record["inclo"]
    no = record["no"]
    eccsq = ecco * ecco
    omeosq = 1.0 - eccsq
    rteosq = math.sqrt(omeosq)
    cosio = math.cos(inclo)
    cosio2 = cosio * cosio
    ak = math.pow(XKE / no, X2O3)
    d1 = 0.75 * J2 * (3.0 * cosio2 - 1.0) / (rteosq * omeosq)
    delp = d1 / (ak * ak)
    adel = ak * (1.0 - delp * delp - delp * (1.0 / 3.0 + 134.0 * delp * delp / 81.0))
    delp = d1 / (adel * adel)
    no /= 1.0 + delp
    ao = math.pow(XKE / no, X2O3)
    sinio = math.sin(inclo)
    po = ao * omeosq
    con42 = 1.0 - 5.0 * cosio2
    con41 = -con42 - cosio2 - cosio2
    posq = po * po
    rp = ao * (1.0 - ecco)
    gsto = _gstime(record["epochDays1950"] + 2433281.5)
    return {
        "no": no, "ao": ao, "con41": con41, "con42": con42, "cosio": cosio,
        "cosio2": cosio2, "eccsq": eccsq, "omeosq": omeosq, "posq": posq,
        "rp": rp, "rteosq": rteosq, "sinio": sinio, "gsto": gsto,
    }


def _dscom(record):
    zes = 0.01675
    zel = 0.05490
    c1ss = 2.9864797e-6
    c1l = 4.7968065e-7
    zsinis = 0.39785416
    zcosis = 0.91744867
    zcosgs = 0.1945905
    zsings = -0.98088458

    nm = record["no"]
    em = record["ecco"]
    snodm = math.sin(record["nodeo"])
    cnodm = math.cos(record["nodeo"])
    sinomm = math.sin(record["argpo"])
    cosomm = math.cos(record["argpo"])
    sinim = math.sin(record["inclo"])
    cosim = math.cos(record["inclo"])
    emsq = em * em
    betasq = 1.0 - emsq
    rtemsq = math.sqrt(betasq)

    record["peo"] = 0.0
    record["pinco"] = 0.0
    record["plo"] = 0.0
    record["pgho"] = 0.0
    record["pho"] = 0.0

    day = record["epochDays1950"] + 18261.5 + record["t"] / 1440.0
    xnodce = _fmod(4.5236020 - 9.2422029e-4 * day, TWO_PI)
    stem = math.sin(xnodce)
    ctem = math.cos(xnodce)
    zcosil = 0.91375164 - 0.03568096 * ctem
    zsinil = math.sqrt(1.0 - zcosil * zcosil)
    zsinhl = 0.089683511 * stem / zsinil
    zcoshl = math.sqrt(1.0 - zsinhl * zsinhl)
    gam = 5.8351514 + 0.0019443680 * day
    zx = 0.39785416 * stem / zsinil
    zy = zcoshl * ctem + 0.91744867 * zsinhl * stem
    zx = math.atan2(zx, zy)
    zx += gam - xnodce
    zcosgl = math.cos(zx)
    zsingl = math.sin(zx)

    zcosg = zcosgs
    zsing = zsings
    zcosi = zcosis
    zsini = zsinis
    zcosh = cnodm
    zsinh = snodm
    cc = c1ss
    xnoi = 1.0 / nm

    ss1 = ss2 = ss3 = ss4 = ss5 = ss6 = ss7 = 0.0
    sz1 = sz2 = sz3 = sz11 = sz12 = sz13 = 0.0
    sz21 = sz22 = sz23 = sz31 = sz32 = sz33 = 0.0
    z1 = z2 = z3 = z11 = z13 = z21 = z23 = z31 = z33 = 0.0
    s1 = s2 = s3 = s4 = s5 = s6 = s7 = 0.0

    for lsflg in (1, 2):
        a1 = zcosg * zcosh + zsing * zcosi * zsinh
        a3 = -zsing * zcosh + zcosg * zcosi * zsinh
        a7 = -zcosg * zsinh + zsing * zcosi * zcosh
        a8 = zsing * zsini
        a9 = zsing * zsinh + zcosg * zcosi * zcosh
        a10 = zcosg * zsini
        a2 = cosim * a7 + sinim * a8
        a4 = cosim * a9 + sinim * a10
        a5 = -sinim * a7 + cosim * a8
        a6 = -sinim * a9 + cosim * a10
        x1 = a1 * cosomm + a2 * sinomm
        x2 = a3 * cosomm + a4 * sinomm
        x3 = -a1 * sinomm + a2 * cosomm
        x4 = -a3 * sinomm + a4 * cosomm
        x5 = a5 * sinomm
        x6 = a6 * sinomm
        x7 = a5 * cosomm
        x8 = a6 * cosomm
        z31 = 12.0 * x1 * x1 - 3.0 * x3 * x3
        z32 = 24.0 * x1 * x2 - 6.0 * x3 * x4
        z33 = 12.0 * x2 * x2 - 3.0 * x4 * x4
        z1 = 3.0 * (a1 * a1 + a2 * a2) + z31 * emsq
        z2 = 6.0 * (a1 * a3 + a2 * a4) + z32 * emsq
        z3 = 3.0 * (a3 * a3 + a4 * a4) + z33 * emsq
        z11 = -6.0 * a1 * a5 + emsq * (-24.0 * x1 * x7 - 6.0 * x3 * x5)
        z12 = -6.0 * (a1 * a6 + a3 * a5) + emsq * (-24.0 * (x2 * x7 + x1 * x8) + -6.0 * (x3 * x6 + x4 * x5))
        z13 = -6.0 * a3 * a6 + emsq * (-24.0 * x2 * x8 - 6.0 * x4 * x6)
        z21 = 6.0 * a2 * a5 + emsq * (24.0 * x1 * x5 - 6.0 * x3 * x7)
        z22 = 6.0 * (a4 * a5 + a2 * a6) + emsq * (24.0 * (x2 * x5 + x1 * x6) - 6.0 * (x4 * x7 + x3 * x8))
        z23 = 6.0 * a4 * a6 + emsq * (24.0 * x2 * x6 - 6.0 * x4 * x8)
        z1 = z1 + z1 + betasq * z31
        z2 = z2 + z2 + betasq * z32
        z3 = z3 + z3 + betasq * z33
        s3 = cc * xnoi
        s2 = -0.5 * s3 / rtemsq
        s4 = s3 * rtemsq
        s1 = -15.0 * em * s4
        s5 = x1 * x3 + x2 * x4
        s6 = x2 * x3 + x1 * x4
        s7 = x2 * x4 - x1 * x3
        if lsflg == 1:
            ss1, ss2, ss3, ss4, ss5, ss6, ss7 = s1, s2, s3, s4, s5, s6, s7
            sz1, sz2, sz3, sz11, sz12, sz13 = z1, z2, z3, z11, z12, z13
            sz21, sz22, sz23, sz31, sz32, sz33 = z21, z22, z23, z31, z32, z33
            zcosg = zcosgl
            zsing = zsingl
            zcosi = zcosil
            zsini = zsinil
            zcosh = zcoshl * cnodm + zsinhl * snodm
            zsinh = snodm * zcoshl - cnodm * zsinhl
            cc = c1l

    record["zmol"] = _fmod(4.7199672 + (0.22997150 * day - gam), TWO_PI)
    record["zmos"] = _fmod(6.2565837 + 0.017201977 * day, TWO_PI)

    record["se2"] = 2.0 * ss1 * ss6
    record["se3"] = 2.0 * ss1 * ss7
    record["si2"] = 2.0 * ss2 * sz12
    record["si3"] = 2.0 * ss2 * (sz13 - sz11)
    record["sl2"] = -2.0 * ss3 * sz2
    record["sl3"] = -2.0 * ss3 * (sz3 - sz1)
    record["sl4"] = -2.0 * ss3 * (-21.0 - 9.0 * emsq) * zes
    record["sgh2"] = 2.0 * ss4 * sz32
    record["sgh3"] = 2.0 * ss4 * (sz33 - sz31)
    record["sgh4"] = -18.0 * ss4 * zes
    record["sh2"] = -2.0 * ss2 * sz22
    record["sh3"] = -2.0 * ss2 * (sz23 - sz21)
    record["ee2"] = 2.0 * s1 * s6
    record["e3"] = 2.0 * s1 * s7
    record["xi2"] = 2.0 * s2 * z12
    record["xi3"] = 2.0 * s2 * (z13 - z11)
    record["xl2"] = -2.0 * s3 * z2
    record["xl3"] = -2.0 * s3 * (z3 - z1)
    record["xl4"] = -2.0 * s3 * (-21.0 - 9.0 * emsq) * zel
    record["xgh2"] = 2.0 * s4 * z32
    record["xgh3"] = 2.0 * s4 * (z33 - z31)
    record["xgh4"] = -18.0 * s4 * zel
    record["xh2"] = -2.0 * s2 * z22
    record["xh3"] = -2.0 * s2 * (z23 - z21)

    return {
        "snodm": snodm, "cnodm": cnodm, "sinim": sinim, "cosim": cosim,
        "sinomm": sinomm, "cosomm": cosomm, "em": em, "emsq": emsq,
        "s1": s1, "s2": s2, "s3": s3, "s4": s4, "s5": s5,
        "ss1": ss1, "ss2": ss2, "ss3": ss3, "ss4": ss4, "ss5": ss5,
        "sz1": sz1, "sz3": sz3, "sz11": sz11, "sz13": sz13,
        "sz21": sz21, "sz23": sz23, "sz31": sz31, "sz33": sz33,
        "nm": nm, "z1": z1, "z3": z3, "z11": z11, "z13": z13,
        "z21": z21, "z23": z23, "z31": z31, "z33": z33,
    }


def _dpper(record, init, ep, inclp, nodep, argpp, mp):
    zns = 1.19459e-5
    zes = 0.01675
    znl = 1.5835218e-4
    zel = 0.05490

    zm = record["zmos"] + zns * record["t"]
    if init == "y":
        zm = record["zmos"]
    zf = zm + 2.0 * zes * math.sin(zm)
    sinzf = math.sin(zf)
    f2 = 0.5 * sinzf * sinzf - 0.25
    f3 = -0.5 * sinzf * math.cos(zf)
    ses = record["se2"] * f2 + record["se3"] * f3
    sis = record["si2"] * f2 + record["si3"] * f3
    sls = record["sl2"] * f2 + record["sl3"] * f3 + record["sl4"] * sinzf
    sghs = record["sgh2"] * f2 + record["sgh3"] * f3 + record["sgh4"] * sinzf
    shs = record["sh2"] * f2 + record["sh3"] * f3
    zm = record["zmol"] + znl * record["t"]
    if init == "y":
        zm = record["zmol"]
    zf = zm + 2.0 * zel * math.sin(zm)
    sinzf = math.sin(zf)
    f2 = 0.5 * sinzf * sinzf - 0.25
    f3 = -0.5 * sinzf * math.cos(zf)
    sel = record["ee2"] * f2 + record["e3"] * f3
    sil = record["xi2"] * f2 + record["xi3"] * f3
    sll = record["xl2"] * f2 + record["xl3"] * f3 + record["xl4"] * sinzf
    sghl = record["xgh2"] * f2 + record["xgh3"] * f3 + record["xgh4"] * sinzf
    shll = record["xh2"] * f2 + record["xh3"] * f3
    pe = ses + sel
    pinc = sis + sil
    pl = sls + sll
    pgh = sghs + sghl
    ph = shs + shll

    if init == "n":
        pe -= record["peo"]
        pinc -= record["pinco"]
        pl -= record["plo"]
        pgh -= record["pgho"]
        ph -= record["pho"]
        inclp += pinc
        ep += pe
        sinip = math.sin(inclp)
        cosip = math.cos(inclp)
        if inclp >= 0.2:
            ph /= sinip
            pgh -= cosip * ph
            argpp += pgh
            nodep += ph
            mp += pl
        else:
            sinop = math.sin(nodep)
            cosop = math.cos(nodep)
            alfdp = sinip * sinop
            betdp = sinip * cosop
            dalf = ph * cosop + pinc * cosip * sinop
            dbet = -ph * sinop + pinc * cosip * cosop
            alfdp += dalf
            betdp += dbet
            nodep = _fmod(nodep, TWO_PI)
            xls = mp + argpp + cosip * nodep
            dls = pl + pgh - pinc * nodep * sinip
            xls += dls
            xnoh = nodep
            nodep = math.atan2(alfdp, betdp)
            if abs(xnoh - nodep) > PI:
                if nodep < xnoh:
                    nodep += TWO_PI
                else:
                    nodep -= TWO_PI
            mp += pl
            argpp = xls - mp - cosip * nodep
    return ep, inclp, nodep, argpp, mp


def _dsinit(record, deep, eccsq, xpidot):
    cosim = deep["cosim"]
    sinim = deep["sinim"]
    emsq = deep["emsq"]
    argpo = record["argpo"]
    s1, s2, s3, s4, s5 = deep["s1"], deep["s2"], deep["s3"], deep["s4"], deep["s5"]
    ss1, ss2, ss3, ss4, ss5 = deep["ss1"], deep["ss2"], deep["ss3"], deep["ss4"], deep["ss5"]
    sz1, sz3 = deep["sz1"], deep["sz3"]
    sz11, sz13, sz21, sz23 = deep["sz11"], deep["sz13"], deep["sz21"], deep["sz23"]
    sz31, sz33 = deep["sz31"], deep["sz33"]
    tc = 0.0
    gsto = record["gsto"]
    mo = record["mo"]
    mdot = record["mdot"]
    no = record["no"]
    nodeo = record["nodeo"]
    nodedot = record["nodedot"]
    z1, z3 = deep["z1"], deep["z3"]
    z11, z13, z21, z23 = deep["z11"], deep["z13"], deep["z21"], deep["z23"]
    z31, z33 = deep["z31"], deep["z33"]
    ecco = record["ecco"]

    em = deep["em"]
    inclm = record["inclo"]
    nm = deep["nm"]

    q22 = 1.7891679e-6
    q31 = 2.1460748e-6
    q33 = 2.2123015e-7
    root22 = 1.7891679e-6
    root44 = 7.3636953e-9
    root54 = 2.1765803e-9
    rptim = 4.37526908801129966e-3
    root32 = 3.7393792e-7
    root52 = 1.1428639e-7
    znl = 1.5835218e-4
    zns = 1.19459e-5

    record["irez"] = 0
    if 0.0052359877 > nm > 0.0034906585:
        record["irez"] = 1
    if 8.26e-3 <= nm <= 9.24e-3 and em >= 0.5:
        record["irez"] = 2

    ses = ss1 * zns * ss5
    sis = ss2 * zns * (sz11 + sz13)
    sls = -zns * ss3 * (sz1 + sz3 - 14.0 - 6.0 * emsq)
    sghs = ss4 * zns * (sz31 + sz33 - 6.0)
    shs = -zns * ss2 * (sz21 + sz23)
    if inclm < 5.2359877e-2 or inclm > PI - 5.2359877e-2:
        shs = 0.0
    if sinim != 0.0:
        shs /= sinim
    sgs = sghs - cosim * shs

    record["dedt"] = ses + s1 * znl * s5
    record["didt"] = sis + s2 * znl * (z11 + z13)
    record["dmdt"] = sls - znl * s3 * (z1 + z3 - 14.0 - 6.0 * emsq)
    sghl = s4 * znl * (z31 + z33 - 6.0)
    shll = -znl * s2 * (z21 + z23)
    if inclm < 5.2359877e-2 or inclm > PI - 5.2359877e-2:
        shll = 0.0
    record["domdt"] = sgs + sghl
    record["dnodt"] = shs
    if sinim != 0.0:
        record["domdt"] -= cosim / sinim * shll
        record["dnodt"] += shll / sinim

    theta = _fmod(gsto + tc * rptim, TWO_PI)
    em += record["dedt"] * record["t"]
    inclm += record["didt"] * record["t"]
    argpm = record["domdt"] * record["t"]
    nodem = record["dnodt"] * record["t"]
    mm = record["dmdt"] * record["t"]

    if record["irez"] != 0:
        aonv = math.pow(nm / XKE, X2O3)
        if record["irez"] == 2:
            cosisq = cosim * cosim
            emo = em
            em = ecco
            emsql = eccsq
            eoc = em * emsql
            if em <= 0.65:
                g211 = 3.616 - 13.2470 * em + 16.2900 * emsql
                g310 = -19.302 + 117.3900 * em - 228.4190 * emsql + 156.5910 * eoc
                g322 = -18.9068 + 109.7927 * em - 214.6334 * emsql + 146.5816 * eoc
                g410 = -41.122 + 242.6940 * em - 471.0940 * emsql + 313.9530 * eoc
                g422 = -146.407 + 841.8800 * em - 1629.014 * emsql + 1083.4350 * eoc
                g520 = -532.114 + 3017.977 * em - 5740.032 * emsql + 3708.2760 * eoc
            else:
                g211 = -72.099 + 331.819 * em - 508.738 * emsql + 266.724 * eoc
                g310 = -346.844 + 1582.851 * em - 2415.925 * emsql + 1246.113 * eoc
                g322 = -342.585 + 1554.908 * em - 2366.899 * emsql + 1215.972 * eoc
                g410 = -1052.797 + 4758.686 * em - 7193.992 * emsql + 3651.957 * eoc
                g422 = -3581.690 + 16178.110 * em - 24462.770 * emsql + 12422.520 * eoc
                if em > 0.715:
                    g520 = -5149.66 + 29936.92 * em - 54087.36 * emsql + 31324.56 * eoc
                else:
                    g520 = 1464.74 - 4664.75 * em + 3763.64 * emsql
            if em < 0.7:
                g533 = -919.22770 + 4988.6100 * em - 9064.7700 * emsql + 5542.21 * eoc
                g521 = -822.71072 + 4568.6173 * em - 8491.4146 * emsql + 5337.524 * eoc
                g532 = -853.66600 + 4690.2500 * em - 8624.7700 * emsql + 5341.4 * eoc
            else:
                g533 = -37995.780 + 161616.52 * em - 229838.20 * emsql + 109377.94 * eoc
                g521 = -51752.104 + 218913.95 * em - 309468.16 * emsql + 146349.42 * eoc
                g532 = -40023.880 + 170470.89 * em - 242699.48 * emsql + 115605.82 * eoc
            g201 = -0.306 - (em - 0.64) * 0.440
            sini2 = sinim * sinim
            f220 = 0.75 * (1.0 + 2.0 * cosim + cosisq)
            f221 = 1.5 * sini2
            f321 = 1.875 * sinim * (1.0 - 2.0 * cosim - 3.0 * cosisq)
            f322 = -1.875 * sinim * (1.0 + 2.0 * cosim - 3.0 * cosisq)
            f441 = 35.0 * sini2 * f220
            f442 = 39.3750 * sini2 * sini2
            f522 = 9.84375 * sinim * (sini2 * (1.0 - 2.0 * cosim - 5.0 * cosisq) + 0.33333333 * (-2.0 + 4.0 * cosim + 6.0 * cosisq))
            f523 = sinim * (4.92187512 * sini2 * (-2.0 - 4.0 * cosim + 10.0 * cosisq) + 6.56250012 * (1.0 + 2.0 * cosim - 3.0 * cosisq))
            f542 = 29.53125 * sinim * (2.0 - 8.0 * cosim + cosisq * (-12.0 + 8.0 * cosim + 10.0 * cosisq))
            f543 = 29.53125 * sinim * (-2.0 - 8.0 * cosim + cosisq * (12.0 + 8.0 * cosim - 10.0 * cosisq))
            xno2 = nm * nm
            ainv2 = aonv * aonv
            temp1 = 3.0 * xno2 * ainv2
            temp = temp1 * root22
            record["d2201"] = temp * f220 * g201
            record["d2211"] = temp * f221 * g211
            temp1 *= aonv
            temp = temp1 * root32
            record["d3210"] = temp * f321 * g310
            record["d3222"] = temp * f322 * g322
            temp1 *= aonv
            temp = 2.0 * temp1 * root44
            record["d4410"] = temp * f441 * g410
            record["d4422"] = temp * f442 * g422
            temp1 *= aonv
            temp = temp1 * root52
            record["d5220"] = temp * f522 * g520
            record["d5232"] = temp * f523 * g532
            temp = 2.0 * temp1 * root54
            record["d5421"] = temp * f542 * g521
            record["d5433"] = temp * f543 * g533
            record["xlamo"] = _fmod(mo + nodeo + nodeo - (theta + theta), TWO_PI)
            record["xfact"] = mdot + record["dmdt"] + 2.0 * (nodedot + record["dnodt"] - rptim) - no
            em = emo
        if record["irez"] == 1:
            g200 = 1.0 + emsq * (-2.5 + 0.8125 * emsq)
            g310 = 1.0 + 2.0 * emsq
            g300 = 1.0 + emsq * (-6.0 + 6.60937 * emsq)
            f220 = 0.75 * (1.0 + cosim) * (1.0 + cosim)
            f311 = 0.9375 * sinim * sinim * (1.0 + 3.0 * cosim) - 0.75 * (1.0 + cosim)
            f330 = 1.0 + cosim
            f330 *= 1.875 * f330 * f330
            record["del1"] = 3.0 * nm * nm * aonv * aonv
            record["del2"] = 2.0 * record["del1"] * f220 * g200 * q22
            record["del3"] = 3.0 * record["del1"] * f330 * g300 * q33 * aonv
            record["del1"] = record["del1"] * f311 * g310 * q31 * aonv
            record["xlamo"] = _fmod(mo + nodeo + argpo - theta, TWO_PI)
            record["xfact"] = mdot + xpidot + record["dmdt"] + record["domdt"] + record["dnodt"] - (no + rptim)
        record["xli"] = record["xlamo"]
        record["xni"] = no
        record["atime"] = 0.0


def _dspace(record, em, argpm, inclm, mm, nodem, nm):
    fasx2 = 0.13130908
    fasx4 = 2.8843198
    fasx6 = 0.37448087
    g22 = 5.7686396
    g32 = 0.95240898
    g44 = 1.8014998
    g52 = 1.0508330
    g54 = 4.4108898
    rptim = 4.37526908801129966e-3
    stepp = 720.0
    stepn = -720.0
    step2 = 259200.0
    dndt = 0.0
    ft = 0.0
    xndt = 0.0
    xldot = 0.0
    xnddt = 0.0

    theta = _fmod(record["gsto"] + record["t"] * rptim, TWO_PI)
    em += record["dedt"] * record["t"]
    inclm += record["didt"] * record["t"]
    argpm += record["domdt"] * record["t"]
    nodem += record["dnodt"] * record["t"]
    mm += record["dmdt"] * record["t"]

    if record["irez"] != 0:
        if record["atime"] == 0.0 or record["t"] * record["atime"] <= 0.0 or abs(record["t"]) < abs(record["atime"]):
            record["atime"] = 0.0
            record["xni"] = record["no"]
            record["xli"] = record["xlamo"]
        delt = stepp if record["t"] > 0.0 else stepn
        iretn = 381
        while iretn == 381:
            if record["irez"] != 2:
                xndt = (
                    record["del1"] * math.sin(record["xli"] - fasx2)
                    + record["del2"] * math.sin(2.0 * (record["xli"] - fasx4))
                    + record["del3"] * math.sin(3.0 * (record["xli"] - fasx6))
                )
                xldot = record["xni"] + record["xfact"]
                xnddt = (
                    record["del1"] * math.cos(record["xli"] - fasx2)
                    + 2.0 * record["del2"] * math.cos(2.0 * (record["xli"] - fasx4))
                    + 3.0 * record["del3"] * math.cos(3.0 * (record["xli"] - fasx6))
                )
                xnddt *= xldot
            else:
                xomi = record["argpo"] + record["argpdot"] * record["atime"]
                x2omi = xomi + xomi
                x2li = record["xli"] + record["xli"]
                xndt = (
                    record["d2201"] * math.sin(x2omi + record["xli"] - g22)
                    + record["d2211"] * math.sin(record["xli"] - g22)
                    + record["d3210"] * math.sin(xomi + record["xli"] - g32)
                    + record["d3222"] * math.sin(-xomi + record["xli"] - g32)
                    + record["d4410"] * math.sin(x2omi + x2li - g44)
                    + record["d4422"] * math.sin(x2li - g44)
                    + record["d5220"] * math.sin(xomi + record["xli"] - g52)
                    + record["d5232"] * math.sin(-xomi + record["xli"] - g52)
                    + record["d5421"] * math.sin(xomi + x2li - g54)
                    + record["d5433"] * math.sin(-xomi + x2li - g54)
                )
                xldot = record["xni"] + record["xfact"]
                xnddt = (
                    record["d2201"] * math.cos(x2omi + record["xli"] - g22)
                    + record["d2211"] * math.cos(record["xli"] - g22)
                    + record["d3210"] * math.cos(xomi + record["xli"] - g32)
                    + record["d3222"] * math.cos(-xomi + record["xli"] - g32)
                    + record["d5220"] * math.cos(xomi + record["xli"] - g52)
                    + record["d5232"] * math.cos(-xomi + record["xli"] - g52)
                    + 2.0 * (
                        record["d4410"] * math.cos(x2omi + x2li - g44)
                        + record["d4422"] * math.cos(x2li - g44)
                        + record["d5421"] * math.cos(xomi + x2li - g54)
                        + record["d5433"] * math.cos(-xomi + x2li - g54)
                    )
                )
                xnddt *= xldot
            if abs(record["t"] - record["atime"]) >= stepp:
                iretn = 381
            else:
                ft = record["t"] - record["atime"]
                iretn = 0
            if iretn == 381:
                record["xli"] += xldot * delt + xndt * step2
                record["xni"] += xndt * delt + xnddt * step2
                record["atime"] += delt
        nm = record["xni"] + xndt * ft + xnddt * ft * ft * 0.5
        xl = record["xli"] + xldot * ft + xndt * ft * ft * 0.5
        if record["irez"] != 1:
            mm = xl - 2.0 * nodem + 2.0 * theta
            dndt = nm - record["no"]
        else:
            mm = xl - nodem - argpm + theta
            dndt = nm - record["no"]
        nm = record["no"] + dndt
    return em, argpm, inclm, mm, nodem, nm


def _sgp4init(record):
    for key in (
        "aycof", "con41", "cc1", "cc4", "cc5", "d2", "d3", "d4", "delmo", "eta",
        "argpdot", "omgcof", "sinmao", "t2cof", "t3cof", "t4cof", "t5cof",
        "x1mth2", "x7thm1", "mdot", "nodedot", "xlcof", "xmcof", "nodecf",
        "d2201", "d2211", "d3210", "d3222", "d4410", "d4422", "d5220", "d5232",
        "d5421", "d5433", "dedt", "del1", "del2", "del3", "didt", "dmdt",
        "dnodt", "domdt", "e3", "ee2", "peo", "pgho", "pho", "pinco", "plo",
        "se2", "se3", "sgh2", "sgh3", "sgh4", "sh2", "sh3", "si2", "si3",
        "sl2", "sl3", "sl4", "gsto", "xfact", "xgh2", "xgh3", "xgh4", "xh2",
        "xh3", "xi2", "xi3", "xl2", "xl3", "xl4", "xlamo", "zmol", "zmos",
        "atime", "xli", "xni",
    ):
        record[key] = 0.0
    record["isimp"] = 0
    record["method"] = "n"
    record["irez"] = 0
    record["t"] = 0.0

    ss = 78.0 / EARTH_RADIUS + 1.0
    qzms2ttemp = (120.0 - 78.0) / EARTH_RADIUS
    qzms2t = qzms2ttemp * qzms2ttemp * qzms2ttemp * qzms2ttemp

    init = _initl(record)
    record["no"] = init["no"]
    record["con41"] = init["con41"]
    record["gsto"] = init["gsto"]
    a = math.pow(record["no"] * TUMIN, -2.0 / 3.0)
    record["error"] = 0

    if init["omeosq"] >= 0.0 or record["no"] >= 0.0:
        record["isimp"] = 0
        if init["rp"] < 220.0 / EARTH_RADIUS + 1.0:
            record["isimp"] = 1
        sfour = ss
        qzms24 = qzms2t
        perige = (init["rp"] - 1.0) * EARTH_RADIUS
        if perige < 156.0:
            sfour = perige - 78.0
            if perige < 98.0:
                sfour = 20.0
            qzms24temp = (120.0 - sfour) / EARTH_RADIUS
            qzms24 = qzms24temp * qzms24temp * qzms24temp * qzms24temp
            sfour = sfour / EARTH_RADIUS + 1.0
        pinvsq = 1.0 / init["posq"]
        tsi = 1.0 / (init["ao"] - sfour)
        record["eta"] = init["ao"] * record["ecco"] * tsi
        etasq = record["eta"] * record["eta"]
        eeta = record["ecco"] * record["eta"]
        psisq = abs(1.0 - etasq)
        coef = qzms24 * math.pow(tsi, 4.0)
        coef1 = coef / math.pow(psisq, 3.5)
        cc2 = coef1 * record["no"] * (
            init["ao"] * (1.0 + 1.5 * etasq + eeta * (4.0 + etasq))
            + 0.375 * J2 * tsi / psisq * record["con41"] * (8.0 + 3.0 * etasq * (8.0 + etasq))
        )
        record["cc1"] = record["bstar"] * cc2
        cc3 = 0.0
        if record["ecco"] > 1.0e-4:
            cc3 = -2.0 * coef * tsi * J3OJ2 * record["no"] * init["sinio"] / record["ecco"]
        record["x1mth2"] = 1.0 - init["cosio2"]
        record["cc4"] = 2.0 * record["no"] * coef1 * init["ao"] * init["omeosq"] * (
            record["eta"] * (2.0 + 0.5 * etasq)
            + record["ecco"] * (0.5 + 2.0 * etasq)
            - J2 * tsi / (init["ao"] * psisq) * (
                -3.0 * record["con41"] * (1.0 - 2.0 * eeta + etasq * (1.5 - 0.5 * eeta))
                + 0.75 * record["x1mth2"] * (2.0 * etasq - eeta * (1.0 + etasq)) * math.cos(2.0 * record["argpo"])
            )
        )
        record["cc5"] = 2.0 * coef1 * init["ao"] * init["omeosq"] * (1.0 + 2.75 * (etasq + eeta) + eeta * etasq)
        cosio4 = init["cosio2"] * init["cosio2"]
        temp1 = 1.5 * J2 * pinvsq * record["no"]
        temp2 = 0.5 * temp1 * J2 * pinvsq
        temp3 = -0.46875 * J4 * pinvsq * pinvsq * record["no"]
        record["mdot"] = (
            record["no"]
            + 0.5 * temp1 * init["rteosq"] * record["con41"]
            + 0.0625 * temp2 * init["rteosq"] * (13.0 - 78.0 * init["cosio2"] + 137.0 * cosio4)
        )
        record["argpdot"] = (
            -0.5 * temp1 * init["con42"]
            + 0.0625 * temp2 * (7.0 - 114.0 * init["cosio2"] + 395.0 * cosio4)
            + temp3 * (3.0 - 36.0 * init["cosio2"] + 49.0 * cosio4)
        )
        xhdot1 = -temp1 * init["cosio"]
        record["nodedot"] = xhdot1 + (0.5 * temp2 * (4.0 - 19.0 * init["cosio2"]) + 2.0 * temp3 * (3.0 - 7.0 * init["cosio2"])) * init["cosio"]
        xpidot = record["argpdot"] + record["nodedot"]
        record["omgcof"] = record["bstar"] * cc3 * math.cos(record["argpo"])
        record["xmcof"] = 0.0
        if record["ecco"] > 1.0e-4:
            record["xmcof"] = -X2O3 * coef * record["bstar"] / eeta
        record["nodecf"] = 3.5 * init["omeosq"] * xhdot1 * record["cc1"]
        record["t2cof"] = 1.5 * record["cc1"]
        if abs(init["cosio"] + 1.0) > 1.5e-12:
            record["xlcof"] = -0.25 * J3OJ2 * init["sinio"] * (3.0 + 5.0 * init["cosio"]) / (1.0 + init["cosio"])
        else:
            record["xlcof"] = -0.25 * J3OJ2 * init["sinio"] * (3.0 + 5.0 * init["cosio"]) / 1.5e-12
        record["aycof"] = -0.5 * J3OJ2 * init["sinio"]
        delmotemp = 1.0 + record["eta"] * math.cos(record["mo"])
        record["delmo"] = delmotemp * delmotemp * delmotemp
        record["sinmao"] = math.sin(record["mo"])
        record["x7thm1"] = 7.0 * init["cosio2"] - 1.0

        if 2.0 * PI / record["no"] >= 225.0:
            record["method"] = "d"
            record["isimp"] = 1
            deep = _dscom(record)
            ep, inclp, nodep, argpp, mp = _dpper(record, "y", record["ecco"], record["inclo"], record["nodeo"], record["argpo"], record["mo"])
            record["ecco"] = ep
            record["inclo"] = inclp
            record["nodeo"] = nodep
            record["argpo"] = argpp
            record["mo"] = mp
            _dsinit(record, deep, init["eccsq"], xpidot)

        if record["isimp"] != 1:
            cc1sq = record["cc1"] * record["cc1"]
            record["d2"] = 4.0 * init["ao"] * tsi * cc1sq
            temp = record["d2"] * tsi * record["cc1"] / 3.0
            record["d3"] = (17.0 * init["ao"] + sfour) * temp
            record["d4"] = 0.5 * temp * init["ao"] * tsi * (221.0 * init["ao"] + 31.0 * sfour) * record["cc1"]
            record["t3cof"] = record["d2"] + 2.0 * cc1sq
            record["t4cof"] = 0.25 * (3.0 * record["d3"] + record["cc1"] * (12.0 * record["d2"] + 10.0 * cc1sq))
            record["t5cof"] = 0.2 * (3.0 * record["d4"] + 12.0 * record["cc1"] * record["d3"] + 6.0 * record["d2"] * record["d2"] + 15.0 * cc1sq * (2.0 * record["d2"] + cc1sq))
    sgp4(record, 0.0)


def sgp4(record, tsince):
    """Propagate ``record`` by ``tsince`` minutes; returns ((r), (v)) or None."""
    temp4 = 1.5e-12
    record["t"] = tsince
    record["error"] = 0

    xmdf = record["mo"] + record["mdot"] * record["t"]
    argpdf = record["argpo"] + record["argpdot"] * record["t"]
    nodedf = record["nodeo"] + record["nodedot"] * record["t"]
    argpm = argpdf
    mm = xmdf
    t2 = record["t"] * record["t"]
    nodem = nodedf + record["nodecf"] * t2
    tempa = 1.0 - record["cc1"] * record["t"]
    tempe = record["bstar"] * record["cc4"] * record["t"]
    templ = record["t2cof"] * t2

    if record["isimp"] != 1:
        delomg = record["omgcof"] * record["t"]
        delmtemp = 1.0 + record["eta"] * math.cos(xmdf)
        delm = record["xmcof"] * (delmtemp * delmtemp * delmtemp - record["delmo"])
        temp = delomg + delm
        mm = xmdf + temp
        argpm = argpdf - temp
        t3 = t2 * record["t"]
        t4 = t3 * record["t"]
        tempa = tempa - record["d2"] * t2 - record["d3"] * t3 - record["d4"] * t4
        tempe += record["bstar"] * record["cc5"] * (math.sin(mm) - record["sinmao"])
        templ = templ + record["t3cof"] * t3 + t4 * (record["t4cof"] + record["t"] * record["t5cof"])

    nm = record["no"]
    em = record["ecco"]
    inclm = record["inclo"]
    if record["method"] == "d":
        em, argpm, inclm, mm, nodem, nm = _dspace(record, em, argpm, inclm, mm, nodem, nm)
    if nm <= 0.0:
        record["error"] = 2
        return None
    am = math.pow(XKE / nm, X2O3) * tempa * tempa
    nm = XKE / math.pow(am, 1.5)
    em -= tempe
    if em >= 1.0 or em < -0.001:
        record["error"] = 1
        return None
    if em < 1.0e-6:
        em = 1.0e-6

    mm += record["no"] * templ
    xlm = mm + argpm + nodem
    nodem = _fmod(nodem, TWO_PI)
    argpm = _fmod(argpm, TWO_PI)
    xlm = _fmod(xlm, TWO_PI)
    mm = _fmod(xlm - argpm - nodem, TWO_PI)

    sinim = math.sin(inclm)
    cosim = math.cos(inclm)

    ep = em
    xincp = inclm
    argpp = argpm
    nodep = nodem
    mp = mm
    sinip = sinim
    cosip = cosim

    if record["method"] == "d":
        ep, xincp, nodep, argpp, mp = _dpper(record, "n", ep, xincp, nodep, argpp, mp)
        if xincp < 0.0:
            xincp = -xincp
            nodep += PI
            argpp -= PI
        if ep < 0.0 or ep > 1.0:
            record["error"] = 3
            return None

    if record["method"] == "d":
        sinip = math.sin(xincp)
        cosip = math.cos(xincp)
        record["aycof"] = -0.5 * J3OJ2 * sinip
        if abs(cosip + 1.0) > 1.5e-12:
            record["xlcof"] = -0.25 * J3OJ2 * sinip * (3.0 + 5.0 * cosip) / (1.0 + cosip)
        else:
            record["xlcof"] = -0.25 * J3OJ2 * sinip * (3.0 + 5.0 * cosip) / temp4

    axnl = ep * math.cos(argpp)
    temp = 1.0 / (am * (1.0 - ep * ep))
    aynl = ep * math.sin(argpp) + temp * record["aycof"]
    xl = mp + argpp + nodep + temp * record["xlcof"] * axnl

    u = _fmod(xl - nodep, TWO_PI)
    eo1 = u
    tem5 = 9999.9
    ktr = 1
    coseo1 = 0.0
    sineo1 = 0.0
    while abs(tem5) >= 1.0e-12 and ktr <= 10:
        sineo1 = math.sin(eo1)
        coseo1 = math.cos(eo1)
        tem5 = 1.0 - coseo1 * axnl - sineo1 * aynl
        tem5 = (u - aynl * coseo1 + axnl * sineo1 - eo1) / tem5
        if abs(tem5) >= 0.95:
            tem5 = 0.95 if tem5 > 0.0 else -0.95
        eo1 += tem5
        ktr += 1

    ecose = axnl * coseo1 + aynl * sineo1
    esine = axnl * sineo1 - aynl * coseo1
    el2 = axnl * axnl + aynl * aynl
    pl = am * (1.0 - el2)
    if pl < 0.0:
        record["error"] = 4
        return None
    rl = am * (1.0 - ecose)
    rdotl = math.sqrt(am) * esine / rl
    rvdotl = math.sqrt(pl) / rl
    betal = math.sqrt(1.0 - el2)
    temp = esine / (1.0 + betal)
    sinu = am / rl * (sineo1 - aynl - axnl * temp)
    cosu = am / rl * (coseo1 - axnl + aynl * temp)
    su = math.atan2(sinu, cosu)
    sin2u = (cosu + cosu) * sinu
    cos2u = 1.0 - 2.0 * sinu * sinu
    temp = 1.0 / pl
    temp1 = 0.5 * J2 * temp
    temp2 = temp1 * temp

    if record["method"] == "d":
        cosisq = cosip * cosip
        record["con41"] = 3.0 * cosisq - 1.0
        record["x1mth2"] = 1.0 - cosisq
        record["x7thm1"] = 7.0 * cosisq - 1.0

    mrt = rl * (1.0 - 1.5 * temp2 * betal * record["con41"]) + 0.5 * temp1 * record["x1mth2"] * cos2u
    if mrt < 1.0:
        record["error"] = 6
        return None
    su -= 0.25 * temp2 * record["x7thm1"] * sin2u
    xnode = nodep + 1.5 * temp2 * cosip * sin2u
    xinc = xincp + 1.5 * temp2 * cosip * sinip * cos2u
    mvt = rdotl - nm * temp1 * record["x1mth2"] * sin2u / XKE
    rvdot = rvdotl + nm * temp1 * (record["x1mth2"] * cos2u + 1.5 * record["con41"]) / XKE

    sinsu = math.sin(su)
    cossu = math.cos(su)
    snod = math.sin(xnode)
    cnod = math.cos(xnode)
    sini = math.sin(xinc)
    cosi = math.cos(xinc)
    xmx = -snod * cosi
    xmy = cnod * cosi
    ux = xmx * sinsu + cnod * cossu
    uy = xmy * sinsu + snod * cossu
    uz = sini * sinsu
    vx = xmx * cossu - cnod * sinsu
    vy = xmy * cossu - snod * sinsu
    vz = sini * cossu

    r = (mrt * ux * EARTH_RADIUS, mrt * uy * EARTH_RADIUS, mrt * uz * EARTH_RADIUS)
    v = ((mvt * ux + rvdot * vx) * VKM_PER_SEC, (mvt * uy + rvdot * vy) * VKM_PER_SEC, (mvt * uz + rvdot * vz) * VKM_PER_SEC)
    return r, v


def is_deep_space(record):
    return record["method"] == "d"
