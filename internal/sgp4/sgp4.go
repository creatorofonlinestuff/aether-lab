// Package sgp4 implements the Vallado SGP4/SDP4 orbit propagator.
//
// It is a port of the reference formulation in Vallado, Crawford, Hujsak and
// Kelso, "Revisiting Spacetrack Report #3" (AIAA 2006-6753): near-Earth SGP4
// for periods under 225 minutes and SDP4 (lunar-solar periodics plus 12 h /
// 24 h geopotential resonance) for deep-space orbits. The TypeScript, Python
// and Rust kernels in this repository are bit-comparable ports checked against
// shared/sgp4-vectors.json.
//
// Units: km, km/s, rad, minutes.
package sgp4

import (
	"math"
	"strconv"
	"strings"
)

const (
	pi          = math.Pi
	twoPi       = 2 * pi
	deg2rad     = pi / 180
	mu          = 398600.8
	earthRadius = 6378.135
	j2          = 0.001082616
	j3          = -0.00000253881
	j4          = -0.00000165597
	x2o3        = 2.0 / 3.0
)

var (
	xke     = 60.0 / math.Sqrt(earthRadius*earthRadius*earthRadius/mu)
	vkmPerS = earthRadius * xke / 60.0
	tumin   = 1.0 / xke
	j3oj2   = j3 / j2
	xpdotp  = 1440.0 / twoPi
)

// Vec3 is a position (km) or velocity (km/s).
type Vec3 struct {
	X, Y, Z float64
}

// Record is the full SGP4/SDP4 state, mirroring Vallado's elsetrec.
type Record struct {
	Error         int
	Bstar         float64
	Ecco          float64
	Argpo         float64
	Inclo         float64
	Mo            float64
	No            float64
	Nodeo         float64
	EpochDays1950 float64

	Isimp    int
	Method   byte
	Aycof    float64
	Con41    float64
	Cc1      float64
	Cc4      float64
	Cc5      float64
	D2       float64
	D3       float64
	D4       float64
	Delmo    float64
	Eta      float64
	Argpdot  float64
	Omgcof   float64
	Sinmao   float64
	T        float64
	T2cof    float64
	T3cof    float64
	T4cof    float64
	T5cof    float64
	X1mth2   float64
	X7thm1   float64
	Mdot     float64
	Nodedot  float64
	Xlcof    float64
	Xmcof    float64
	Nodecf   float64

	Irez   int
	D2201  float64
	D2211  float64
	D3210  float64
	D3222  float64
	D4410  float64
	D4422  float64
	D5220  float64
	D5232  float64
	D5421  float64
	D5433  float64
	Dedt   float64
	Del1   float64
	Del2   float64
	Del3   float64
	Didt   float64
	Dmdt   float64
	Dnodt  float64
	Domdt  float64
	E3     float64
	Ee2    float64
	Peo    float64
	Pgho   float64
	Pho    float64
	Pinco  float64
	Plo    float64
	Se2    float64
	Se3    float64
	Sgh2   float64
	Sgh3   float64
	Sgh4   float64
	Sh2    float64
	Sh3    float64
	Si2    float64
	Si3    float64
	Sl2    float64
	Sl3    float64
	Sl4    float64
	Gsto   float64
	Xfact  float64
	Xgh2   float64
	Xgh3   float64
	Xgh4   float64
	Xh2    float64
	Xh3    float64
	Xi2    float64
	Xi3    float64
	Xl2    float64
	Xl3    float64
	Xl4    float64
	Xlamo  float64
	Zmol   float64
	Zmos   float64
	Atime  float64
	Xli    float64
	Xni    float64
}

func days2mdhms(year int, days float64) (mon, day, hr, minute int, sec float64) {
	leap := 28
	if year%4 == 0 {
		leap = 29
	}
	lmonth := [12]int{31, leap, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31}
	dayofyr := int(math.Floor(days))
	i := 1
	inttemp := 0
	for dayofyr > inttemp+lmonth[i-1] && i < 12 {
		inttemp += lmonth[i-1]
		i++
	}
	mon = i
	day = dayofyr - inttemp
	temp := (days - float64(dayofyr)) * 24.0
	hr = int(math.Floor(temp))
	temp = (temp - float64(hr)) * 60.0
	minute = int(math.Floor(temp))
	sec = (temp - float64(minute)) * 60.0
	return
}

func jday(year, mon, day, hr, minute int, sec float64) float64 {
	return 367.0*float64(year) -
		math.Floor(7*(float64(year)+math.Floor((float64(mon)+9)/12.0))*0.25) +
		math.Floor(275*float64(mon)/9.0) +
		float64(day) + 1721013.5 +
		((sec/60.0+float64(minute))/60.0+float64(hr))/24.0
}

func gstime(jdut1 float64) float64 {
	tut1 := (jdut1 - 2451545.0) / 36525.0
	temp := -6.2e-6*tut1*tut1*tut1 + 0.093104*tut1*tut1 +
		(876600.0*3600+8640184.812866)*tut1 + 67310.54841
	temp = math.Mod(temp*deg2rad/240.0, twoPi)
	if temp < 0 {
		temp += twoPi
	}
	return temp
}

// TwoLine2Satrec parses a TLE pair and returns an initialized record.
func TwoLine2Satrec(line1, line2 string) *Record {
	epochyr, _ := strconv.Atoi(strings.TrimSpace(line1[18:20]))
	epochdays, _ := strconv.ParseFloat(strings.TrimSpace(line1[20:32]), 64)
	bstar, _ := strconv.ParseFloat(strings.TrimSpace(line1[53:54]+"."+line1[54:59]+"E"+line1[59:61]), 64)
	inclo, _ := strconv.ParseFloat(strings.TrimSpace(line2[8:16]), 64)
	nodeo, _ := strconv.ParseFloat(strings.TrimSpace(line2[17:25]), 64)
	ecco, _ := strconv.ParseFloat("."+strings.ReplaceAll(line2[26:33], " ", "0"), 64)
	argpo, _ := strconv.ParseFloat(strings.TrimSpace(line2[34:42]), 64)
	mo, _ := strconv.ParseFloat(strings.TrimSpace(line2[43:51]), 64)
	no, _ := strconv.ParseFloat(strings.TrimSpace(line2[52:63]), 64)
	year := epochyr + 2000
	if epochyr >= 57 {
		year = epochyr + 1900
	}
	mon, day, hr, minute, sec := days2mdhms(year, epochdays)
	record := &Record{
		Bstar:         bstar,
		Ecco:          ecco,
		Argpo:         argpo * deg2rad,
		Inclo:         inclo * deg2rad,
		Mo:            mo * deg2rad,
		No:            no / xpdotp,
		Nodeo:         nodeo * deg2rad,
		EpochDays1950: jday(year, mon, day, hr, minute, sec) - 2433281.5,
	}
	record.sgp4init()
	return record
}

type initlResult struct {
	no, ao, con41, con42, cosio, cosio2, eccsq, omeosq, posq, rp, rteosq, sinio, gsto float64
}

func initl(record *Record) initlResult {
	ecco := record.Ecco
	no := record.No
	eccsq := ecco * ecco
	omeosq := 1.0 - eccsq
	rteosq := math.Sqrt(omeosq)
	cosio := math.Cos(record.Inclo)
	cosio2 := cosio * cosio
	ak := math.Pow(xke/no, x2o3)
	d1 := 0.75 * j2 * (3.0*cosio2 - 1.0) / (rteosq * omeosq)
	del := d1 / (ak * ak)
	adel := ak * (1.0 - del*del - del*(1.0/3.0+134.0*del*del/81.0))
	del = d1 / (adel * adel)
	no /= 1.0 + del
	ao := math.Pow(xke/no, x2o3)
	sinio := math.Sin(record.Inclo)
	po := ao * omeosq
	con42 := 1.0 - 5.0*cosio2
	con41 := -con42 - cosio2 - cosio2
	posq := po * po
	rp := ao * (1.0 - ecco)
	gsto := gstime(record.EpochDays1950 + 2433281.5)
	return initlResult{no, ao, con41, con42, cosio, cosio2, eccsq, omeosq, posq, rp, rteosq, sinio, gsto}
}

type dscomResult struct {
	snodm, cnodm, sinim, cosim, sinomm, cosomm, em, emsq          float64
	s1, s2, s3, s4, s5                                           float64
	ss1, ss2, ss3, ss4, ss5                                      float64
	sz1, sz3, sz11, sz13, sz21, sz23, sz31, sz33                  float64
	nm, z1, z3, z11, z13, z21, z23, z31, z33                      float64
}

func dscom(record *Record) dscomResult {
	const (
		zes    = 0.01675
		zel    = 0.05490
		c1ss   = 2.9864797e-6
		c1l    = 4.7968065e-7
		zsinis = 0.39785416
		zcosis = 0.91744867
		zcosgs = 0.1945905
		zsings = -0.98088458
	)
	nm := record.No
	em := record.Ecco
	snodm := math.Sin(record.Nodeo)
	cnodm := math.Cos(record.Nodeo)
	sinomm := math.Sin(record.Argpo)
	cosomm := math.Cos(record.Argpo)
	sinim := math.Sin(record.Inclo)
	cosim := math.Cos(record.Inclo)
	emsq := em * em
	betasq := 1.0 - emsq
	rtemsq := math.Sqrt(betasq)

	record.Peo = 0
	record.Pinco = 0
	record.Plo = 0
	record.Pgho = 0
	record.Pho = 0

	day := record.EpochDays1950 + 18261.5 + record.T/1440.0
	xnodce := math.Mod(4.5236020-9.2422029e-4*day, twoPi)
	stem := math.Sin(xnodce)
	ctem := math.Cos(xnodce)
	zcosil := 0.91375164 - 0.03568096*ctem
	zsinil := math.Sqrt(1.0 - zcosil*zcosil)
	zsinhl := 0.089683511 * stem / zsinil
	zcoshl := math.Sqrt(1.0 - zsinhl*zsinhl)
	gam := 5.8351514 + 0.0019443680*day
	zx := 0.39785416 * stem / zsinil
	zy := zcoshl*ctem + 0.91744867*zsinhl*stem
	zx = math.Atan2(zx, zy)
	zx += gam - xnodce
	zcosgl := math.Cos(zx)
	zsingl := math.Sin(zx)

	zcosg, zsing := zcosgs, zsings
	zcosi, zsini := zcosis, zsinis
	zcosh, zsinh := cnodm, snodm
	cc := c1ss
	xnoi := 1.0 / nm

	var ss1, ss2, ss3, ss4, ss5, ss6, ss7 float64
	var sz1, sz2, sz3, sz11, sz12, sz13 float64
	var sz21, sz22, sz23, sz31, sz32, sz33 float64
	var s1, s2, s3, s4, s5, s6, s7 float64
	var z1, z2, z3, z11, z12, z13, z21, z22, z23, z31, z32, z33 float64

	for lsflg := 1; lsflg <= 2; lsflg++ {
		a1 := zcosg*zcosh + zsing*zcosi*zsinh
		a3 := -zsing*zcosh + zcosg*zcosi*zsinh
		a7 := -zcosg*zsinh + zsing*zcosi*zcosh
		a8 := zsing * zsini
		a9 := zsing*zsinh + zcosg*zcosi*zcosh
		a10 := zcosg * zsini
		a2 := cosim*a7 + sinim*a8
		a4 := cosim*a9 + sinim*a10
		a5 := -sinim*a7 + cosim*a8
		a6 := -sinim*a9 + cosim*a10
		x1 := a1*cosomm + a2*sinomm
		x2 := a3*cosomm + a4*sinomm
		x3 := -a1*sinomm + a2*cosomm
		x4 := -a3*sinomm + a4*cosomm
		x5 := a5 * sinomm
		x6 := a6 * sinomm
		x7 := a5 * cosomm
		x8 := a6 * cosomm
		z31 = 12.0*x1*x1 - 3.0*x3*x3
		z32 = 24.0*x1*x2 - 6.0*x3*x4
		z33 = 12.0*x2*x2 - 3.0*x4*x4
		z1 = 3.0*(a1*a1+a2*a2) + z31*emsq
		z2 = 6.0*(a1*a3+a2*a4) + z32*emsq
		z3 = 3.0*(a3*a3+a4*a4) + z33*emsq
		z11 = -6.0*a1*a5 + emsq*(-24.0*x1*x7-6.0*x3*x5)
		z12 = -6.0*(a1*a6+a3*a5) + emsq*(-24.0*(x2*x7+x1*x8)+-6.0*(x3*x6+x4*x5))
		z13 = -6.0*a3*a6 + emsq*(-24.0*x2*x8-6.0*x4*x6)
		z21 = 6.0*a2*a5 + emsq*(24.0*x1*x5-6.0*x3*x7)
		z22 = 6.0*(a4*a5+a2*a6) + emsq*(24.0*(x2*x5+x1*x6)-6.0*(x4*x7+x3*x8))
		z23 = 6.0*a4*a6 + emsq*(24.0*x2*x6-6.0*x4*x8)
		z1 = z1 + z1 + betasq*z31
		z2 = z2 + z2 + betasq*z32
		z3 = z3 + z3 + betasq*z33
		s3 = cc * xnoi
		s2 = -0.5 * s3 / rtemsq
		s4 = s3 * rtemsq
		s1 = -15.0 * em * s4
		s5 = x1*x3 + x2*x4
		s6 = x2*x3 + x1*x4
		s7 = x2*x4 - x1*x3
		if lsflg == 1 {
			ss1, ss2, ss3, ss4, ss5, ss6, ss7 = s1, s2, s3, s4, s5, s6, s7
			sz1, sz2, sz3, sz11, sz12, sz13 = z1, z2, z3, z11, z12, z13
			sz21, sz22, sz23, sz31, sz32, sz33 = z21, z22, z23, z31, z32, z33
			zcosg = zcosgl
			zsing = zsingl
			zcosi = zcosil
			zsini = zsinil
			zcosh = zcoshl*cnodm + zsinhl*snodm
			zsinh = snodm*zcoshl - cnodm*zsinhl
			cc = c1l
		}
	}
	record.Zmol = math.Mod(4.7199672+(0.22997150*day-gam), twoPi)
	record.Zmos = math.Mod(6.2565837+0.017201977*day, twoPi)

	record.Se2 = 2.0 * ss1 * ss6
	record.Se3 = 2.0 * ss1 * ss7
	record.Si2 = 2.0 * ss2 * sz12
	record.Si3 = 2.0 * ss2 * (sz13 - sz11)
	record.Sl2 = -2.0 * ss3 * sz2
	record.Sl3 = -2.0 * ss3 * (sz3 - sz1)
	record.Sl4 = -2.0 * ss3 * (-21.0-9.0*emsq) * zes
	record.Sgh2 = 2.0 * ss4 * sz32
	record.Sgh3 = 2.0 * ss4 * (sz33 - sz31)
	record.Sgh4 = -18.0 * ss4 * zes
	record.Sh2 = -2.0 * ss2 * sz22
	record.Sh3 = -2.0 * ss2 * (sz23 - sz21)
	record.Ee2 = 2.0 * s1 * s6
	record.E3 = 2.0 * s1 * s7
	record.Xi2 = 2.0 * s2 * z12
	record.Xi3 = 2.0 * s2 * (z13 - z11)
	record.Xl2 = -2.0 * s3 * z2
	record.Xl3 = -2.0 * s3 * (z3 - z1)
	record.Xl4 = -2.0 * s3 * (-21.0-9.0*emsq) * zel
	record.Xgh2 = 2.0 * s4 * z32
	record.Xgh3 = 2.0 * s4 * (z33 - z31)
	record.Xgh4 = -18.0 * s4 * zel
	record.Xh2 = -2.0 * s2 * z22
	record.Xh3 = -2.0 * s2 * (z23 - z21)

	return dscomResult{
		snodm: snodm, cnodm: cnodm, sinim: sinim, cosim: cosim,
		sinomm: sinomm, cosomm: cosomm, em: em, emsq: emsq,
		s1: s1, s2: s2, s3: s3, s4: s4, s5: s5,
		ss1: ss1, ss2: ss2, ss3: ss3, ss4: ss4, ss5: ss5,
		sz1: sz1, sz3: sz3, sz11: sz11, sz13: sz13,
		sz21: sz21, sz23: sz23, sz31: sz31, sz33: sz33,
		nm: nm, z1: z1, z3: z3, z11: z11, z13: z13,
		z21: z21, z23: z23, z31: z31, z33: z33,
	}
}

func dpper(record *Record, init byte, ep, inclp, nodep, argpp, mp float64) (float64, float64, float64, float64, float64) {
	const (
		zns = 1.19459e-5
		zes = 0.01675
		znl = 1.5835218e-4
		zel = 0.05490
	)
	zm := record.Zmos + zns*record.T
	if init == 'y' {
		zm = record.Zmos
	}
	zf := zm + 2.0*zes*math.Sin(zm)
	sinzf := math.Sin(zf)
	f2 := 0.5*sinzf*sinzf - 0.25
	f3 := -0.5 * sinzf * math.Cos(zf)
	ses := record.Se2*f2 + record.Se3*f3
	sis := record.Si2*f2 + record.Si3*f3
	sls := record.Sl2*f2 + record.Sl3*f3 + record.Sl4*sinzf
	sghs := record.Sgh2*f2 + record.Sgh3*f3 + record.Sgh4*sinzf
	shs := record.Sh2*f2 + record.Sh3*f3
	zm = record.Zmol + znl*record.T
	if init == 'y' {
		zm = record.Zmol
	}
	zf = zm + 2.0*zel*math.Sin(zm)
	sinzf = math.Sin(zf)
	f2 = 0.5*sinzf*sinzf - 0.25
	f3 = -0.5 * sinzf * math.Cos(zf)
	sel := record.Ee2*f2 + record.E3*f3
	sil := record.Xi2*f2 + record.Xi3*f3
	sll := record.Xl2*f2 + record.Xl3*f3 + record.Xl4*sinzf
	sghl := record.Xgh2*f2 + record.Xgh3*f3 + record.Xgh4*sinzf
	shll := record.Xh2*f2 + record.Xh3*f3
	pe := ses + sel
	pinc := sis + sil
	pl := sls + sll
	pgh := sghs + sghl
	ph := shs + shll
	if init == 'n' {
		pe -= record.Peo
		pinc -= record.Pinco
		pl -= record.Plo
		pgh -= record.Pgho
		ph -= record.Pho
		inclp += pinc
		ep += pe
		sinip := math.Sin(inclp)
		cosip := math.Cos(inclp)
		if inclp >= 0.2 {
			ph /= sinip
			pgh -= cosip * ph
			argpp += pgh
			nodep += ph
			mp += pl
		} else {
			sinop := math.Sin(nodep)
			cosop := math.Cos(nodep)
			alfdp := sinip * sinop
			betdp := sinip * cosop
			dalf := ph*cosop + pinc*cosip*sinop
			dbet := -ph*sinop + pinc*cosip*cosop
			alfdp += dalf
			betdp += dbet
			nodep = math.Mod(nodep, twoPi)
			xls := mp + argpp + cosip*nodep
			dls := pl + pgh - pinc*nodep*sinip
			xls += dls
			xnoh := nodep
			nodep = math.Atan2(alfdp, betdp)
			if math.Abs(xnoh-nodep) > pi {
				if nodep < xnoh {
					nodep += twoPi
				} else {
					nodep -= twoPi
				}
			}
			mp += pl
			argpp = xls - mp - cosip*nodep
		}
	}
	return ep, inclp, nodep, argpp, mp
}

func dsinit(record *Record, deep dscomResult, eccsq, xpidot float64) {
	cosim := deep.cosim
	sinim := deep.sinim
	emsq := deep.emsq
	argpo := record.Argpo
	s1, s2, s3, s4, s5 := deep.s1, deep.s2, deep.s3, deep.s4, deep.s5
	ss1, ss2, ss3, ss4, ss5 := deep.ss1, deep.ss2, deep.ss3, deep.ss4, deep.ss5
	sz1, sz3 := deep.sz1, deep.sz3
	sz11, sz13, sz21, sz23 := deep.sz11, deep.sz13, deep.sz21, deep.sz23
	sz31, sz33 := deep.sz31, deep.sz33
	const tc = 0.0
	gsto := record.Gsto
	mo := record.Mo
	mdot := record.Mdot
	no := record.No
	nodeo := record.Nodeo
	nodedot := record.Nodedot
	z1, z3 := deep.z1, deep.z3
	z11, z13, z21, z23 := deep.z11, deep.z13, deep.z21, deep.z23
	z31, z33 := deep.z31, deep.z33
	ecco := record.Ecco

	em := deep.em
	inclm := record.Inclo
	nm := deep.nm

	const (
		q22    = 1.7891679e-6
		q31    = 2.1460748e-6
		q33    = 2.2123015e-7
		root22 = 1.7891679e-6
		root44 = 7.3636953e-9
		root54 = 2.1765803e-9
		rptim  = 4.37526908801129966e-3
		root32 = 3.7393792e-7
		root52 = 1.1428639e-7
		znl    = 1.5835218e-4
		zns    = 1.19459e-5
	)

	record.Irez = 0
	if nm < 0.0052359877 && nm > 0.0034906585 {
		record.Irez = 1
	}
	if nm >= 8.26e-3 && nm <= 9.24e-3 && em >= 0.5 {
		record.Irez = 2
	}

	ses := ss1 * zns * ss5
	sis := ss2 * zns * (sz11 + sz13)
	sls := -zns * ss3 * (sz1 + sz3 - 14.0 - 6.0*emsq)
	sghs := ss4 * zns * (sz31 + sz33 - 6.0)
	shs := -zns * ss2 * (sz21 + sz23)
	if inclm < 5.2359877e-2 || inclm > pi-5.2359877e-2 {
		shs = 0.0
	}
	if sinim != 0.0 {
		shs /= sinim
	}
	sgs := sghs - cosim*shs

	record.Dedt = ses + s1*znl*s5
	record.Didt = sis + s2*znl*(z11+z13)
	record.Dmdt = sls - znl*s3*(z1+z3-14.0-6.0*emsq)
	sghl := s4 * znl * (z31 + z33 - 6.0)
	shll := -znl * s2 * (z21 + z23)
	if inclm < 5.2359877e-2 || inclm > pi-5.2359877e-2 {
		shll = 0.0
	}
	record.Domdt = sgs + sghl
	record.Dnodt = shs
	if sinim != 0.0 {
		record.Domdt -= cosim / sinim * shll
		record.Dnodt += shll / sinim
	}

	theta := math.Mod(gsto+tc*rptim, twoPi)
	em += record.Dedt * record.T
	inclm += record.Didt * record.T
	argpm := record.Domdt * record.T
	nodem := record.Dnodt * record.T
	mm := record.Dmdt * record.T
	_ = mm

	if record.Irez != 0 {
		aonv := math.Pow(nm/xke, x2o3)
		if record.Irez == 2 {
			cosisq := cosim * cosim
			emo := em
			em = ecco
			emsql := eccsq
			eoc := em * emsql
			var g521, g532, g533, g520, g422, g410, g322, g310, g211, g201 float64
			if em <= 0.65 {
				g211 = 3.616 - 13.2470*em + 16.2900*emsql
				g310 = -19.302 + 117.3900*em - 228.4190*emsql + 156.5910*eoc
				g322 = -18.9068 + 109.7927*em - 214.6334*emsql + 146.5816*eoc
				g410 = -41.122 + 242.6940*em - 471.0940*emsql + 313.9530*eoc
				g422 = -146.407 + 841.8800*em - 1629.014*emsql + 1083.4350*eoc
				g520 = -532.114 + 3017.977*em - 5740.032*emsql + 3708.2760*eoc
			} else {
				g211 = -72.099 + 331.819*em - 508.738*emsql + 266.724*eoc
				g310 = -346.844 + 1582.851*em - 2415.925*emsql + 1246.113*eoc
				g322 = -342.585 + 1554.908*em - 2366.899*emsql + 1215.972*eoc
				g410 = -1052.797 + 4758.686*em - 7193.992*emsql + 3651.957*eoc
				g422 = -3581.690 + 16178.110*em - 24462.770*emsql + 12422.520*eoc
				if em > 0.715 {
					g520 = -5149.66 + 29936.92*em - 54087.36*emsql + 31324.56*eoc
				} else {
					g520 = 1464.74 - 4664.75*em + 3763.64*emsql
				}
			}
			if em < 0.7 {
				g533 = -919.22770 + 4988.6100*em - 9064.7700*emsql + 5542.21*eoc
				g521 = -822.71072 + 4568.6173*em - 8491.4146*emsql + 5337.524*eoc
				g532 = -853.66600 + 4690.2500*em - 8624.7700*emsql + 5341.4*eoc
			} else {
				g533 = -37995.780 + 161616.52*em - 229838.20*emsql + 109377.94*eoc
				g521 = -51752.104 + 218913.95*em - 309468.16*emsql + 146349.42*eoc
				g532 = -40023.880 + 170470.89*em - 242699.48*emsql + 115605.82*eoc
			}
			g201 = -0.306 - (em-0.64)*0.440
			sini2 := sinim * sinim
			f220 := 0.75 * (1.0 + 2.0*cosim + cosisq)
			f221 := 1.5 * sini2
			f321 := 1.875 * sinim * (1.0 - 2.0*cosim - 3.0*cosisq)
			f322 := -1.875 * sinim * (1.0 + 2.0*cosim - 3.0*cosisq)
			f441 := 35.0 * sini2 * f220
			f442 := 39.3750 * sini2 * sini2
			f522 := 9.84375 * sinim * (sini2*(1.0-2.0*cosim-5.0*cosisq) + 0.33333333*(-2.0+4.0*cosim+6.0*cosisq))
			f523 := sinim * (4.92187512*sini2*(-2.0-4.0*cosim+10.0*cosisq) + 6.56250012*(1.0+2.0*cosim-3.0*cosisq))
			f542 := 29.53125 * sinim * (2.0 - 8.0*cosim + cosisq*(-12.0+8.0*cosim+10.0*cosisq))
			f543 := 29.53125 * sinim * (-2.0 - 8.0*cosim + cosisq*(12.0+8.0*cosim-10.0*cosisq))
			xno2 := nm * nm
			ainv2 := aonv * aonv
			temp1 := 3.0 * xno2 * ainv2
			temp := temp1 * root22
			record.D2201 = temp * f220 * g201
			record.D2211 = temp * f221 * g211
			temp1 *= aonv
			temp = temp1 * root32
			record.D3210 = temp * f321 * g310
			record.D3222 = temp * f322 * g322
			temp1 *= aonv
			temp = 2.0 * temp1 * root44
			record.D4410 = temp * f441 * g410
			record.D4422 = temp * f442 * g422
			temp1 *= aonv
			temp = temp1 * root52
			record.D5220 = temp * f522 * g520
			record.D5232 = temp * f523 * g532
			temp = 2.0 * temp1 * root54
			record.D5421 = temp * f542 * g521
			record.D5433 = temp * f543 * g533
			record.Xlamo = math.Mod(mo+nodeo+nodeo-(theta+theta), twoPi)
			record.Xfact = mdot + record.Dmdt + 2.0*(nodedot+record.Dnodt-rptim) - no
			em = emo
		}
		if record.Irez == 1 {
			g200 := 1.0 + emsq*(-2.5+0.8125*emsq)
			g310 := 1.0 + 2.0*emsq
			g300 := 1.0 + emsq*(-6.0+6.60937*emsq)
			f220 := 0.75 * (1.0 + cosim) * (1.0 + cosim)
			f311 := 0.9375*sinim*sinim*(1.0+3.0*cosim) - 0.75*(1.0+cosim)
			f330 := 1.0 + cosim
			f330 *= 1.875 * f330 * f330
			record.Del1 = 3.0 * nm * nm * aonv * aonv
			record.Del2 = 2.0 * record.Del1 * f220 * g200 * q22
			record.Del3 = 3.0 * record.Del1 * f330 * g300 * q33 * aonv
			record.Del1 = record.Del1 * f311 * g310 * q31 * aonv
			record.Xlamo = math.Mod(mo+nodeo+argpo-theta, twoPi)
			record.Xfact = mdot + xpidot + record.Dmdt + record.Domdt + record.Dnodt - (no + rptim)
		}
		record.Xli = record.Xlamo
		record.Xni = no
		record.Atime = 0.0
	}
	_ = argpm
	_ = nodem
}

func dspace(record *Record, em, argpm, inclm, mm, nodem, nm float64) (float64, float64, float64, float64, float64, float64) {
	const (
		fasx2 = 0.13130908
		fasx4 = 2.8843198
		fasx6 = 0.37448087
		g22   = 5.7686396
		g32   = 0.95240898
		g44   = 1.8014998
		g52   = 1.0508330
		g54   = 4.4108898
		rptim = 4.37526908801129966e-3
		stepp = 720.0
		stepn = -720.0
		step2 = 259200.0
	)
	dndt := 0.0
	ft := 0.0
	xndt := 0.0
	xldot := 0.0
	xnddt := 0.0

	theta := math.Mod(record.Gsto+record.T*rptim, twoPi)
	em += record.Dedt * record.T
	inclm += record.Didt * record.T
	argpm += record.Domdt * record.T
	nodem += record.Dnodt * record.T
	mm += record.Dmdt * record.T

	if record.Irez != 0 {
		if record.Atime == 0.0 || record.T*record.Atime <= 0.0 || math.Abs(record.T) < math.Abs(record.Atime) {
			record.Atime = 0.0
			record.Xni = record.No
			record.Xli = record.Xlamo
		}
		delt := stepp
		if record.T <= 0.0 {
			delt = stepn
		}
		iretn := 381
		for iretn == 381 {
			if record.Irez != 2 {
				xndt = record.Del1*math.Sin(record.Xli-fasx2) +
					record.Del2*math.Sin(2.0*(record.Xli-fasx4)) +
					record.Del3*math.Sin(3.0*(record.Xli-fasx6))
				xldot = record.Xni + record.Xfact
				xnddt = record.Del1*math.Cos(record.Xli-fasx2) +
					2.0*record.Del2*math.Cos(2.0*(record.Xli-fasx4)) +
					3.0*record.Del3*math.Cos(3.0*(record.Xli-fasx6))
				xnddt *= xldot
			} else {
				xomi := record.Argpo + record.Argpdot*record.Atime
				x2omi := xomi + xomi
				x2li := record.Xli + record.Xli
				xndt = record.D2201*math.Sin(x2omi+record.Xli-g22) +
					record.D2211*math.Sin(record.Xli-g22) +
					record.D3210*math.Sin(xomi+record.Xli-g32) +
					record.D3222*math.Sin(-xomi+record.Xli-g32) +
					record.D4410*math.Sin(x2omi+x2li-g44) +
					record.D4422*math.Sin(x2li-g44) +
					record.D5220*math.Sin(xomi+record.Xli-g52) +
					record.D5232*math.Sin(-xomi+record.Xli-g52) +
					record.D5421*math.Sin(xomi+x2li-g54) +
					record.D5433*math.Sin(-xomi+x2li-g54)
				xldot = record.Xni + record.Xfact
				xnddt = record.D2201*math.Cos(x2omi+record.Xli-g22) +
					record.D2211*math.Cos(record.Xli-g22) +
					record.D3210*math.Cos(xomi+record.Xli-g32) +
					record.D3222*math.Cos(-xomi+record.Xli-g32) +
					record.D5220*math.Cos(xomi+record.Xli-g52) +
					record.D5232*math.Cos(-xomi+record.Xli-g52) +
					2.0*(record.D4410*math.Cos(x2omi+x2li-g44)+
						record.D4422*math.Cos(x2li-g44)+
						record.D5421*math.Cos(xomi+x2li-g54)+
						record.D5433*math.Cos(-xomi+x2li-g54))
				xnddt *= xldot
			}
			if math.Abs(record.T-record.Atime) >= stepp {
				iretn = 381
			} else {
				ft = record.T - record.Atime
				iretn = 0
			}
			if iretn == 381 {
				record.Xli += xldot*delt + xndt*step2
				record.Xni += xndt*delt + xnddt*step2
				record.Atime += delt
			}
		}
		nm = record.Xni + xndt*ft + xnddt*ft*ft*0.5
		xl := record.Xli + xldot*ft + xndt*ft*ft*0.5
		if record.Irez != 1 {
			mm = xl - 2.0*nodem + 2.0*theta
			dndt = nm - record.No
		} else {
			mm = xl - nodem - argpm + theta
			dndt = nm - record.No
		}
		nm = record.No + dndt
	}
	return em, argpm, inclm, mm, nodem, nm
}

func (record *Record) sgp4init() {
	record.Isimp = 0
	record.Method = 'n'
	record.T = 0

	ss := 78.0/earthRadius + 1.0
	qzms2ttemp := (120.0 - 78.0) / earthRadius
	qzms2t := qzms2ttemp * qzms2ttemp * qzms2ttemp * qzms2ttemp

	init := initl(record)
	record.No = init.no
	record.Con41 = init.con41
	record.Gsto = init.gsto
	record.Error = 0

	if init.omeosq >= 0.0 || record.No >= 0.0 {
		record.Isimp = 0
		if init.rp < 220.0/earthRadius+1.0 {
			record.Isimp = 1
		}
		sfour := ss
		qzms24 := qzms2t
		perige := (init.rp - 1.0) * earthRadius
		if perige < 156.0 {
			sfour = perige - 78.0
			if perige < 98.0 {
				sfour = 20.0
			}
			qzms24temp := (120.0 - sfour) / earthRadius
			qzms24 = qzms24temp * qzms24temp * qzms24temp * qzms24temp
			sfour = sfour/earthRadius + 1.0
		}
		pinvsq := 1.0 / init.posq
		tsi := 1.0 / (init.ao - sfour)
		record.Eta = init.ao * record.Ecco * tsi
		etasq := record.Eta * record.Eta
		eeta := record.Ecco * record.Eta
		psisq := math.Abs(1.0 - etasq)
		coef := qzms24 * math.Pow(tsi, 4.0)
		coef1 := coef / math.Pow(psisq, 3.5)
		cc2 := coef1 * record.No * (init.ao*(1.0+1.5*etasq+eeta*(4.0+etasq)) +
			0.375*j2*tsi/psisq*record.Con41*(8.0+3.0*etasq*(8.0+etasq)))
		record.Cc1 = record.Bstar * cc2
		cc3 := 0.0
		if record.Ecco > 1.0e-4 {
			cc3 = -2.0 * coef * tsi * j3oj2 * record.No * init.sinio / record.Ecco
		}
		record.X1mth2 = 1.0 - init.cosio2
		record.Cc4 = 2.0 * record.No * coef1 * init.ao * init.omeosq * (record.Eta*(2.0+0.5*etasq) +
			record.Ecco*(0.5+2.0*etasq) -
			j2*tsi/(init.ao*psisq)*(-3.0*record.Con41*(1.0-2.0*eeta+etasq*(1.5-0.5*eeta))+
				0.75*record.X1mth2*(2.0*etasq-eeta*(1.0+etasq))*math.Cos(2.0*record.Argpo)))
		record.Cc5 = 2.0 * coef1 * init.ao * init.omeosq * (1.0 + 2.75*(etasq+eeta) + eeta*etasq)
		cosio4 := init.cosio2 * init.cosio2
		temp1 := 1.5 * j2 * pinvsq * record.No
		temp2 := 0.5 * temp1 * j2 * pinvsq
		temp3 := -0.46875 * j4 * pinvsq * pinvsq * record.No
		record.Mdot = record.No + 0.5*temp1*init.rteosq*record.Con41 +
			0.0625*temp2*init.rteosq*(13.0-78.0*init.cosio2+137.0*cosio4)
		record.Argpdot = -0.5*temp1*init.con42 +
			0.0625*temp2*(7.0-114.0*init.cosio2+395.0*cosio4) +
			temp3*(3.0-36.0*init.cosio2+49.0*cosio4)
		xhdot1 := -temp1 * init.cosio
		record.Nodedot = xhdot1 + (0.5*temp2*(4.0-19.0*init.cosio2)+2.0*temp3*(3.0-7.0*init.cosio2))*init.cosio
		xpidot := record.Argpdot + record.Nodedot
		record.Omgcof = record.Bstar * cc3 * math.Cos(record.Argpo)
		record.Xmcof = 0.0
		if record.Ecco > 1.0e-4 {
			record.Xmcof = -x2o3 * coef * record.Bstar / eeta
		}
		record.Nodecf = 3.5 * init.omeosq * xhdot1 * record.Cc1
		record.T2cof = 1.5 * record.Cc1
		if math.Abs(init.cosio+1.0) > 1.5e-12 {
			record.Xlcof = -0.25 * j3oj2 * init.sinio * (3.0+5.0*init.cosio) / (1.0 + init.cosio)
		} else {
			record.Xlcof = -0.25 * j3oj2 * init.sinio * (3.0+5.0*init.cosio) / 1.5e-12
		}
		record.Aycof = -0.5 * j3oj2 * init.sinio
		delmotemp := 1.0 + record.Eta*math.Cos(record.Mo)
		record.Delmo = delmotemp * delmotemp * delmotemp
		record.Sinmao = math.Sin(record.Mo)
		record.X7thm1 = 7.0*init.cosio2 - 1.0

		if 2.0*pi/record.No >= 225.0 {
			record.Method = 'd'
			record.Isimp = 1
			deep := dscom(record)
			ep, inclp, nodep, argpp, mp := dpper(record, 'y', record.Ecco, record.Inclo, record.Nodeo, record.Argpo, record.Mo)
			record.Ecco = ep
			record.Inclo = inclp
			record.Nodeo = nodep
			record.Argpo = argpp
			record.Mo = mp
			dsinit(record, deep, init.eccsq, xpidot)
		}
		if record.Isimp != 1 {
			cc1sq := record.Cc1 * record.Cc1
			record.D2 = 4.0 * init.ao * tsi * cc1sq
			temp := record.D2 * tsi * record.Cc1 / 3.0
			record.D3 = (17.0*init.ao + sfour) * temp
			record.D4 = 0.5 * temp * init.ao * tsi * (221.0*init.ao+31.0*sfour) * record.Cc1
			record.T3cof = record.D2 + 2.0*cc1sq
			record.T4cof = 0.25 * (3.0*record.D3 + record.Cc1*(12.0*record.D2+10.0*cc1sq))
			record.T5cof = 0.2 * (3.0*record.D4 + 12.0*record.Cc1*record.D3 + 6.0*record.D2*record.D2 + 15.0*cc1sq*(2.0*record.D2+cc1sq))
		}
	}
	record.Sgp4(0.0)
}

// Sgp4 propagates the record by tsince minutes. ok is false on a Vallado error.
func (record *Record) Sgp4(tsince float64) (r Vec3, v Vec3, ok bool) {
	const temp4 = 1.5e-12
	record.T = tsince
	record.Error = 0

	xmdf := record.Mo + record.Mdot*record.T
	argpdf := record.Argpo + record.Argpdot*record.T
	nodedf := record.Nodeo + record.Nodedot*record.T
	argpm := argpdf
	mm := xmdf
	t2 := record.T * record.T
	nodem := nodedf + record.Nodecf*t2
	tempa := 1.0 - record.Cc1*record.T
	tempe := record.Bstar * record.Cc4 * record.T
	templ := record.T2cof * t2

	if record.Isimp != 1 {
		delomg := record.Omgcof * record.T
		delmtemp := 1.0 + record.Eta*math.Cos(xmdf)
		delm := record.Xmcof * (delmtemp*delmtemp*delmtemp - record.Delmo)
		temp := delomg + delm
		mm = xmdf + temp
		argpm = argpdf - temp
		t3 := t2 * record.T
		t4 := t3 * record.T
		tempa = tempa - record.D2*t2 - record.D3*t3 - record.D4*t4
		tempe += record.Bstar * record.Cc5 * (math.Sin(mm) - record.Sinmao)
		templ = templ + record.T3cof*t3 + t4*(record.T4cof+record.T*record.T5cof)
	}

	nm := record.No
	em := record.Ecco
	inclm := record.Inclo
	if record.Method == 'd' {
		em, argpm, inclm, mm, nodem, nm = dspace(record, em, argpm, inclm, mm, nodem, nm)
	}
	if nm <= 0.0 {
		record.Error = 2
		return Vec3{}, Vec3{}, false
	}
	am := math.Pow(xke/nm, x2o3) * tempa * tempa
	nm = xke / math.Pow(am, 1.5)
	em -= tempe
	if em >= 1.0 || em < -0.001 {
		record.Error = 1
		return Vec3{}, Vec3{}, false
	}
	if em < 1.0e-6 {
		em = 1.0e-6
	}

	mm += record.No * templ
	xlm := mm + argpm + nodem
	nodem = math.Mod(nodem, twoPi)
	argpm = math.Mod(argpm, twoPi)
	xlm = math.Mod(xlm, twoPi)
	mm = math.Mod(xlm-argpm-nodem, twoPi)

	sinim := math.Sin(inclm)
	cosim := math.Cos(inclm)

	ep := em
	xincp := inclm
	argpp := argpm
	nodep := nodem
	mp := mm
	sinip := sinim
	cosip := cosim

	if record.Method == 'd' {
		ep, xincp, nodep, argpp, mp = dpper(record, 'n', ep, xincp, nodep, argpp, mp)
		if xincp < 0.0 {
			xincp = -xincp
			nodep += pi
			argpp -= pi
		}
		if ep < 0.0 || ep > 1.0 {
			record.Error = 3
			return Vec3{}, Vec3{}, false
		}
	}

	if record.Method == 'd' {
		sinip = math.Sin(xincp)
		cosip = math.Cos(xincp)
		record.Aycof = -0.5 * j3oj2 * sinip
		if math.Abs(cosip+1.0) > 1.5e-12 {
			record.Xlcof = -0.25 * j3oj2 * sinip * (3.0+5.0*cosip) / (1.0 + cosip)
		} else {
			record.Xlcof = -0.25 * j3oj2 * sinip * (3.0+5.0*cosip) / temp4
		}
	}

	axnl := ep * math.Cos(argpp)
	temp := 1.0 / (am * (1.0 - ep*ep))
	aynl := ep*math.Sin(argpp) + temp*record.Aycof
	xl := mp + argpp + nodep + temp*record.Xlcof*axnl

	u := math.Mod(xl-nodep, twoPi)
	eo1 := u
	tem5 := 9999.9
	ktr := 1
	coseo1 := 0.0
	sineo1 := 0.0
	for math.Abs(tem5) >= 1.0e-12 && ktr <= 10 {
		sineo1 = math.Sin(eo1)
		coseo1 = math.Cos(eo1)
		tem5 = 1.0 - coseo1*axnl - sineo1*aynl
		tem5 = (u - aynl*coseo1 + axnl*sineo1 - eo1) / tem5
		if math.Abs(tem5) >= 0.95 {
			if tem5 > 0.0 {
				tem5 = 0.95
			} else {
				tem5 = -0.95
			}
		}
		eo1 += tem5
		ktr++
	}

	ecose := axnl*coseo1 + aynl*sineo1
	esine := axnl*sineo1 - aynl*coseo1
	el2 := axnl*axnl + aynl*aynl
	pl := am * (1.0 - el2)
	if pl < 0.0 {
		record.Error = 4
		return Vec3{}, Vec3{}, false
	}
	rl := am * (1.0 - ecose)
	rdotl := math.Sqrt(am) * esine / rl
	rvdotl := math.Sqrt(pl) / rl
	betal := math.Sqrt(1.0 - el2)
	temp = esine / (1.0 + betal)
	sinu := am / rl * (sineo1 - aynl - axnl*temp)
	cosu := am / rl * (coseo1 - axnl + aynl*temp)
	su := math.Atan2(sinu, cosu)
	sin2u := (cosu + cosu) * sinu
	cos2u := 1.0 - 2.0*sinu*sinu
	temp = 1.0 / pl
	temp1 := 0.5 * j2 * temp
	temp2 := temp1 * temp

	if record.Method == 'd' {
		cosisq := cosip * cosip
		record.Con41 = 3.0*cosisq - 1.0
		record.X1mth2 = 1.0 - cosisq
		record.X7thm1 = 7.0*cosisq - 1.0
	}

	mrt := rl*(1.0-1.5*temp2*betal*record.Con41) + 0.5*temp1*record.X1mth2*cos2u
	if mrt < 1.0 {
		record.Error = 6
		return Vec3{}, Vec3{}, false
	}
	su -= 0.25 * temp2 * record.X7thm1 * sin2u
	xnode := nodep + 1.5*temp2*cosip*sin2u
	xinc := xincp + 1.5*temp2*cosip*sinip*cos2u
	mvt := rdotl - nm*temp1*record.X1mth2*sin2u/xke
	rvdot := rvdotl + nm*temp1*(record.X1mth2*cos2u+1.5*record.Con41)/xke

	sinsu := math.Sin(su)
	cossu := math.Cos(su)
	snod := math.Sin(xnode)
	cnod := math.Cos(xnode)
	sini := math.Sin(xinc)
	cosi := math.Cos(xinc)
	xmx := -snod * cosi
	xmy := cnod * cosi
	ux := xmx*sinsu + cnod*cossu
	uy := xmy*sinsu + snod*cossu
	uz := sini * sinsu
	vx := xmx*cossu - cnod*sinsu
	vy := xmy*cossu - snod*sinsu
	vz := sini * cossu

	r = Vec3{mrt * ux * earthRadius, mrt * uy * earthRadius, mrt * uz * earthRadius}
	v = Vec3{(mvt*ux + rvdot*vx) * vkmPerS, (mvt*uy + rvdot*vy) * vkmPerS, (mvt*uz + rvdot*vz) * vkmPerS}
	return r, v, true
}

// IsDeepSpace reports whether the record took the SDP4 branch.
func (record *Record) IsDeepSpace() bool {
	return record.Method == 'd'
}
