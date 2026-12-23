// Package rtnconjunction implements RTN conjunction screening and avoidance.
//
// It mirrors src/sim/rtnConjunction.ts against
// shared/rtn-conjunction-vectors.json: the instantaneous RTN frame with the
// transport-theorem relative velocity, Brent TCA on SGP4/SDP4 arcs, 3D B-plane
// covariance projection with Gauss-Legendre collision probability, and a
// minimum-delta-v Clohessy-Wiltshire avoidance burn.
//
// Units: km, km/s, s, rad.
package rtnconjunction

import (
	"math"

	"aether-lab/internal/sgp4"
)

// EarthRotationRadS is the Earth rotation rate used by the transport theorem.
const EarthRotationRadS = 7.292115e-5

const quadratureOrder = 32

var quadratureCache []float64

// Propagator returns an ECI state at a time in seconds, ok=false on SGP4 error.
type Propagator func(timeS float64) (sgp4.Vec3, sgp4.Vec3, bool)

// TcaResult is a refined close-approach epoch.
type TcaResult struct {
	TcaS                float64
	MissKm              float64
	RelativeVelocityKmS [3]float64
	Iterations          int
}

// BPlane is the projected encounter geometry.
type BPlane struct {
	XiKm         float64
	ZetaKm       float64
	MissKm       float64
	Covariance   [3]float64
	MajorSigmaKm float64
	MinorSigmaKm float64
	AngleRad     float64
}

// CwBurn is a minimum-delta-v avoidance solution.
type CwBurn struct {
	LeadS              float64
	DeltaVKms          [3]float64
	DeltaVMagnitudeKms float64
	MissBeforeKm       float64
	MissAfterKm        float64
	ProbabilityBefore  float64
	ProbabilityAfter   float64
}

func dot(a, b [3]float64) float64 { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2] }

func cross(a, b [3]float64) [3]float64 {
	return [3]float64{a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]}
}

func norm(a [3]float64) float64 { return math.Sqrt(dot(a, a)) }

func unit(a [3]float64) [3]float64 {
	n := norm(a)
	if n <= 1e-12 {
		return [3]float64{}
	}
	return [3]float64{a[0] / n, a[1] / n, a[2] / n}
}

func sub(a, b [3]float64) [3]float64 { return [3]float64{a[0] - b[0], a[1] - b[1], a[2] - b[2]} }

func scale(a [3]float64, s float64) [3]float64 { return [3]float64{a[0] * s, a[1] * s, a[2] * s} }

func toVec3(v sgp4.Vec3) [3]float64 { return [3]float64{v.X, v.Y, v.Z} }

// RtnBasis returns the instantaneous orthonormal RTN basis.
func RtnBasis(r, v [3]float64) (radial, transverse, normal [3]float64) {
	radial = unit(r)
	normal = unit(cross(r, v))
	transverse = cross(normal, radial)
	return
}

// EciToRtn expresses an ECI vector in the RTN frame.
func EciToRtn(radial, transverse, normal, vector [3]float64) [3]float64 {
	return [3]float64{dot(vector, radial), dot(vector, transverse), dot(vector, normal)}
}

// RelativeRtnState applies the transport theorem to a relative ECI state.
func RelativeRtnState(r, v, deltaR, deltaV [3]float64, omega float64) (drRtn, dvRtn [3]float64) {
	radial, transverse, normal := RtnBasis(r, v)
	transported := [3]float64{
		deltaV[0] + omega*deltaR[1],
		deltaV[1] - omega*deltaR[0],
		deltaV[2],
	}
	return EciToRtn(radial, transverse, normal, deltaR), EciToRtn(radial, transverse, normal, transported)
}

// MakeSgp4Propagator builds an SGP4/SDP4 propagator from TLE lines.
func MakeSgp4Propagator(line1, line2 string) Propagator {
	record := sgp4.TwoLine2Satrec(line1, line2)
	return func(timeS float64) (sgp4.Vec3, sgp4.Vec3, bool) {
		return record.Sgp4(timeS / 60.0)
	}
}

// BrentRoot finds a bracketed root of f.
func BrentRoot(f func(float64) float64, lo, hi, tolerance float64, maxIterations int) (root, fRoot float64, iterations int) {
	a, b := lo, hi
	fa, fb := f(a), f(b)
	if fa*fb > 0 {
		if fa == 0 {
			return a, fa, 0
		}
		return math.NaN(), fb, 0
	}
	if math.Abs(fa) < math.Abs(fb) {
		a, b = b, a
		fa, fb = fb, fa
	}
	c, fc := a, fa
	d := b - a
	e := d
	for iteration := 1; iteration <= maxIterations; iteration++ {
		if math.Abs(fb) < tolerance || math.Abs(b-a) < tolerance {
			return b, fb, iteration
		}
		if fb*fc > 0 {
			c = a
			fc = fa
			d = b - a
			e = d
		}
		if math.Abs(fc) < math.Abs(fb) {
			a, b, c = b, c, b
			fa, fb, fc = fb, fc, fb
		}
		tol := 1e-12*math.Abs(b) + tolerance
		m := 0.5 * (c - b)
		if math.Abs(m) <= tol {
			return b, fb, iteration
		}
		if math.Abs(e) >= tol && math.Abs(fa) > math.Abs(fb) {
			s := fb / fa
			var p, q float64
			if a == c {
				p = 2 * m * s
				q = 1 - s
			} else {
				qa := fa / fc
				r := fb / fc
				p = s * (2*m*qa*(qa-r) - (b-a)*(r-1))
				q = (qa - 1) * (r - 1) * (s - 1)
			}
			if p > 0 {
				q = -q
			}
			p = math.Abs(p)
			if 2*p < math.Min(3*m*q-math.Abs(tol*q), math.Abs(e*q)) {
				e = d
				d = p / q
			} else {
				d = m
				e = m
			}
		} else {
			d = m
			e = m
		}
		a, fa = b, fb
		if math.Abs(d) > tol {
			b += d
		} else if m > 0 {
			b += tol
		} else {
			b -= tol
		}
		fb = f(b)
	}
	return b, fb, maxIterations
}

// RefineTca finds the minimum-range epoch between two propagators.
func RefineTca(a, b Propagator, lo, hi float64, samples int) (TcaResult, bool) {
	rangeRate := func(timeS float64) float64 {
		ra, va, okA := a(timeS)
		rb, vb, okB := b(timeS)
		if !okA || !okB {
			return math.NaN()
		}
		dr := sub(toVec3(ra), toVec3(rb))
		dv := sub(toVec3(va), toVec3(vb))
		rng := norm(dr)
		if rng <= 1e-12 {
			return 0
		}
		return dot(dr, dv) / rng
	}
	step := (hi - lo) / float64(samples)
	bracketLo, bracketHi := math.NaN(), math.NaN()
	previous := rangeRate(lo)
	for index := 1; index <= samples; index++ {
		timeS := lo + float64(index)*step
		value := rangeRate(timeS)
		if !math.IsNaN(previous) && !math.IsNaN(value) && previous < 0 && value >= 0 {
			bracketLo, bracketHi = timeS-step, timeS
			break
		}
		previous = value
	}
	if math.IsNaN(bracketLo) {
		return TcaResult{}, false
	}
	root, _, iterations := BrentRoot(rangeRate, bracketLo, bracketHi, 1e-9, 80)
	if math.IsNaN(root) {
		return TcaResult{}, false
	}
	sa, va, okA := a(root)
	sb, vb, okB := b(root)
	if !okA || !okB {
		return TcaResult{}, false
	}
	dr := sub(toVec3(sb), toVec3(sa))
	return TcaResult{
		TcaS:                root,
		MissKm:              norm(dr),
		RelativeVelocityKmS: sub(toVec3(vb), toVec3(va)),
		Iterations:          iterations,
	}, true
}

// GaussLegendre returns nodes and weights on [-1, 1].
func GaussLegendre(n int) (nodes, weights []float64) {
	nodes = make([]float64, n)
	weights = make([]float64, n)
	for i := 0; i < n; i++ {
		x := math.Cos(math.Pi * (float64(i) + 0.75) / (float64(n) + 0.5))
		for iteration := 0; iteration < 20; iteration++ {
			p0, p1 := 1.0, x
			for k := 2; k <= n; k++ {
				p0, p1 = p1, (float64(2*k-1)*x*p1-float64(k-1)*p0)/float64(k)
			}
			derivative := float64(n) * (x*p1 - p0) / (x*x - 1)
			next := x - p1/derivative
			if math.Abs(next-x) < 1e-15 {
				x = next
				break
			}
			x = next
		}
		p0, p1 := 1.0, x
		for k := 2; k <= n; k++ {
			p0, p1 = p1, (float64(2*k-1)*x*p1-float64(k-1)*p0)/float64(k)
		}
		derivative := float64(n) * (x*p1 - p0) / (x*x - 1)
		nodes[i] = x
		weights[i] = 2 / ((1 - x*x) * derivative * derivative)
	}
	return
}

func quadrature() ([]float64, []float64) {
	if quadratureCache == nil {
		nodes, weights := GaussLegendre(quadratureOrder)
		quadratureCache = append(nodes, weights...)
		return nodes, weights
	}
	nodes := quadratureCache[:quadratureOrder]
	weights := quadratureCache[quadratureOrder:]
	return nodes, weights
}

// CollisionProbability integrates the 2D Gaussian over the hard-body disk.
func CollisionProbability(xiKm, zetaKm float64, covariance [3]float64, hardBodyKm float64) float64 {
	cxx, cxz, czz := covariance[0], covariance[1], covariance[2]
	determinant := cxx*czz - cxz*cxz
	if !(determinant > 0) || hardBodyKm <= 0 {
		return 0
	}
	inv := [3]float64{czz / determinant, -cxz / determinant, cxx / determinant}
	density := func(x, z float64) float64 {
		dx, dz := x-xiKm, z-zetaKm
		quadratic := inv[0]*dx*dx + 2*inv[1]*dx*dz + inv[2]*dz*dz
		return math.Exp(-0.5*quadratic) / (2 * math.Pi * math.Sqrt(determinant))
	}
	nodes, weights := quadrature()
	total := 0.0
	for i, nodeR := range nodes {
		rho := 0.5 * hardBodyKm * (nodeR + 1)
		wr := 0.5 * hardBodyKm * weights[i]
		for j, nodePhi := range nodes {
			phi := math.Pi * (nodePhi + 1)
			total += wr * math.Pi * weights[j] * rho * density(rho*math.Cos(phi), rho*math.Sin(phi))
		}
	}
	return total
}

// ProjectBPlane projects the combined covariance onto the encounter B-plane.
func ProjectBPlane(relativePositionKm, relativeVelocityKmS [3]float64, covarianceAKm2, covarianceBKm2 [3][3]float64) BPlane {
	speed := norm(relativeVelocityKmS)
	velocityHat := unit(relativePositionKm)
	if speed > 1e-9 {
		velocityHat = scale(relativeVelocityKmS, 1/speed)
	}
	xiAxis := unit(cross(relativePositionKm, relativeVelocityKmS))
	if norm(xiAxis) < 1e-9 {
		fallback := [3]float64{0, 0, 1}
		if math.Abs(velocityHat[2]) >= 0.9 {
			fallback = [3]float64{1, 0, 0}
		}
		xiAxis = unit(cross(velocityHat, fallback))
	}
	zetaAxis := unit(cross(velocityHat, xiAxis))
	missPerp := sub(relativePositionKm, scale(velocityHat, dot(relativePositionKm, velocityHat)))
	var combined [3][3]float64
	for i := 0; i < 3; i++ {
		for j := 0; j < 3; j++ {
			combined[i][j] = covarianceAKm2[i][j] + covarianceBKm2[i][j]
		}
	}
	project := func(axis [3]float64) [3]float64 {
		var out [3]float64
		for j := 0; j < 3; j++ {
			out[j] = axis[0]*combined[0][j] + axis[1]*combined[1][j] + axis[2]*combined[2][j]
		}
		return out
	}
	rowXi, rowZeta := project(xiAxis), project(zetaAxis)
	cxx := dot(rowXi, xiAxis)
	cxz := dot(rowXi, zetaAxis)
	czz := dot(rowZeta, zetaAxis)
	trace := cxx + czz
	discriminant := math.Sqrt(math.Max(0, math.Pow((cxx-czz)/2, 2)+cxz*cxz))
	return BPlane{
		XiKm:         dot(missPerp, xiAxis),
		ZetaKm:       dot(missPerp, zetaAxis),
		MissKm:       norm(missPerp),
		Covariance:   [3]float64{cxx, cxz, czz},
		MajorSigmaKm: math.Sqrt(math.Max(trace/2+discriminant, 0)),
		MinorSigmaKm: math.Sqrt(math.Max(trace/2-discriminant, 0)),
		AngleRad:     0.5 * math.Atan2(2*cxz, cxx-czz),
	}
}

// CovarianceEciKm2 rotates diagonal RTN sigmas into an ECI covariance.
func CovarianceEciKm2(sigmaRtnKm [3]float64, r, v [3]float64) [3][3]float64 {
	radial, transverse, normal := RtnBasis(r, v)
	axes := [3][3]float64{radial, transverse, normal}
	var covariance [3][3]float64
	for i := 0; i < 3; i++ {
		for j := 0; j < 3; j++ {
			sum := 0.0
			for k := 0; k < 3; k++ {
				sum += axes[k][i] * sigmaRtnKm[k] * sigmaRtnKm[k] * axes[k][j]
			}
			covariance[i][j] = sum
		}
	}
	return covariance
}

// CwStateTransition returns the Clohessy-Wiltshire STM (RTN, circular).
func CwStateTransition(dtS, meanMotionRadS float64) [6][6]float64 {
	n := meanMotionRadS
	nt := n * dtS
	c, s := math.Cos(nt), math.Sin(nt)
	return [6][6]float64{
		{4 - 3*c, 0, 0, s / n, 2 * (1 - c) / n, 0},
		{6 * (s - nt), 1, 0, -2 * (1 - c) / n, (4*s - 3*nt) / n, 0},
		{0, 0, c, 0, 0, s / n},
		{3 * n * s, 0, 0, c, 2 * s, 0},
		{6 * n * (c - 1), 0, 0, -2 * s, 4*c - 3, 0},
		{0, 0, -n * s, 0, 0, c},
	}
}

func inverse3(m [3][3]float64) [3][3]float64 {
	a, b, c := m[0][0], m[0][1], m[0][2]
	d, e, f := m[1][0], m[1][1], m[1][2]
	g, h, i := m[2][0], m[2][1], m[2][2]
	det := a*(e*i-f*h) - b*(d*i-f*g) + c*(d*h-e*g)
	if math.Abs(det) < 1e-18 {
		return [3][3]float64{}
	}
	return [3][3]float64{
		{(e*i - f*h) / det, (c*h - b*i) / det, (b*f - c*e) / det},
		{(f*g - d*i) / det, (a*i - c*g) / det, (c*d - a*f) / det},
		{(d*h - e*g) / det, (b*g - a*h) / det, (a*e - b*d) / det},
	}
}

// PlanCwAvoidance computes the minimum-norm impulsive CAM for a target miss.
func PlanCwAvoidance(relativePositionKm, relativeVelocityKmS [3]float64, meanMotionRadS, leadS, targetMissKm float64, covariance [3]float64, hardBodyKm float64) CwBurn {
	stm := CwStateTransition(leadS, meanMotionRadS)
	var phiRr, phiRv [3][3]float64
	for i := 0; i < 3; i++ {
		for j := 0; j < 3; j++ {
			phiRr[i][j] = stm[i][j]
			phiRv[i][j] = stm[i][3+j]
		}
	}
	state := [6]float64{relativePositionKm[0], relativePositionKm[1], relativePositionKm[2], relativeVelocityKmS[0], relativeVelocityKmS[1], relativeVelocityKmS[2]}
	var miss0 [3]float64
	for i := 0; i < 3; i++ {
		for j := 0; j < 3; j++ {
			miss0[i] += phiRr[i][j]*state[j] + phiRv[i][j]*state[3+j]
		}
	}
	miss0Norm := norm(miss0)
	var gram [3][3]float64
	for i := 0; i < 3; i++ {
		for j := 0; j < 3; j++ {
			for k := 0; k < 3; k++ {
				gram[i][j] += phiRv[i][k] * phiRv[j][k]
			}
		}
	}
	gramInverse := inverse3(gram)
	var shift [3]float64
	if miss0Norm < targetMissKm {
		shift = scale(miss0, (targetMissKm-miss0Norm)/math.Max(miss0Norm, 1e-9))
	}
	var lambda [3]float64
	for i := 0; i < 3; i++ {
		for j := 0; j < 3; j++ {
			lambda[i] += gramInverse[i][j] * shift[j]
		}
	}
	var deltaV [3]float64
	for i := 0; i < 3; i++ {
		for k := 0; k < 3; k++ {
			deltaV[i] += phiRv[k][i] * lambda[k]
		}
	}
	var miss1 [3]float64
	for i := 0; i < 3; i++ {
		miss1[i] = miss0[i] + phiRv[i][0]*deltaV[0] + phiRv[i][1]*deltaV[1] + phiRv[i][2]*deltaV[2]
	}
	return CwBurn{
		LeadS:              leadS,
		DeltaVKms:          deltaV,
		DeltaVMagnitudeKms: norm(deltaV),
		MissBeforeKm:       miss0Norm,
		MissAfterKm:        norm(miss1),
		ProbabilityBefore:  CollisionProbability(miss0[2], miss0[0], covariance, hardBodyKm),
		ProbabilityAfter:   CollisionProbability(miss1[2], miss1[0], covariance, hardBodyKm),
	}
}
