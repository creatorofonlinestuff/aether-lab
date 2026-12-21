// Package dispersion implements the burn-execution Monte Carlo dispersion
// used by the Mission Control UI. It mirrors
// src/sim/monteCarloDispersion.ts bit for bit: a 32-bit LCG, Box-Muller
// Gaussians and classic RK4 two-body propagation.
package dispersion

import "math"

// Config controls the dispersion run.
type Config struct {
	State0            [6]float64 `json:"state0"`
	Mu                float64    `json:"mu"`
	BurnTimeS         float64    `json:"burnTimeS"`
	DurationS         float64    `json:"durationS"`
	Samples           int        `json:"samples"`
	DvSigmaKmS        float64    `json:"dvSigmaKmS"`
	PointingSigmaRad  float64    `json:"pointingSigmaRad"`
	NominalDv         [3]float64 `json:"nominalDv"`
	ReferenceSpeedKmS float64    `json:"referenceSpeedKmS"`
	Seed              uint32     `json:"seed"`
	DtS               float64    `json:"dtS"`
}

// Ellipse is a projected arrival ellipse.
type Ellipse struct {
	SemiMajorKm       float64
	SemiMinorKm       float64
	AngleRad          float64
	ContainedFraction float64
}

// Result is the arrival cloud summary.
type Result struct {
	Samples        int
	FinalPositions [][3]float64
	Mean           [3]float64
	Sigma1         Ellipse
	Sigma3         Ellipse
}

// Random is the shared 32-bit LCG.
type Random struct {
	state uint32
}

// NewRandom seeds the generator.
func NewRandom(seed uint32) *Random { return &Random{state: seed} }

// NextU32 returns the raw LCG output.
func (r *Random) NextU32() uint32 {
	r.state = r.state*1664525 + 1013904223
	return r.state
}

// Next returns a uniform double in [0, 1).
func (r *Random) Next() float64 { return float64(r.NextU32()) / (1 << 32) }

// Gaussian returns a standard normal via Box-Muller.
func (r *Random) Gaussian() float64 {
	u := math.Max(r.Next(), 1e-12)
	v := r.Next()
	return math.Sqrt(-2*math.Log(u)) * math.Cos(2*math.Pi*v)
}

func rk4(r, v [3]float64, h, mu float64) ([3]float64, [3]float64) {
	accel := func(p [3]float64) [3]float64 {
		rr := math.Sqrt(p[0]*p[0] + p[1]*p[1] + p[2]*p[2])
		k := -mu / (rr * rr * rr)
		return [3]float64{p[0] * k, p[1] * k, p[2] * k}
	}
	k1r := v
	k1v := accel(r)
	var k2r, k3r, k4r, k2v, k3v, k4v [3]float64
	for i := 0; i < 3; i++ {
		k2r[i] = v[i] + h/2*k1v[i]
	}
	k2v = accel([3]float64{r[0] + h/2*k1r[0], r[1] + h/2*k1r[1], r[2] + h/2*k1r[2]})
	for i := 0; i < 3; i++ {
		k3r[i] = v[i] + h/2*k2v[i]
	}
	k3v = accel([3]float64{r[0] + h/2*k2r[0], r[1] + h/2*k2r[1], r[2] + h/2*k2r[2]})
	for i := 0; i < 3; i++ {
		k4r[i] = v[i] + h*k3v[i]
	}
	k4v = accel([3]float64{r[0] + h*k3r[0], r[1] + h*k3r[1], r[2] + h*k3r[2]})
	var nr, nv [3]float64
	for i := 0; i < 3; i++ {
		nr[i] = r[i] + h/6*(k1r[i]+2*k2r[i]+2*k3r[i]+k4r[i])
		nv[i] = v[i] + h/6*(k1v[i]+2*k2v[i]+2*k3v[i]+k4v[i])
	}
	return nr, nv
}

func propagate(r, v [3]float64, steps int, h, mu float64) ([3]float64, [3]float64) {
	pos, vel := r, v
	for step := 0; step < steps; step++ {
		pos, vel = rk4(pos, vel, h, mu)
	}
	return pos, vel
}

func norm3(v [3]float64) float64 { return math.Sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]) }

func normalize(v [3]float64) [3]float64 {
	n := math.Sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2])
	if n == 0 {
		n = 1
	}
	return [3]float64{v[0] / n, v[1] / n, v[2] / n}
}

func cross(a, b [3]float64) [3]float64 {
	return [3]float64{a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]}
}

func isNonZero(v [3]float64) bool {
	const eps = 1e-9
	return math.Abs(v[0]) > eps || math.Abs(v[1]) > eps || math.Abs(v[2]) > eps
}

func ellipseFromCovariance(cov [2][2]float64, projected [][2]float64, sigma float64) Ellipse {
	c11, c22, c12 := cov[0][0], cov[1][1], cov[0][1]
	mean := (c11 + c22) / 2
	radius := math.Hypot((c11-c22)/2, c12)
	lambdaMajor := math.Max(mean+radius, 0)
	lambdaMinor := math.Max(mean-radius, 0)
	angle := 0.5 * math.Atan2(2*c12, c11-c22)
	inside := 0
	cos, sin := math.Cos(angle), math.Sin(angle)
	for _, point := range projected {
		u := cos*point[0] + sin*point[1]
		v := -sin*point[0] + cos*point[1]
		distanceSq := u*u/math.Max(lambdaMajor, 1e-18) + v*v/math.Max(lambdaMinor, 1e-18)
		if distanceSq <= sigma*sigma*(1+1e-12) {
			inside++
		}
	}
	fraction := 0.0
	if len(projected) > 0 {
		fraction = float64(inside) / float64(len(projected))
	}
	return Ellipse{
		SemiMajorKm:       sigma * math.Sqrt(lambdaMajor),
		SemiMinorKm:       sigma * math.Sqrt(lambdaMinor),
		AngleRad:          angle,
		ContainedFraction: fraction,
	}
}

// Run executes the dispersion Monte Carlo.
func Run(config Config) Result {
	samples := config.Samples
	if samples <= 0 {
		samples = 100
	}
	dvSigma := config.DvSigmaKmS
	pointingSigma := config.PointingSigmaRad
	nominal := config.NominalDv
	referenceSpeed := config.ReferenceSpeedKmS
	if referenceSpeed == 0 {
		referenceSpeed = math.Sqrt(nominal[0]*nominal[0] + nominal[1]*nominal[1] + nominal[2]*nominal[2])
		if referenceSpeed == 0 {
			referenceSpeed = 1
		}
	}
	dt := config.DtS
	if dt <= 0 {
		dt = 20
	}
	totalSteps := int(math.Ceil(config.DurationS / dt))
	if totalSteps < 2 {
		totalSteps = 2
	}
	h := config.DurationS / float64(totalSteps)
	burnStep := int(math.Round(config.BurnTimeS / h))
	if burnStep < 1 {
		burnStep = 1
	}
	if burnStep > totalSteps-1 {
		burnStep = totalSteps - 1
	}
	random := NewRandom(config.Seed)
	state := config.State0
	direction := [3]float64{state[3], state[4], state[5]}
	if norm3(nominal) > 1e-12 {
		direction = nominal
	}
	direction = normalize(direction)
	withZ := cross(direction, [3]float64{0, 0, 1})
	var transverseA [3]float64
	if isNonZero(withZ) {
		transverseA = normalize(withZ)
	} else {
		transverseA = normalize(cross(direction, [3]float64{0, 1, 0}))
	}
	transverseB := cross(direction, transverseA)
	finalPositions := make([][3]float64, samples)
	var mean [3]float64
	for sample := 0; sample < samples; sample++ {
		dvMagnitude := dvSigma * random.Gaussian()
		pointingA := pointingSigma * random.Gaussian()
		pointingB := pointingSigma * random.Gaussian()
		var burn [3]float64
		for i := 0; i < 3; i++ {
			burn[i] = nominal[i] + dvMagnitude*direction[i] + referenceSpeed*(pointingA*transverseA[i]+pointingB*transverseB[i])
		}
		r0 := [3]float64{state[0], state[1], state[2]}
		v0 := [3]float64{state[3], state[4], state[5]}
		beforeR, beforeV := propagate(r0, v0, burnStep, h, config.Mu)
		for i := 0; i < 3; i++ {
			beforeV[i] += burn[i]
		}
		afterR, _ := propagate(beforeR, beforeV, totalSteps-burnStep, h, config.Mu)
		finalPositions[sample] = afterR
		for i := 0; i < 3; i++ {
			mean[i] += afterR[i] / float64(samples)
		}
	}
	_, meanVelocity := propagate(
		[3]float64{state[0], state[1], state[2]},
		[3]float64{state[3], state[4], state[5]},
		totalSteps,
		h,
		config.Mu,
	)
	normal := normalize(meanVelocity)
	withZ = cross(normal, [3]float64{0, 0, 1})
	var e1 [3]float64
	if isNonZero(withZ) {
		e1 = normalize(withZ)
	} else {
		e1 = normalize(cross(normal, [3]float64{0, 1, 0}))
	}
	e2 := cross(normal, e1)
	projected := make([][2]float64, samples)
	var cov [2][2]float64
	denominator := math.Max(1, float64(samples-1))
	for sample := 0; sample < samples; sample++ {
		d := [3]float64{
			finalPositions[sample][0] - mean[0],
			finalPositions[sample][1] - mean[1],
			finalPositions[sample][2] - mean[2],
		}
		u := d[0]*e1[0] + d[1]*e1[1] + d[2]*e1[2]
		v := d[0]*e2[0] + d[1]*e2[1] + d[2]*e2[2]
		projected[sample] = [2]float64{u, v}
		cov[0][0] += u * u / denominator
		cov[1][1] += v * v / denominator
		cov[0][1] += u * v / denominator
	}
	cov[1][0] = cov[0][1]
	return Result{
		Samples:        samples,
		FinalPositions: finalPositions,
		Mean:           mean,
		Sigma1:         ellipseFromCovariance(cov, projected, 1),
		Sigma3:         ellipseFromCovariance(cov, projected, 3),
	}
}
