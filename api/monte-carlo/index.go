// AetherLab Monte Carlo dispersion engine.
//
// Vercel Go serverless endpoint: POST /api/monte-carlo
// Propagates 500 randomized launch/burn dispersions with universal-variable
// two-body motion and returns the 3-sigma insertion ellipse.
package handler

import (
	"encoding/json"
	"math"
	"net/http"
	"time"
)

// Request describes the nominal state and dispersion levels.
type Request struct {
	R          [3]float64 `json:"r"`
	V          [3]float64 `json:"v"`
	SigmaPosKm float64    `json:"sigmaPosKm"`
	SigmaVelKm float64    `json:"sigmaVelKmS"`
	Samples    int        `json:"samples"`
	Dt         float64    `json:"dt"`
	Seed       uint64     `json:"seed"`
}

// Response carries the dispersion statistics and the 3-sigma ellipse.
type Response struct {
	Mean               [3]float64   `json:"mean"`
	StdDevKm           [3]float64   `json:"stdDevKm"`
	SemiMajor3SigmaKm  float64      `json:"semiMajor3SigmaKm"`
	SemiMinor3SigmaKm  float64      `json:"semiMinor3SigmaKm"`
	AngleDeg           float64      `json:"angleDeg"`
	ContainedFraction  float64      `json:"containedFraction"`
	Samples            [][3]float64 `json:"samples"`
	ElapsedMicros      int64        `json:"elapsedMicros"`
}

const muEarth = 398600.4418

func norm(a [3]float64) float64 {
	return math.Sqrt(a[0]*a[0] + a[1]*a[1] + a[2]*a[2])
}

func dot(a, b [3]float64) float64 {
	return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]
}

func stumpffC(z float64) float64 {
	if z > 1e-8 {
		s := math.Sqrt(z)
		return (1 - math.Cos(s)) / z
	}
	if z < -1e-8 {
		s := math.Sqrt(-z)
		return (math.Cosh(s) - 1) / -z
	}
	return 0.5 - z/24 + z*z/720
}

func stumpffS(z float64) float64 {
	if z > 1e-8 {
		s := math.Sqrt(z)
		return (s - math.Sin(s)) / (s * s * s)
	}
	if z < -1e-8 {
		s := math.Sqrt(-z)
		return (math.Sinh(s) - s) / (s * s * s)
	}
	return 1.0/6.0 - z/120 + z*z/5040
}

func propagate(r0, v0 [3]float64, dt, mu float64) [3]float64 {
	r0m := norm(r0)
	v0m := norm(v0)
	vr0 := dot(r0, v0) / r0m
	alpha := 2/r0m - v0m*v0m/mu
	sqrtMu := math.Sqrt(mu)
	chi := sqrtMu * dt / r0m
	if alpha > 1e-9 {
		chi = sqrtMu * dt * alpha
	}
	for k := 0; k < 100; k++ {
		z := alpha * chi * chi
		c := stumpffC(z)
		s := stumpffS(z)
		f := (r0m*vr0/sqrtMu)*chi*chi*c + (1-alpha*r0m)*chi*chi*chi*s + r0m*chi - sqrtMu*dt
		df := (r0m*vr0/sqrtMu)*chi*(1-z*s) + (1-alpha*r0m)*chi*chi*c + r0m
		delta := f / df
		chi -= delta
		if math.Abs(delta) < 1e-11 {
			break
		}
	}
	z := alpha * chi * chi
	c := stumpffC(z)
	s := stumpffS(z)
	f := 1 - chi*chi/r0m*c
	g := dt - chi*chi*chi/sqrtMu*s
	return [3]float64{f*r0[0] + g*v0[0], f*r0[1] + g*v0[1], f*r0[2] + g*v0[2]}
}

type rng struct{ state uint64 }

func (r *rng) next() float64 {
	r.state ^= r.state << 13
	r.state ^= r.state >> 7
	r.state ^= r.state << 17
	return float64(r.state>>11) / float64(1<<53)
}

func (r *rng) gaussian() float64 {
	u := math.Max(r.next(), 1e-12)
	v := r.next()
	return math.Sqrt(-2*math.Log(u)) * math.Cos(2*math.Pi*v)
}

// RunMonteCarlo disperses the state, propagates every sample and fits the 3σ ellipse.
func RunMonteCarlo(req Request) Response {
	start := time.Now()
	if req.Samples <= 0 || req.Samples > 2000 {
		req.Samples = 500
	}
	if req.Dt <= 0 || req.Dt > 86400*30 {
		req.Dt = 900
	}
	if req.SigmaPosKm <= 0 {
		req.SigmaPosKm = 4
	}
	if req.SigmaVelKm <= 0 {
		req.SigmaVelKm = 0.0008
	}
	if req.Seed == 0 {
		req.Seed = 42
	}
	generator := &rng{state: req.Seed | 1}
	positions := make([][3]float64, 0, req.Samples)
	for k := 0; k < req.Samples; k++ {
		r := [3]float64{
			req.R[0] + generator.gaussian()*req.SigmaPosKm,
			req.R[1] + generator.gaussian()*req.SigmaPosKm,
			req.R[2] + generator.gaussian()*req.SigmaPosKm,
		}
		v := [3]float64{
			req.V[0] + generator.gaussian()*req.SigmaVelKm,
			req.V[1] + generator.gaussian()*req.SigmaVelKm,
			req.V[2] + generator.gaussian()*req.SigmaVelKm,
		}
		positions = append(positions, propagate(r, v, req.Dt, muEarth))
	}

	var mean [3]float64
	for _, p := range positions {
		mean[0] += p[0] / float64(len(positions))
		mean[1] += p[1] / float64(len(positions))
		mean[2] += p[2] / float64(len(positions))
	}

	radial := [3]float64{mean[0], mean[1], mean[2]}
	rm := norm(radial)
	radial = [3]float64{radial[0] / rm, radial[1] / rm, radial[2] / rm}
	aid := [3]float64{0, 0, 1}
	if math.Abs(radial[2]) > 0.9 {
		aid = [3]float64{0, 1, 0}
	}
	uAxis := [3]float64{
		radial[1]*aid[2] - radial[2]*aid[1],
		radial[2]*aid[0] - radial[0]*aid[2],
		radial[0]*aid[1] - radial[1]*aid[0],
	}
	un := norm(uAxis)
	uAxis = [3]float64{uAxis[0] / un, uAxis[1] / un, uAxis[2] / un}
	vAxis := [3]float64{
		radial[1]*uAxis[2] - radial[2]*uAxis[1],
		radial[2]*uAxis[0] - radial[0]*uAxis[2],
		radial[0]*uAxis[1] - radial[1]*uAxis[0],
	}

	var sxx, syy, sxy float64
	var stdDev [3]float64
	for _, p := range positions {
		d := [3]float64{p[0] - mean[0], p[1] - mean[1], p[2] - mean[2]}
		stdDev[0] += d[0] * d[0]
		stdDev[1] += d[1] * d[1]
		stdDev[2] += d[2] * d[2]
		px := dot(d, uAxis)
		py := dot(d, vAxis)
		sxx += px * px
		syy += py * py
		sxy += px * py
	}
	denom := float64(len(positions) - 1)
	sxx /= denom
	syy /= denom
	sxy /= denom
	for i := 0; i < 3; i++ {
		stdDev[i] = math.Sqrt(stdDev[i] / denom)
	}
	trace := sxx + syy
	det := sxx*syy - sxy*sxy
	disc := math.Sqrt(math.Max(0, trace*trace/4-det))
	lambda1 := trace/2 + disc
	lambda2 := math.Max(0, trace/2-disc)
	angle := 0.5 * math.Atan2(2*sxy, sxx-syy) * 180 / math.Pi

	contained := 0
	if lambda1 > 1e-12 && lambda2 > 1e-12 {
		for _, p := range positions {
			d := [3]float64{p[0] - mean[0], p[1] - mean[1], p[2] - mean[2]}
			px := dot(d, uAxis)
			py := dot(d, vAxis)
			if px*px/lambda1+py*py/lambda2 <= 9 {
				contained++
			}
		}
	}

	plotted := positions
	if len(plotted) > 64 {
		plotted = plotted[:64]
	}
	return Response{
		Mean:              mean,
		StdDevKm:          stdDev,
		SemiMajor3SigmaKm: 3 * math.Sqrt(lambda1),
		SemiMinor3SigmaKm: 3 * math.Sqrt(lambda2),
		AngleDeg:          angle,
		ContainedFraction: float64(contained) / float64(len(positions)),
		Samples:           plotted,
		ElapsedMicros:     time.Since(start).Microseconds(),
	}
}

// Handler is the Vercel Go function entrypoint.
func Handler(w http.ResponseWriter, r *http.Request) {
	w.Header().Set("Content-Type", "application/json")
	w.Header().Set("Cache-Control", "no-store")
	if r.Method == http.MethodOptions {
		w.WriteHeader(http.StatusNoContent)
		return
	}
	if r.Method != http.MethodPost {
		w.WriteHeader(http.StatusMethodNotAllowed)
		_ = json.NewEncoder(w).Encode(map[string]string{"error": "POST required"})
		return
	}
	body := http.MaxBytesReader(w, r.Body, 1<<20)
	var req Request
	if err := json.NewDecoder(body).Decode(&req); err != nil {
		w.WriteHeader(http.StatusBadRequest)
		_ = json.NewEncoder(w).Encode(map[string]string{"error": "invalid JSON body"})
		return
	}
	if norm(req.R) < 1000 || norm(req.R) > 1e6 || norm(req.V) > 100 {
		w.WriteHeader(http.StatusUnprocessableEntity)
		_ = json.NewEncoder(w).Encode(map[string]string{"error": "state out of bounds"})
		return
	}
	_ = json.NewEncoder(w).Encode(RunMonteCarlo(req))
}
