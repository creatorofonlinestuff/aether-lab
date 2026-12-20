// AetherLab Pontryagin bang-bang fuel/time-optimal controller.
//
// Vercel Go serverless endpoint: POST /api/optimal-control
// Min-time double integrator ẋ1 = x2, ẋ2 = u, |u| ≤ 1 with the switching
// parabola x1 = -½ x2 |x2| and u* = -sign(σ).
package handler

import (
	"encoding/json"
	"math"
	"net/http"
)

// PhasePoint is a state in the (x1, x2) phase plane.
type PhasePoint struct {
	X1 float64 `json:"x1"`
	X2 float64 `json:"x2"`
}

// Request is the phase-plane initial condition.
type Request struct {
	X1 float64 `json:"x1"`
	X2 float64 `json:"x2"`
	Dt float64 `json:"dt"`
}

// Response contains the optimal trajectory and the switching curve.
type Response struct {
	Points         []PhasePoint `json:"points"`
	SwitchingCurve []PhasePoint `json:"switchingCurve"`
	Controls       []float64    `json:"controls"`
	Switches       int          `json:"switches"`
	FinalTime      float64      `json:"finalTime"`
	FinalError     float64      `json:"finalError"`
	TimeToGo       float64      `json:"timeToGo"`
}

// SwitchingCurve is x1 = -½ x2 |x2|.
func SwitchingCurve(x2 float64) float64 {
	value := -0.5 * x2 * math.Abs(x2)
	if value == 0 {
		return 0
	}
	return value
}

// SwitchingFunction is σ = x1 + ½ x2 |x2|.
func SwitchingFunction(x1, x2 float64) float64 {
	return x1 + 0.5*x2*math.Abs(x2)
}

// OptimalControl returns u* = -sign(σ).
func OptimalControl(x1, x2 float64) float64 {
	sigma := SwitchingFunction(x1, x2)
	if sigma > 0 {
		return -1
	}
	if sigma < 0 {
		return 1
	}
	return 0
}

// Simulate integrates the closed-loop bang-bang policy to the origin.
func Simulate(x1, x2, dt float64) Response {
	if dt <= 0 || dt > 0.1 {
		dt = 0.002
	}
	points := []PhasePoint{{X1: x1, X2: x2}}
	u := OptimalControl(x1, x2)
	controls := []float64{u}
	switches := 0
	t := 0.0
	for k := 0; k < 400000 && t < 200; k++ {
		prevX2 := x2
		x2 += u * dt
		x1 += ((prevX2 + x2) / 2) * dt
		t += dt
		if len(points) < 2000 {
			points = append(points, PhasePoint{X1: x1, X2: x2})
		}
		threshold := math.Max(0.01, 2*dt*math.Max(1, math.Abs(x2)))
		if math.Abs(x1-SwitchingCurve(x2)) < threshold {
			finalU := -math.Copysign(1, x2)
			if finalU != u {
				switches++
				controls = append(controls, finalU)
			}
			t += math.Abs(x2)
			x1 = 0
			x2 = 0
			break
		}
		if nextU := OptimalControl(x1, x2); nextU != u && math.Abs(SwitchingFunction(x1, x2)) > 0.01 {
			switches++
			u = nextU
			controls = append(controls, u)
		}
	}
	curve := make([]PhasePoint, 0, 61)
	for k := 0; k < 61; k++ {
		x2s := -4 + 8*float64(k)/60
		curve = append(curve, PhasePoint{X1: SwitchingCurve(x2s), X2: x2s})
	}
	return Response{
		Points:         points,
		SwitchingCurve: curve,
		Controls:       controls,
		Switches:       switches,
		FinalTime:      t,
		FinalError:     math.Hypot(x1, x2),
		TimeToGo:       math.Abs(x2),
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
	if math.Abs(req.X1) > 1e6 || math.Abs(req.X2) > 1e6 || math.IsNaN(req.X1) || math.IsNaN(req.X2) {
		w.WriteHeader(http.StatusUnprocessableEntity)
		_ = json.NewEncoder(w).Encode(map[string]string{"error": "state out of bounds"})
		return
	}
	_ = json.NewEncoder(w).Encode(Simulate(req.X1, req.X2, req.Dt))
}
