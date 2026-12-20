package gnc_test

import (
	"math"
	"testing"

	oc "aether-lab/api/optimal-control"
)

func TestSwitchingCurve(t *testing.T) {
	if math.Abs(oc.SwitchingCurve(2)-(-2)) > 1e-12 {
		t.Fatal("switching curve should be -0.5*x2*|x2|")
	}
	if math.Abs(oc.SwitchingCurve(-2)-2) > 1e-12 {
		t.Fatal("switching curve must be antisymmetric")
	}
	if oc.SwitchingCurve(0) != 0 {
		t.Fatal("curve at origin must be exactly zero")
	}
	if math.Abs(oc.SwitchingFunction(oc.SwitchingCurve(3), 3)) > 1e-12 {
		t.Fatal("curve must satisfy sigma = 0")
	}
}

func TestBangBangConverges(t *testing.T) {
	cases := [][2]float64{{10, 0}, {0, 5}, {-4, -2}, {3, -6}}
	for _, c := range cases {
		res := oc.Simulate(c[0], c[1], 0.002)
		if res.FinalError > 1e-3 {
			t.Fatalf("state %v did not converge, error %f", c, res.FinalError)
		}
		if res.Switches > 2 {
			t.Fatalf("state %v used %d switches", c, res.Switches)
		}
		for _, u := range res.Controls {
			if u != 1 && u != -1 {
				t.Fatalf("control must be bang-bang, got %f", u)
			}
		}
		if len(res.SwitchingCurve) != 61 {
			t.Fatalf("expected 61 switching curve samples, got %d", len(res.SwitchingCurve))
		}
	}
}

func TestOptimalControlSign(t *testing.T) {
	if oc.OptimalControl(-10, 0) != 1 {
		t.Fatal("left of origin should accelerate positive")
	}
	if oc.OptimalControl(10, 0) != -1 {
		t.Fatal("right of origin should accelerate negative")
	}
}
