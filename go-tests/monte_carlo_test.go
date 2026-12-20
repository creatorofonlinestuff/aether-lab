package gnc_test

import (
	"math"
	"testing"

	mc "aether-lab/api/monte-carlo"
)

func baseRequest() mc.Request {
	return mc.Request{
		R:          [3]float64{7000, 0, 0},
		V:          [3]float64{0, 7.5, 0.8},
		SigmaPosKm: 4,
		SigmaVelKm: 0.0008,
		Samples:    500,
		Dt:         900,
		Seed:       42,
	}
}

func TestEllipseBounds(t *testing.T) {
	res := mc.RunMonteCarlo(baseRequest())
	if !(res.SemiMajor3SigmaKm >= res.SemiMinor3SigmaKm && res.SemiMinor3SigmaKm >= 0) {
		t.Fatalf("invalid ellipse axes %f %f", res.SemiMajor3SigmaKm, res.SemiMinor3SigmaKm)
	}
	if math.IsNaN(res.AngleDeg) || res.SemiMajor3SigmaKm > 1000 {
		t.Fatalf("ellipse out of bounds: angle %f major %f", res.AngleDeg, res.SemiMajor3SigmaKm)
	}
}

func TestThreeSigmaContainment(t *testing.T) {
	res := mc.RunMonteCarlo(baseRequest())
	if res.ContainedFraction < 0.95 || res.ContainedFraction > 1 {
		t.Fatalf("3-sigma containment out of range: %f", res.ContainedFraction)
	}
}

func TestDeterministicAndFast(t *testing.T) {
	a := mc.RunMonteCarlo(baseRequest())
	b := mc.RunMonteCarlo(baseRequest())
	if a.Mean != b.Mean || a.SemiMajor3SigmaKm != b.SemiMajor3SigmaKm {
		t.Fatal("Monte Carlo must be deterministic for a fixed seed")
	}
	if a.ElapsedMicros > 50000 {
		t.Fatalf("500-sample dispersion took too long: %d us", a.ElapsedMicros)
	}
	if len(a.Samples) > 64 {
		t.Fatal("sample payload must be capped")
	}
}

func TestDispersionScalesWithSigma(t *testing.T) {
	tight := baseRequest()
	tight.SigmaVelKm = 0.0002
	loose := baseRequest()
	loose.SigmaVelKm = 0.002
	if mc.RunMonteCarlo(loose).SemiMajor3SigmaKm <= mc.RunMonteCarlo(tight).SemiMajor3SigmaKm {
		t.Fatal("larger velocity dispersion must widen the ellipse")
	}
}
