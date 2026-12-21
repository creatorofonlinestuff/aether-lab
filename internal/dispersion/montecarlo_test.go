package dispersion

import (
	"encoding/json"
	"math"
	"os"
	"testing"
)

type goldenEllipse struct {
	SemiMajorKm       float64 `json:"semiMajorKm"`
	SemiMinorKm       float64 `json:"semiMinorKm"`
	AngleRad          float64 `json:"angleRad"`
	ContainedFraction float64 `json:"containedFraction"`
}

type goldenFixture struct {
	Config         Config        `json:"config"`
	Sigma1         goldenEllipse `json:"sigma1"`
	Sigma3         goldenEllipse `json:"sigma3"`
	FirstPositions [][3]float64  `json:"firstPositions"`
}

func loadGolden(t *testing.T) goldenFixture {
	t.Helper()
	raw, err := os.ReadFile("testdata/dispersion_golden.json")
	if err != nil {
		t.Fatalf("read golden: %v", err)
	}
	var fixture goldenFixture
	if err := json.Unmarshal(raw, &fixture); err != nil {
		t.Fatalf("parse golden: %v", err)
	}
	return fixture
}

func TestGoldenParityWithTypeScript(t *testing.T) {
	fixture := loadGolden(t)
	result := Run(fixture.Config)
	if math.Abs(result.Sigma1.SemiMajorKm-fixture.Sigma1.SemiMajorKm) > 1e-9 {
		t.Fatalf("sigma1 major %v want %v", result.Sigma1.SemiMajorKm, fixture.Sigma1.SemiMajorKm)
	}
	if math.Abs(result.Sigma1.SemiMinorKm-fixture.Sigma1.SemiMinorKm) > 1e-9 {
		t.Fatalf("sigma1 minor %v want %v", result.Sigma1.SemiMinorKm, fixture.Sigma1.SemiMinorKm)
	}
	if math.Abs(result.Sigma3.SemiMajorKm-fixture.Sigma3.SemiMajorKm) > 1e-9 {
		t.Fatalf("sigma3 major %v want %v", result.Sigma3.SemiMajorKm, fixture.Sigma3.SemiMajorKm)
	}
	if math.Abs(result.Sigma3.SemiMinorKm-fixture.Sigma3.SemiMinorKm) > 1e-9 {
		t.Fatalf("sigma3 minor %v want %v", result.Sigma3.SemiMinorKm, fixture.Sigma3.SemiMinorKm)
	}
	for sample := 0; sample < len(fixture.FirstPositions); sample++ {
		for i := 0; i < 3; i++ {
			if math.Abs(result.FinalPositions[sample][i]-fixture.FirstPositions[sample][i]) > 1e-8 {
				t.Fatalf("sample %d component %d: %v want %v", sample, i, result.FinalPositions[sample][i], fixture.FirstPositions[sample][i])
			}
		}
	}
}

func TestDeterministicAndSeedSensitive(t *testing.T) {
	config := loadGolden(t).Config
	first := Run(config)
	second := Run(config)
	for sample := 0; sample < first.Samples; sample++ {
		for i := 0; i < 3; i++ {
			if first.FinalPositions[sample][i] != second.FinalPositions[sample][i] {
				t.Fatal("run is not deterministic")
			}
		}
	}
	config.Seed = 99
	other := Run(config)
	identical := true
	for sample := 0; sample < first.Samples; sample++ {
		for i := 0; i < 3; i++ {
			if first.FinalPositions[sample][i] != other.FinalPositions[sample][i] {
				identical = false
			}
		}
	}
	if identical {
		t.Fatal("different seeds produced identical samples")
	}
}

func TestEllipseContainment(t *testing.T) {
	result := Run(loadGolden(t).Config)
	if result.Sigma3.SemiMajorKm <= result.Sigma1.SemiMajorKm {
		t.Fatal("3-sigma ellipse must be larger than 1-sigma")
	}
	if result.Sigma1.ContainedFraction < 0.2 || result.Sigma1.ContainedFraction > 0.65 {
		t.Fatalf("1-sigma containment %v", result.Sigma1.ContainedFraction)
	}
	if result.Sigma3.ContainedFraction < 0.95 {
		t.Fatalf("3-sigma containment %v", result.Sigma3.ContainedFraction)
	}
}
