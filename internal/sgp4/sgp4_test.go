package sgp4

import (
	"encoding/json"
	"math"
	"os"
	"testing"
)

type vectorFixture struct {
	ToleranceKm  float64 `json:"toleranceKm"`
	ToleranceKmS float64 `json:"toleranceKmS"`
	Cases        map[string]struct {
		Line1 string `json:"line1"`
		Line2 string `json:"line2"`
		Rows  []struct {
			TMin float64   `json:"tMin"`
			R    []float64 `json:"r"`
			V    []float64 `json:"v"`
		} `json:"rows"`
	} `json:"cases"`
}

func loadFixture(t *testing.T) vectorFixture {
	t.Helper()
	raw, err := os.ReadFile("../../shared/sgp4-vectors.json")
	if err != nil {
		t.Fatalf("read fixture: %v", err)
	}
	var fixture vectorFixture
	if err := json.Unmarshal(raw, &fixture); err != nil {
		t.Fatalf("parse fixture: %v", err)
	}
	return fixture
}

func TestSharedVectors(t *testing.T) {
	fixture := loadFixture(t)
	for name, entry := range fixture.Cases {
		record := TwoLine2Satrec(entry.Line1, entry.Line2)
		for _, row := range entry.Rows {
			r, v, ok := record.Sgp4(row.TMin)
			if !ok {
				t.Fatalf("%s t=%v error %d", name, row.TMin, record.Error)
			}
			for axis := 0; axis < 3; axis++ {
				if diff := math.Abs(r.X - row.R[0]); axis == 0 && diff > fixture.ToleranceKm {
					t.Errorf("%s t=%v r[0] diff %v", name, row.TMin, diff)
				}
				if diff := math.Abs(r.Y - row.R[1]); axis == 1 && diff > fixture.ToleranceKm {
					t.Errorf("%s t=%v r[1] diff %v", name, row.TMin, diff)
				}
				if diff := math.Abs(r.Z - row.R[2]); axis == 2 && diff > fixture.ToleranceKm {
					t.Errorf("%s t=%v r[2] diff %v", name, row.TMin, diff)
				}
				if diff := math.Abs(v.X - row.V[0]); axis == 0 && diff > fixture.ToleranceKmS {
					t.Errorf("%s t=%v v[0] diff %v", name, row.TMin, diff)
				}
				if diff := math.Abs(v.Y - row.V[1]); axis == 1 && diff > fixture.ToleranceKmS {
					t.Errorf("%s t=%v v[1] diff %v", name, row.TMin, diff)
				}
				if diff := math.Abs(v.Z - row.V[2]); axis == 2 && diff > fixture.ToleranceKmS {
					t.Errorf("%s t=%v v[2] diff %v", name, row.TMin, diff)
				}
			}
		}
	}
}

func TestDeepSpaceBranch(t *testing.T) {
	fixture := loadFixture(t)
	for _, name := range []string{"MOLNIYA", "GEO", "GPS"} {
		entry := fixture.Cases[name]
		if !TwoLine2Satrec(entry.Line1, entry.Line2).IsDeepSpace() {
			t.Errorf("%s should use SDP4", name)
		}
	}
	entry := fixture.Cases["LEO_ISS"]
	if TwoLine2Satrec(entry.Line1, entry.Line2).IsDeepSpace() {
		t.Errorf("LEO_ISS should use SGP4")
	}
}
