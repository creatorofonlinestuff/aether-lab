package navlink

import (
	"encoding/json"
	"math"
	"os"
	"testing"
)

type dopCase struct {
	UserKm           Vec3        `json:"userKm"`
	Relays           []RelaySite `json:"relays"`
	ElevationMaskDeg float64     `json:"elevationMaskDeg"`
	Expected         DopResult   `json:"expected"`
}

type linkCase struct {
	Config   LinkConfig `json:"config"`
	Expected LinkResult `json:"expected"`
}

type fixture struct {
	NavLink struct {
		Dop  []dopCase  `json:"dop"`
		Link []linkCase `json:"link"`
	} `json:"navLink"`
}

func loadFixture(t *testing.T) fixture {
	t.Helper()
	raw, err := os.ReadFile("../../shared/astro-vectors.json")
	if err != nil {
		t.Fatalf("read shared fixture: %v", err)
	}
	var f fixture
	if err := json.Unmarshal(raw, &f); err != nil {
		t.Fatalf("parse shared fixture: %v", err)
	}
	if len(f.NavLink.Dop) == 0 || len(f.NavLink.Link) == 0 {
		t.Fatal("shared fixture is missing navLink cases")
	}
	return f
}

func closeEnough(got, want float64) bool {
	return math.Abs(got-want) <= 1e-9*math.Max(1, math.Max(math.Abs(got), math.Abs(want)))
}

func TestDopParityWithTypeScript(t *testing.T) {
	f := loadFixture(t)
	for _, c := range f.NavLink.Dop {
		got := RelayDop(c.UserKm, c.Relays, c.ElevationMaskDeg)
		if got.Visible != c.Expected.Visible {
			t.Fatalf("visible: got %d want %d", got.Visible, c.Expected.Visible)
		}
		for name, pair := range map[string][2]float64{
			"gdop": {got.Gdop, c.Expected.Gdop},
			"pdop": {got.Pdop, c.Expected.Pdop},
			"hdop": {got.Hdop, c.Expected.Hdop},
			"vdop": {got.Vdop, c.Expected.Vdop},
			"tdop": {got.Tdop, c.Expected.Tdop},
		} {
			if !closeEnough(pair[0], pair[1]) {
				t.Fatalf("%s: got %.17g want %.17g", name, pair[0], pair[1])
			}
		}
	}
}

func TestLinkBudgetParityWithTypeScript(t *testing.T) {
	f := loadFixture(t)
	for _, c := range f.NavLink.Link {
		got := LinkBudget(c.Config)
		for name, pair := range map[string][2]float64{
			"fspl":     {got.FsplDb, c.Expected.FsplDb},
			"received": {got.ReceivedPowerDbW, c.Expected.ReceivedPowerDbW},
			"noise":    {got.NoisePowerDbW, c.Expected.NoisePowerDbW},
			"ebn0":     {got.EbN0Db, c.Expected.EbN0Db},
			"required": {got.RequiredEbN0Db, c.Expected.RequiredEbN0Db},
			"margin":   {got.LinkMarginDb, c.Expected.LinkMarginDb},
			"maxRate":  {got.MaxDataRateKbps, c.Expected.MaxDataRateKbps},
		} {
			if !closeEnough(pair[0], pair[1]) {
				t.Fatalf("%s: got %.17g want %.17g", name, pair[0], pair[1])
			}
		}
		if got.Closes != c.Expected.Closes {
			t.Fatalf("closes: got %v want %v", got.Closes, c.Expected.Closes)
		}
	}
}

func TestTetrahedronAnalyticDop(t *testing.T) {
	s := 1000 / math.Sqrt(3)
	relays := []RelaySite{
		{ID: "A", PositionKm: Vec3{s, s, s}},
		{ID: "B", PositionKm: Vec3{s, -s, -s}},
		{ID: "C", PositionKm: Vec3{-s, s, -s}},
		{ID: "D", PositionKm: Vec3{-s, -s, s}},
	}
	got := RelayDop(Vec3{}, relays, -90)
	if math.Abs(got.Pdop-1.5) > 1e-12 || math.Abs(got.Gdop-math.Sqrt(2.5)) > 1e-12 {
		t.Fatalf("tetrahedron dop: %+v", got)
	}
}

func TestCoplanarGeometryIsSingular(t *testing.T) {
	relays := []RelaySite{
		{PositionKm: Vec3{1000, 0, 0}},
		{PositionKm: Vec3{-1000, 0, 0}},
		{PositionKm: Vec3{0, 1000, 0}},
		{PositionKm: Vec3{0, -1000, 0}},
	}
	if got := RelayDop(Vec3{}, relays, -90); !math.IsInf(got.Gdop, 1) {
		t.Fatalf("expected infinite GDOP for coplanar relays, got %v", got.Gdop)
	}
}
