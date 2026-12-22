package descent6dof

import (
	"encoding/json"
	"math"
	"os"
	"testing"
)

type kernelCase struct {
	State    [18]float64 `json:"state"`
	Control  [7]float64  `json:"control"`
	Plant    Plant       `json:"plant"`
	Expected [18]float64 `json:"expected"`
}

type rk4Case struct {
	State    [18]float64 `json:"state"`
	Control  [7]float64  `json:"control"`
	Dt       float64     `json:"dt"`
	Substeps int         `json:"substeps"`
	Plant    Plant       `json:"plant"`
	Expected [18]float64 `json:"expected"`
}

type goldenFixture struct {
	Tolerance      float64 `json:"tolerance"`
	DualQuaternion []struct {
		Attitude          [4]float64 `json:"attitude"`
		Translation       [3]float64 `json:"translation"`
		SecondAttitude    [4]float64 `json:"secondAttitude"`
		SecondTranslation [3]float64 `json:"secondTranslation"`
		Point             [3]float64 `json:"point"`
		ExpectedPose      struct {
			Attitude [4]float64 `json:"attitude"`
			Position [3]float64 `json:"position"`
		} `json:"expectedPose"`
		ExpectedComposed struct {
			Real [4]float64 `json:"real"`
			Dual [4]float64 `json:"dual"`
		} `json:"expectedComposed"`
		ExpectedPoint [3]float64 `json:"expectedPoint"`
		ExpectedError struct {
			Position [3]float64 `json:"position"`
			AngleRad float64    `json:"angleRad"`
		} `json:"expectedError"`
	} `json:"dualQuaternion"`
	HazardProjection []struct {
		Position                  [3]float64 `json:"position"`
		Hazards                   []Hazard   `json:"hazards"`
		MarginM                   float64    `json:"marginM"`
		ExpectedProjected         [3]float64 `json:"expectedProjected"`
		ExpectedClearance         *float64   `json:"expectedClearance"`
		ExpectedCylinderClearance *float64   `json:"expectedCylinderClearance"`
	} `json:"hazardProjection"`
	Slosh []struct {
		State        [4]float64 `json:"state"`
		LateralAccel [2]float64 `json:"lateralAccel"`
		H            float64    `json:"h"`
		Model        SloshModel `json:"model"`
		Expected     [4]float64 `json:"expected"`
	} `json:"slosh"`
	RigidBodyDerivative []kernelCase `json:"rigidBodyDerivative"`
	RK4Step             []rk4Case    `json:"rk4Step"`
}

func loadGolden(t *testing.T) goldenFixture {
	t.Helper()
	raw, err := os.ReadFile("../../shared/descent6dof-vectors.json")
	if err != nil {
		t.Fatalf("read golden: %v", err)
	}
	var fixture goldenFixture
	if err := json.Unmarshal(raw, &fixture); err != nil {
		t.Fatalf("parse golden: %v", err)
	}
	return fixture
}

func closeEnough(a, b, tol float64) bool {
	return math.Abs(a-b) <= tol*math.Max(1, math.Max(math.Abs(a), math.Abs(b)))
}

func TestDualQuaternionParity(t *testing.T) {
	fixture := loadGolden(t)
	tol := fixture.Tolerance
	for _, c := range fixture.DualQuaternion {
		pose := DualQuatFromPose(c.Attitude, c.Translation)
		attitude, position := DualQuatToPose(pose)
		for i := 0; i < 4; i++ {
			if !closeEnough(attitude[i], c.ExpectedPose.Attitude[i], tol) {
				t.Fatalf("pose attitude[%d]: %v want %v", i, attitude[i], c.ExpectedPose.Attitude[i])
			}
		}
		for i := 0; i < 3; i++ {
			if !closeEnough(position[i], c.ExpectedPose.Position[i], tol) {
				t.Fatalf("pose position[%d]: %v want %v", i, position[i], c.ExpectedPose.Position[i])
			}
		}
		second := DualQuatFromPose(c.SecondAttitude, c.SecondTranslation)
		composed := DualQuatMultiply(pose, second)
		for i := 0; i < 4; i++ {
			if !closeEnough(composed.Real[i], c.ExpectedComposed.Real[i], tol) {
				t.Fatalf("composed real[%d]: %v want %v", i, composed.Real[i], c.ExpectedComposed.Real[i])
			}
			if !closeEnough(composed.Dual[i], c.ExpectedComposed.Dual[i], tol) {
				t.Fatalf("composed dual[%d]: %v want %v", i, composed.Dual[i], c.ExpectedComposed.Dual[i])
			}
		}
		point := DualQuatTransformPoint(pose, c.Point)
		for i := 0; i < 3; i++ {
			if !closeEnough(point[i], c.ExpectedPoint[i], tol) {
				t.Fatalf("point[%d]: %v want %v", i, point[i], c.ExpectedPoint[i])
			}
		}
		errorPosition, errorAngle := DualQuatPoseError(pose, composed)
		for i := 0; i < 3; i++ {
			if !closeEnough(errorPosition[i], c.ExpectedError.Position[i], tol) {
				t.Fatalf("error[%d]: %v want %v", i, errorPosition[i], c.ExpectedError.Position[i])
			}
		}
		if !closeEnough(errorAngle, c.ExpectedError.AngleRad, tol) {
			t.Fatalf("error angle: %v want %v", errorAngle, c.ExpectedError.AngleRad)
		}
	}
}

func TestHazardProjectionParity(t *testing.T) {
	fixture := loadGolden(t)
	tol := fixture.Tolerance
	for _, c := range fixture.HazardProjection {
		projected := ProjectHazards(c.Position, c.Hazards, c.MarginM)
		for i := 0; i < 3; i++ {
			if !closeEnough(projected[i], c.ExpectedProjected[i], tol) {
				t.Fatalf("projected[%d]: %v want %v", i, projected[i], c.ExpectedProjected[i])
			}
		}
		clearance := MinHazardClearance(projected, c.Hazards)
		if c.ExpectedClearance == nil {
			if !math.IsInf(clearance, 1) {
				t.Fatalf("clearance: %v want +Inf", clearance)
			}
		} else if !closeEnough(clearance, *c.ExpectedClearance, tol) {
			t.Fatalf("clearance: %v want %v", clearance, *c.ExpectedClearance)
		}
		cylinder := HazardClearance(projected, c.Hazards[0])
		if c.ExpectedCylinderClearance == nil {
			if !math.IsInf(cylinder, 1) {
				t.Fatalf("cylinder clearance: %v want +Inf", cylinder)
			}
		} else if !closeEnough(cylinder, *c.ExpectedCylinderClearance, tol) {
			t.Fatalf("cylinder clearance: %v want %v", cylinder, *c.ExpectedCylinderClearance)
		}
	}
}

func TestSloshParity(t *testing.T) {
	fixture := loadGolden(t)
	tol := fixture.Tolerance
	for _, c := range fixture.Slosh {
		got := SloshStep(c.State, c.LateralAccel, c.H, c.Model)
		for i := 0; i < 4; i++ {
			if !closeEnough(got[i], c.Expected[i], tol) {
				t.Fatalf("slosh[%d]: %v want %v", i, got[i], c.Expected[i])
			}
		}
	}
}

func TestRigidBodyDerivativeParity(t *testing.T) {
	fixture := loadGolden(t)
	tol := fixture.Tolerance
	for _, c := range fixture.RigidBodyDerivative {
		got := RigidBodyDerivative(c.State, c.Control, c.Plant)
		for i := 0; i < 18; i++ {
			if !closeEnough(got[i], c.Expected[i], tol) {
				t.Fatalf("derivative[%d]: %v want %v", i, got[i], c.Expected[i])
			}
		}
	}
}

func TestRK4Parity(t *testing.T) {
	fixture := loadGolden(t)
	tol := fixture.Tolerance
	for _, c := range fixture.RK4Step {
		got := RK4Step(c.State, c.Control, c.Dt, c.Plant, c.Substeps)
		for i := 0; i < 18; i++ {
			if !closeEnough(got[i], c.Expected[i], tol) {
				t.Fatalf("rk4[%d]: %v want %v", i, got[i], c.Expected[i])
			}
		}
	}
}
