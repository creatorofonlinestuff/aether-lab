package rtnconjunction

import (
	"encoding/json"
	"math"
	"os"
	"testing"
)

type rtnFixture struct {
	Tolerances struct {
		RtnKm               float64 `json:"rtnKm"`
		TcaS                float64 `json:"tcaS"`
		ProbabilityRelative float64 `json:"probabilityRelative"`
		CwDeltaVKms         float64 `json:"cwDeltaVKms"`
		RelativeVelocityKms float64 `json:"relativeVelocityKms"`
	} `json:"tolerances"`
	Scenarios []struct {
		ID                  string    `json:"id"`
		Line1               string    `json:"line1"`
		Line2Primary        string    `json:"line2Primary"`
		Line2Secondary      string    `json:"line2Secondary"`
		SampleTimeS         float64   `json:"sampleTimeS"`
		TcaWindowS          []float64 `json:"tcaWindowS"`
		PrimarySigmaRtnKm   []float64 `json:"primarySigmaRtnKm"`
		SecondarySigmaRtnKm []float64 `json:"secondarySigmaRtnKm"`
		HardBodyKm          float64   `json:"hardBodyKm"`
		CamLeadS            float64   `json:"camLeadS"`
		CamTargetMissKm     float64   `json:"camTargetMissKm"`
		CamMeanMotionRadS   float64   `json:"camMeanMotionRadS"`
		CamStateRtn         struct {
			DeltaR []float64 `json:"deltaR"`
			DeltaV []float64 `json:"deltaV"`
		} `json:"camStateRtn"`
		Expected struct {
			RtnAtSample struct {
				DeltaR []float64 `json:"deltaR"`
				DeltaV []float64 `json:"deltaV"`
			} `json:"rtnAtSample"`
			TcaS                float64   `json:"tcaS"`
			MissKm              float64   `json:"missKm"`
			RelativeVelocityKms []float64 `json:"relativeVelocityKms"`
			BPlane              struct {
				XiKm        float64   `json:"xiKm"`
				ZetaKm      float64   `json:"zetaKm"`
				MissKm      float64   `json:"missKm"`
				Covariance  []float64 `json:"covariance"`
				Probability float64   `json:"probability"`
			} `json:"bPlane"`
			Cam struct {
				DeltaVKms          []float64 `json:"deltaVKms"`
				DeltaVMagnitudeKms float64   `json:"deltaVMagnitudeKms"`
				MissBeforeKm       float64   `json:"missBeforeKm"`
				MissAfterKm        float64   `json:"missAfterKm"`
				ProbabilityBefore  float64   `json:"probabilityBefore"`
				ProbabilityAfter   float64   `json:"probabilityAfter"`
			} `json:"cam"`
		} `json:"expected"`
	} `json:"scenarios"`
}

func vec3(values []float64) [3]float64 { return [3]float64{values[0], values[1], values[2]} }

func TestSharedRtnVectors(t *testing.T) {
	raw, err := os.ReadFile("../../shared/rtn-conjunction-vectors.json")
	if err != nil {
		t.Fatalf("read fixture: %v", err)
	}
	var fixture rtnFixture
	if err := json.Unmarshal(raw, &fixture); err != nil {
		t.Fatalf("parse fixture: %v", err)
	}
	for _, scenario := range fixture.Scenarios {
		primary := MakeSgp4Propagator(scenario.Line1, scenario.Line2Primary)
		secondary := MakeSgp4Propagator(scenario.Line1, scenario.Line2Secondary)
		ra, va, okA := primary(scenario.SampleTimeS)
		rb, vb, okB := secondary(scenario.SampleTimeS)
		if !okA || !okB {
			t.Fatalf("%s: sample propagation failed", scenario.ID)
		}
		deltaR := sub(toVec3(rb), toVec3(ra))
		deltaV := sub(toVec3(vb), toVec3(va))
		rtnR, rtnV := RelativeRtnState(toVec3(ra), toVec3(va), deltaR, deltaV, EarthRotationRadS)
		for axis := 0; axis < 3; axis++ {
			if diff := math.Abs(rtnR[axis] - scenario.Expected.RtnAtSample.DeltaR[axis]); diff > fixture.Tolerances.RtnKm {
				t.Errorf("%s deltaR[%d] diff %v", scenario.ID, axis, diff)
			}
			if diff := math.Abs(rtnV[axis] - scenario.Expected.RtnAtSample.DeltaV[axis]); diff > fixture.Tolerances.RtnKm {
				t.Errorf("%s deltaV[%d] diff %v", scenario.ID, axis, diff)
			}
		}

		tca, ok := RefineTca(primary, secondary, scenario.TcaWindowS[0], scenario.TcaWindowS[1], 64)
		if !ok {
			t.Fatalf("%s: TCA not found", scenario.ID)
		}
		if diff := math.Abs(tca.TcaS - scenario.Expected.TcaS); diff > fixture.Tolerances.TcaS {
			t.Errorf("%s TCA diff %v", scenario.ID, diff)
		}
		if diff := math.Abs(tca.MissKm - scenario.Expected.MissKm); diff > 1e-6 {
			t.Errorf("%s miss diff %v", scenario.ID, diff)
		}
		for axis := 0; axis < 3; axis++ {
			if diff := math.Abs(tca.RelativeVelocityKmS[axis] - scenario.Expected.RelativeVelocityKms[axis]); diff > fixture.Tolerances.RelativeVelocityKms {
				t.Errorf("%s relV[%d] diff %v", scenario.ID, axis, diff)
			}
		}

		raTca, vaTca, _ := primary(tca.TcaS)
		rbTca, vbTca, _ := secondary(tca.TcaS)
		covA := CovarianceEciKm2(vec3(scenario.PrimarySigmaRtnKm), toVec3(raTca), toVec3(vaTca))
		covB := CovarianceEciKm2(vec3(scenario.SecondarySigmaRtnKm), toVec3(rbTca), toVec3(vbTca))
		bPlane := ProjectBPlane(sub(toVec3(rbTca), toVec3(raTca)), sub(toVec3(vbTca), toVec3(vaTca)), covA, covB)
		if diff := math.Abs(bPlane.XiKm - scenario.Expected.BPlane.XiKm); diff > 1e-6 {
			t.Errorf("%s xi diff %v", scenario.ID, diff)
		}
		if diff := math.Abs(bPlane.ZetaKm - scenario.Expected.BPlane.ZetaKm); diff > 1e-6 {
			t.Errorf("%s zeta diff %v", scenario.ID, diff)
		}
		probability := CollisionProbability(bPlane.XiKm, bPlane.ZetaKm, bPlane.Covariance, scenario.HardBodyKm)
		if diff := math.Abs(probability - scenario.Expected.BPlane.Probability); diff > fixture.Tolerances.ProbabilityRelative*scenario.Expected.BPlane.Probability {
			t.Errorf("%s Pc diff %v", scenario.ID, diff)
		}

		cam := PlanCwAvoidance(vec3(scenario.CamStateRtn.DeltaR), vec3(scenario.CamStateRtn.DeltaV), scenario.CamMeanMotionRadS, scenario.CamLeadS, scenario.CamTargetMissKm, bPlane.Covariance, scenario.HardBodyKm)
		for axis := 0; axis < 3; axis++ {
			if diff := math.Abs(cam.DeltaVKms[axis] - scenario.Expected.Cam.DeltaVKms[axis]); diff > fixture.Tolerances.CwDeltaVKms {
				t.Errorf("%s dv[%d] diff %v", scenario.ID, axis, diff)
			}
		}
		if diff := math.Abs(cam.MissBeforeKm - scenario.Expected.Cam.MissBeforeKm); diff > 1e-6 {
			t.Errorf("%s missBefore diff %v", scenario.ID, diff)
		}
		if diff := math.Abs(cam.MissAfterKm - scenario.Expected.Cam.MissAfterKm); diff > 1e-6 {
			t.Errorf("%s missAfter diff %v", scenario.ID, diff)
		}
	}
}
