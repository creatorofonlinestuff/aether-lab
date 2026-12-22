// Package descent6dof implements the deterministic 6-DOF powered-descent
// kernels used by the Mission Control landing console. It mirrors the
// TypeScript module src/sim/poweredDescent6dof.ts against the shared fixture
// shared/descent6dof-vectors.json: quaternion and dual-quaternion pose algebra,
// terrain-hazard clearance/projection, the damped slosh oscillator, the Euler
// rigid-body derivative and one RK4 step.
package descent6dof

import "math"

// G0 is standard gravity (m/s^2) used for specific-impulse mass flow.
const G0 = 9.80665

// SloshModel is the damped lateral propellant-slosh model.
type SloshModel struct {
	FrequencyRadS     float64 `json:"frequencyRadS"`
	DampingRatio      float64 `json:"dampingRatio"`
	MassFraction      float64 `json:"massFraction"`
	LeverM            float64 `json:"leverM"`
	ActiveDampingGain float64 `json:"activeDampingGain"`
}

// Plant is the rigid-body plant used by the descent kernels.
type Plant struct {
	Inertia      [3]float64 `json:"inertia"`
	GimbalLeverM float64    `json:"gimbalLeverM"`
	IspS         float64    `json:"ispS"`
	Gravity      float64    `json:"gravity"`
	DryMassKg    float64    `json:"dryMassKg"`
	TorqueMaxNm  float64    `json:"torqueMaxNm"`
	Slosh        SloshModel `json:"slosh"`
}

// DualQuat is a unit dual quaternion (rotation plus translation).
type DualQuat struct {
	Real [4]float64
	Dual [4]float64
}

// Hazard is a terrain keep-out volume: Kind is "cylinder" or "cone".
type Hazard struct {
	Kind        string     `json:"kind"`
	CenterXy    [2]float64 `json:"centerXy"`
	RadiusM     float64    `json:"radiusM"`
	TopM        float64    `json:"topM"`
	BaseRadiusM float64    `json:"baseRadiusM"`
	HeightM     float64    `json:"heightM"`
	Slope       float64    `json:"slope"`
}

func clamp(value, lo, hi float64) float64 { return math.Min(hi, math.Max(lo, value)) }

func norm3(v [3]float64) float64 {
	return math.Sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2])
}

// QuatMultiply is the Hamilton product.
func QuatMultiply(a, b [4]float64) [4]float64 {
	return [4]float64{
		a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3],
		a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2],
		a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1],
		a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0],
	}
}

// QuatConjugate is the inverse of a unit quaternion.
func QuatConjugate(q [4]float64) [4]float64 { return [4]float64{q[0], -q[1], -q[2], -q[3]} }

// QuatNorm is the quaternion magnitude.
func QuatNorm(q [4]float64) float64 {
	return math.Sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3])
}

// QuatNormalize returns a unit quaternion (identity for a null input).
func QuatNormalize(q [4]float64) [4]float64 {
	n := QuatNorm(q)
	if n < 1e-15 {
		return [4]float64{1, 0, 0, 0}
	}
	return [4]float64{q[0] / n, q[1] / n, q[2] / n, q[3] / n}
}

// QuatRotate rotates v by q.
func QuatRotate(q [4]float64, v [3]float64) [3]float64 {
	n := QuatNorm(q)
	if n == 0 {
		n = 1
	}
	w, x, y, z := q[0]/n, q[1]/n, q[2]/n, q[3]/n
	tx := 2 * (y*v[2] - z*v[1])
	ty := 2 * (z*v[0] - x*v[2])
	tz := 2 * (x*v[1] - y*v[0])
	return [3]float64{
		v[0] + w*tx + (y*tz - z*ty),
		v[1] + w*ty + (z*tx - x*tz),
		v[2] + w*tz + (x*ty - y*tx),
	}
}

// QuatFromRotationVector maps an axis-angle vector to a quaternion.
func QuatFromRotationVector(rv [3]float64) [4]float64 {
	angle := norm3(rv)
	if angle < 1e-12 {
		return QuatNormalize([4]float64{1, 0.5 * rv[0], 0.5 * rv[1], 0.5 * rv[2]})
	}
	half := 0.5 * angle
	s := math.Sin(half) / angle
	return [4]float64{math.Cos(half), rv[0] * s, rv[1] * s, rv[2] * s}
}

// QuatFromVertical rotates [0,0,1] onto direction along the shortest arc.
func QuatFromVertical(direction [3]float64) [4]float64 {
	n := norm3(direction)
	if n < 1e-12 {
		return [4]float64{1, 0, 0, 0}
	}
	d := [3]float64{direction[0] / n, direction[1] / n, direction[2] / n}
	dot := clamp(d[2], -1, 1)
	if dot > 1-1e-12 {
		return [4]float64{1, 0, 0, 0}
	}
	if dot < -1+1e-12 {
		return [4]float64{0, 1, 0, 0}
	}
	axis := [3]float64{-d[1], d[0], 0}
	axisNorm := norm3(axis)
	angle := math.Acos(dot)
	s := math.Sin(0.5*angle) / axisNorm
	return QuatNormalize([4]float64{math.Cos(0.5 * angle), axis[0] * s, axis[1] * s, axis[2] * s})
}

// QuatTiltCos is cos(tilt) of body z away from the local vertical.
func QuatTiltCos(q [4]float64) float64 {
	n := QuatNorm(q)
	if n == 0 {
		n = 1
	}
	x, y := q[1]/n, q[2]/n
	return 1 - 2*(x*x+y*y)
}

// DualQuatFromPose builds the unit dual quaternion of a pose.
func DualQuatFromPose(q [4]float64, translation [3]float64) DualQuat {
	real := QuatNormalize(q)
	halfT := [4]float64{0, 0.5 * translation[0], 0.5 * translation[1], 0.5 * translation[2]}
	return DualQuat{Real: real, Dual: QuatMultiply(halfT, real)}
}

// DualQuatMultiply composes two poses.
func DualQuatMultiply(a, b DualQuat) DualQuat {
	first := QuatMultiply(a.Real, b.Dual)
	second := QuatMultiply(a.Dual, b.Real)
	return DualQuat{
		Real: QuatMultiply(a.Real, b.Real),
		Dual: [4]float64{first[0] + second[0], first[1] + second[1], first[2] + second[2], first[3] + second[3]},
	}
}

// DualQuatNormalize enforces the unit-dual-quaternion manifold.
func DualQuatNormalize(dq DualQuat) DualQuat {
	n := QuatNorm(dq.Real)
	if n == 0 {
		n = 1
	}
	real := [4]float64{dq.Real[0] / n, dq.Real[1] / n, dq.Real[2] / n, dq.Real[3] / n}
	dot := real[0]*dq.Dual[0] + real[1]*dq.Dual[1] + real[2]*dq.Dual[2] + real[3]*dq.Dual[3]
	dual := [4]float64{
		(dq.Dual[0] - dot*real[0]) / n,
		(dq.Dual[1] - dot*real[1]) / n,
		(dq.Dual[2] - dot*real[2]) / n,
		(dq.Dual[3] - dot*real[3]) / n,
	}
	return DualQuat{Real: real, Dual: dual}
}

// DualQuatToPose extracts the attitude and position.
func DualQuatToPose(dq DualQuat) ([4]float64, [3]float64) {
	unit := DualQuatNormalize(dq)
	translation := QuatMultiply(unit.Dual, QuatConjugate(unit.Real))
	return unit.Real, [3]float64{2 * translation[1], 2 * translation[2], 2 * translation[3]}
}

// DualQuatTransformPoint applies the pose to a point.
func DualQuatTransformPoint(dq DualQuat, point [3]float64) [3]float64 {
	attitude, position := DualQuatToPose(dq)
	rotated := QuatRotate(attitude, point)
	return [3]float64{rotated[0] + position[0], rotated[1] + position[1], rotated[2] + position[2]}
}

// DualQuatPoseError returns the position and angle of b expressed in a.
func DualQuatPoseError(a, b DualQuat) ([3]float64, float64) {
	inverseA := DualQuat{Real: QuatConjugate(a.Real), Dual: QuatConjugate(a.Dual)}
	relative := DualQuatNormalize(DualQuatMultiply(inverseA, b))
	translation := QuatMultiply(relative.Dual, QuatConjugate(relative.Real))
	w := math.Min(1, math.Abs(relative.Real[0]))
	return [3]float64{2 * translation[1], 2 * translation[2], 2 * translation[3]}, 2 * math.Acos(w)
}

// HazardClearance is the signed clearance in metres (positive is safe).
func HazardClearance(position [3]float64, hazard Hazard) float64 {
	lateral := math.Hypot(position[0]-hazard.CenterXy[0], position[1]-hazard.CenterXy[1])
	if hazard.Kind == "cylinder" {
		if position[2] > hazard.TopM {
			return math.Inf(1)
		}
		return lateral - hazard.RadiusM
	}
	if position[2] > hazard.HeightM {
		return math.Inf(1)
	}
	localRadius := hazard.BaseRadiusM + (hazard.HeightM-position[2])*hazard.Slope
	return lateral - localRadius
}

// MinHazardClearance is the clearance to the nearest active hazard.
func MinHazardClearance(position [3]float64, hazards []Hazard) float64 {
	best := math.Inf(1)
	for _, hazard := range hazards {
		best = math.Min(best, HazardClearance(position, hazard))
	}
	return best
}

// HazardGradient is the gradient of the clearance field.
func HazardGradient(position [3]float64, hazard Hazard) [3]float64 {
	dx := position[0] - hazard.CenterXy[0]
	dy := position[1] - hazard.CenterXy[1]
	lateral := math.Hypot(dx, dy)
	nx, ny := 1.0, 0.0
	if lateral > 1e-9 {
		nx, ny = dx/lateral, dy/lateral
	}
	if hazard.Kind == "cylinder" {
		return [3]float64{nx, ny, 0}
	}
	return [3]float64{nx, ny, hazard.Slope}
}

// ProjectHazard projects a point onto one linearized keep-out half-space.
func ProjectHazard(position [3]float64, hazard Hazard, marginM float64) [3]float64 {
	clearance := HazardClearance(position, hazard) - marginM
	if !(clearance < 0) || math.IsInf(clearance, 1) {
		return position
	}
	gradient := HazardGradient(position, hazard)
	normSq := gradient[0]*gradient[0] + gradient[1]*gradient[1] + gradient[2]*gradient[2]
	if normSq < 1e-18 {
		return position
	}
	step := -clearance / normSq
	return [3]float64{position[0] + step*gradient[0], position[1] + step*gradient[1], position[2] + step*gradient[2]}
}

// ProjectHazards cyclically projects out of every hazard.
func ProjectHazards(position [3]float64, hazards []Hazard, marginM float64) [3]float64 {
	projected := position
	for sweep := 0; sweep < 2; sweep++ {
		for _, hazard := range hazards {
			projected = ProjectHazard(projected, hazard, marginM)
		}
	}
	return projected
}

// SloshStep is the exact ZOH step of the damped lateral slosh oscillator.
func SloshStep(state [4]float64, lateralAccel [2]float64, h float64, model SloshModel) [4]float64 {
	w := model.FrequencyRadS
	zeta := model.DampingRatio
	wd := w * math.Sqrt(math.Max(1-zeta*zeta, 1e-12))
	decay := math.Exp(-zeta * w * h)
	cos := math.Cos(wd * h)
	sin := math.Sin(wd * h)
	a00 := decay * (cos + (zeta*w*sin)/wd)
	a01 := decay * (sin / wd)
	a10 := -decay * ((w * w * sin) / wd)
	a11 := decay * (cos - (zeta*w*sin)/wd)
	var out [4]float64
	for axis := 0; axis < 2; axis++ {
		steady := -lateralAccel[axis] / (w * w)
		d0 := state[axis] - steady
		d1 := state[2+axis]
		out[axis] = steady + a00*d0 + a01*d1
		out[2+axis] = a10*d0 + a11*d1
	}
	return out
}

// RigidBodyDerivative is the continuous 6-DOF derivative.
//
// x = [r(3) v(3) q(4) w(3) m s(2) sd(2)] (18), c = [u(3) Gamma tau(3)] (7).
func RigidBodyDerivative(x [18]float64, c [7]float64, plant Plant) [18]float64 {
	q := QuatNormalize([4]float64{x[6], x[7], x[8], x[9]})
	w := [3]float64{x[10], x[11], x[12]}
	mass := x[13]
	u := [3]float64{c[0], c[1], c[2]}
	gamma := c[3]
	tauRcs := [3]float64{c[4], c[5], c[6]}
	inertia := plant.Inertia
	slosh := plant.Slosh

	thrustBody := [3]float64{mass * u[0], mass * u[1], mass * u[2]}
	tauGimbal := [3]float64{plant.GimbalLeverM * thrustBody[1], -plant.GimbalLeverM * thrustBody[0], 0}
	sloshMass := slosh.MassFraction * math.Max(mass-plant.DryMassKg, 0)
	ks := sloshMass * slosh.FrequencyRadS * slosh.FrequencyRadS
	forceSlosh := [3]float64{ks * x[14], ks * x[15], 0}
	tauSlosh := [3]float64{
		-slosh.LeverM*forceSlosh[1] - slosh.ActiveDampingGain*x[17],
		slosh.LeverM*forceSlosh[0] - slosh.ActiveDampingGain*x[16],
		0,
	}
	jw := [3]float64{inertia[0] * w[0], inertia[1] * w[1], inertia[2] * w[2]}
	gyro := [3]float64{
		w[1]*jw[2] - w[2]*jw[1],
		w[2]*jw[0] - w[0]*jw[2],
		w[0]*jw[1] - w[1]*jw[0],
	}
	tauTotal := [3]float64{
		tauGimbal[0] + tauRcs[0] + tauSlosh[0],
		tauGimbal[1] + tauRcs[1] + tauSlosh[1],
		tauGimbal[2] + tauRcs[2] + tauSlosh[2],
	}
	wDot := [3]float64{
		(tauTotal[0] - gyro[0]) / inertia[0],
		(tauTotal[1] - gyro[1]) / inertia[1],
		(tauTotal[2] - gyro[2]) / inertia[2],
	}
	thrustInertial := QuatRotate(q, u)
	aInertial := [3]float64{thrustInertial[0], thrustInertial[1], thrustInertial[2] - plant.Gravity}
	qOmega := QuatMultiply(q, [4]float64{0, w[0], w[1], w[2]})
	aBody := QuatRotate(QuatConjugate(q), aInertial)
	massDot := (-mass * gamma) / (plant.IspS * G0)
	ws := slosh.FrequencyRadS
	zeta := slosh.DampingRatio
	sloshAccel := [2]float64{
		-ws*ws*x[14] - 2*zeta*ws*x[16] - aBody[0],
		-ws*ws*x[15] - 2*zeta*ws*x[17] - aBody[1],
	}
	return [18]float64{
		x[3], x[4], x[5],
		aInertial[0], aInertial[1], aInertial[2],
		0.5 * qOmega[0], 0.5 * qOmega[1], 0.5 * qOmega[2], 0.5 * qOmega[3],
		wDot[0], wDot[1], wDot[2],
		massDot,
		x[16], x[17],
		sloshAccel[0], sloshAccel[1],
	}
}

func integrationDerivative(x [18]float64, c [7]float64, plant Plant) [18]float64 {
	d := RigidBodyDerivative(x, c, plant)
	d[14], d[15], d[16], d[17] = 0, 0, 0, 0
	return d
}

// RK4Step advances the plant by dt with the exact slosh update.
func RK4Step(x [18]float64, c [7]float64, dt float64, plant Plant, substeps int) [18]float64 {
	steps := substeps
	if steps < 1 {
		steps = 1
	}
	h := dt / float64(steps)
	state := x
	for s := 0; s < steps; s++ {
		k1 := integrationDerivative(state, c, plant)
		var probe [18]float64
		for i := 0; i < 18; i++ {
			probe[i] = state[i] + 0.5*h*k1[i]
		}
		k2 := integrationDerivative(probe, c, plant)
		for i := 0; i < 18; i++ {
			probe[i] = state[i] + 0.5*h*k2[i]
		}
		k3 := integrationDerivative(probe, c, plant)
		for i := 0; i < 18; i++ {
			probe[i] = state[i] + h*k3[i]
		}
		k4 := integrationDerivative(probe, c, plant)
		for i := 0; i < 18; i++ {
			state[i] += (h / 6) * (k1[i] + 2*k2[i] + 2*k3[i] + k4[i])
		}
		q := QuatNormalize([4]float64{state[6], state[7], state[8], state[9]})
		state[6], state[7], state[8], state[9] = q[0], q[1], q[2], q[3]
		if !(state[13] > plant.DryMassKg) {
			state[13] = plant.DryMassKg
		}
		for a := 0; a < 3; a++ {
			rate := state[10+a]
			if math.IsNaN(rate) || math.IsInf(rate, 0) {
				state[10+a] = 0
			} else {
				state[10+a] = clamp(rate, -10, 10)
			}
		}
		u := [3]float64{c[0], c[1], c[2]}
		thrustInertial := QuatRotate(q, u)
		aBody := QuatRotate(QuatConjugate(q), [3]float64{thrustInertial[0], thrustInertial[1], thrustInertial[2] - plant.Gravity})
		slosh := SloshStep([4]float64{state[14], state[15], state[16], state[17]}, [2]float64{aBody[0], aBody[1]}, h, plant.Slosh)
		state[14], state[15], state[16], state[17] = slosh[0], slosh[1], slosh[2], slosh[3]
	}
	return state
}
