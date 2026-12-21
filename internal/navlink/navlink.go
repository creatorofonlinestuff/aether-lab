// Package navlink computes cislunar relay DOP and Ka-band link budgets.
//
// It mirrors src/lib/telemetry/lunarNavLink.ts: range rows are [line-of-sight, 1]
// with a receiver clock column, and the link budget is the Friis/kTB/EbN0 chain
// with LDPC coding gain. Cross-language vectors live in shared/astro-vectors.json.
package navlink

import "math"

type Vec3 [3]float64

type RelaySite struct {
	ID         string `json:"id"`
	PositionKm Vec3   `json:"positionKm"`
}

type DopResult struct {
	Gdop    float64 `json:"gdop"`
	Pdop    float64 `json:"pdop"`
	Hdop    float64 `json:"hdop"`
	Vdop    float64 `json:"vdop"`
	Tdop    float64 `json:"tdop"`
	Visible int     `json:"visible"`
}

type LinkConfig struct {
	TransmitPowerDbW       float64 `json:"transmitPowerDbW"`
	TransmitGainDb         float64 `json:"transmitGainDb"`
	ReceiveGainDb          float64 `json:"receiveGainDb"`
	FrequencyGHz           float64 `json:"frequencyGHz"`
	RangeKm                float64 `json:"rangeKm"`
	SystemLossDb           float64 `json:"systemLossDb"`
	NoiseFigureDb          float64 `json:"noiseFigureDb"`
	BandwidthHz            float64 `json:"bandwidthHz"`
	DataRateBps            float64 `json:"dataRateBps"`
	RequiredEbN0Db         float64 `json:"requiredEbN0Db"`
	LdpcCodingGainDb       float64 `json:"ldpcCodingGainDb"`
	ImplementationMarginDb float64 `json:"implementationMarginDb"`
}

type LinkResult struct {
	FsplDb           float64 `json:"fsplDb"`
	ReceivedPowerDbW float64 `json:"receivedPowerDbW"`
	NoisePowerDbW    float64 `json:"noisePowerDbW"`
	EbN0Db           float64 `json:"ebN0Db"`
	RequiredEbN0Db   float64 `json:"requiredEbN0Db"`
	LinkMarginDb     float64 `json:"linkMarginDb"`
	MaxDataRateKbps  float64 `json:"maxDataRateKbps"`
	Closes           bool    `json:"closes"`
}

func dot3(a, b Vec3) float64 { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2] }
func norm3(v Vec3) float64   { return math.Sqrt(dot3(v, v)) }

// Invert performs Gauss-Jordan elimination with partial pivoting.
func Invert(A [][]float64) ([][]float64, bool) {
	n := len(A)
	M := make([][]float64, n)
	for i := range A {
		M[i] = make([]float64, 2*n)
		copy(M[i], A[i])
		M[i][n+i] = 1
	}
	for col := 0; col < n; col++ {
		pivot := col
		for row := col + 1; row < n; row++ {
			if math.Abs(M[row][col]) > math.Abs(M[pivot][col]) {
				pivot = row
			}
		}
		if math.Abs(M[pivot][col]) < 1e-14 {
			return nil, false
		}
		M[col], M[pivot] = M[pivot], M[col]
		p := M[col][col]
		for j := 0; j < 2*n; j++ {
			M[col][j] /= p
		}
		for row := 0; row < n; row++ {
			if row == col {
				continue
			}
			factor := M[row][col]
			if factor == 0 {
				continue
			}
			for j := 0; j < 2*n; j++ {
				M[row][j] -= factor * M[col][j]
			}
		}
	}
	out := make([][]float64, n)
	for i := range M {
		out[i] = M[i][n:]
	}
	return out, true
}

// RelayDop returns GDOP/PDOP/HDOP/VDOP/TDOP for visible relays.
func RelayDop(user Vec3, relays []RelaySite, elevationMaskDeg float64) DopResult {
	userNorm := math.Max(norm3(user), 1e-9)
	radial := Vec3{user[0] / userNorm, user[1] / userNorm, user[2] / userNorm}
	maskSin := math.Sin(elevationMaskDeg * math.Pi / 180)
	rows := make([][4]float64, 0, len(relays))
	for _, relay := range relays {
		d := Vec3{relay.PositionKm[0] - user[0], relay.PositionKm[1] - user[1], relay.PositionKm[2] - user[2]}
		rangeKm := norm3(d)
		if rangeKm < 1e-9 {
			continue
		}
		los := Vec3{d[0] / rangeKm, d[1] / rangeKm, d[2] / rangeKm}
		if dot3(los, radial) < maskSin {
			continue
		}
		rows = append(rows, [4]float64{los[0], los[1], los[2], 1})
	}
	empty := DopResult{Gdop: math.Inf(1), Pdop: math.Inf(1), Hdop: math.Inf(1), Vdop: math.Inf(1), Tdop: math.Inf(1), Visible: len(rows)}
	if len(rows) < 4 {
		return empty
	}
	normal := make([][]float64, 4)
	for a := 0; a < 4; a++ {
		normal[a] = make([]float64, 4)
		for b := 0; b < 4; b++ {
			sum := 0.0
			for _, row := range rows {
				sum += row[a] * row[b]
			}
			normal[a][b] = sum
		}
	}
	covariance, ok := Invert(normal)
	if !ok {
		return empty
	}
	trace := func(indices ...int) float64 {
		sum := 0.0
		for _, index := range indices {
			sum += math.Max(0, covariance[index][index])
		}
		return sum
	}
	return DopResult{
		Gdop:    math.Sqrt(trace(0, 1, 2, 3)),
		Pdop:    math.Sqrt(trace(0, 1, 2)),
		Hdop:    math.Sqrt(trace(0, 1)),
		Vdop:    math.Sqrt(trace(2)),
		Tdop:    math.Sqrt(trace(3)),
		Visible: len(rows),
	}
}

// FriisPathLossDb is free-space path loss for range in km and frequency in GHz.
func FriisPathLossDb(frequencyGHz, rangeKm float64) float64 {
	return 92.45 + 20*math.Log10(math.Max(rangeKm, 1e-6)) + 20*math.Log10(math.Max(frequencyGHz, 1e-9))
}

// LinkBudget evaluates the Ka-band link chain.
func LinkBudget(c LinkConfig) LinkResult {
	fspl := FriisPathLossDb(c.FrequencyGHz, c.RangeKm)
	received := c.TransmitPowerDbW + c.TransmitGainDb + c.ReceiveGainDb - fspl - c.SystemLossDb
	noise := -204 + 10*math.Log10(math.Max(c.BandwidthHz, 1e-9)) + c.NoiseFigureDb
	ebN0 := received - noise - 10*math.Log10(math.Max(c.DataRateBps, 1e-9))
	required := c.RequiredEbN0Db - c.LdpcCodingGainDb + c.ImplementationMarginDb
	margin := ebN0 - required
	maxRate := math.Pow(10, (received-noise-required)/10)
	return LinkResult{
		FsplDb:           fspl,
		ReceivedPowerDbW: received,
		NoisePowerDbW:    noise,
		EbN0Db:           ebN0,
		RequiredEbN0Db:   required,
		LinkMarginDb:     margin,
		MaxDataRateKbps:  maxRate / 1000,
		Closes:           margin >= 0,
	}
}
