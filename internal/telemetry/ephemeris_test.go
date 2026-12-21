package telemetry

import (
	"encoding/hex"
	"encoding/json"
	"math"
	"os"
	"testing"
)

type goldenFixture struct {
	Count     int       `json:"count"`
	Channels  int       `json:"channels"`
	Scales    []float64 `json:"scales"`
	BlockSize int       `json:"blockSize"`
	Hex       string    `json:"hex"`
}

func loadGolden(t *testing.T) goldenFixture {
	t.Helper()
	raw, err := os.ReadFile("testdata/ephemeris_golden.json")
	if err != nil {
		t.Fatalf("read golden: %v", err)
	}
	var fixture goldenFixture
	if err := json.Unmarshal(raw, &fixture); err != nil {
		t.Fatalf("parse golden: %v", err)
	}
	return fixture
}

func goldenSamples() [][]float64 {
	state := uint32(123456789)
	next := func() float64 {
		state = state*1664525 + 1013904223
		return float64(state) / float64(uint64(1)<<32)
	}
	samples := make([][]float64, 128)
	for k := range samples {
		samples[k] = make([]float64, 3)
		for c := range samples[k] {
			samples[k][c] = 1000*math.Sin(float64(k)/9+float64(c)*0.7) + 10*next()
		}
	}
	return samples
}

func TestGoldenByteParityWithTypeScript(t *testing.T) {
	fixture := loadGolden(t)
	samples := goldenSamples()
	if len(samples) != fixture.Count || len(samples[0]) != fixture.Channels {
		t.Fatalf("fixture shape %dx%d, generated %dx%d", fixture.Count, fixture.Channels, len(samples), len(samples[0]))
	}
	encoded, err := Encode(samples, Options{Scales: fixture.Scales, BlockSize: fixture.BlockSize})
	if err != nil {
		t.Fatalf("encode: %v", err)
	}
	if got := hex.EncodeToString(encoded); got != fixture.Hex {
		t.Fatalf("hex mismatch with TypeScript golden:\n got %s\nwant %s", got, fixture.Hex)
	}
}

func TestGoldenDecodesToTheOriginalSamples(t *testing.T) {
	fixture := loadGolden(t)
	buf, err := hex.DecodeString(fixture.Hex)
	if err != nil {
		t.Fatalf("hex: %v", err)
	}
	samples := goldenSamples()
	all, err := DecodeAll(buf)
	if err != nil {
		t.Fatalf("decode: %v", err)
	}
	if len(all) != len(samples) {
		t.Fatalf("count %d", len(all))
	}
	for k := 0; k < len(samples); k++ {
		for c := range samples[k] {
			if math.Abs(all[k][c]-samples[k][c]) > fixture.Scales[c]/2+1e-12 {
				t.Fatalf("sample %d channel %d: got %f want %f", k, c, all[k][c], samples[k][c])
			}
		}
	}
	for _, index := range []int{0, 1, 2, 17, 64, 127} {
		direct, err := DecodeAt(buf, index)
		if err != nil {
			t.Fatalf("decode at %d: %v", index, err)
		}
		for c := range direct {
			if direct[c] != all[index][c] {
				t.Fatalf("random access mismatch at %d channel %d", index, c)
			}
		}
	}
	if _, err := DecodeAt(buf, len(samples)); err == nil {
		t.Fatal("expected out-of-range error")
	}
}

func circularEphemeris(count int) [][]float64 {
	const mu = 398600.4418
	const radius = 6878.137
	period := 2 * math.Pi * math.Sqrt(radius*radius*radius/mu)
	omega := 2 * math.Pi / period
	speed := math.Sqrt(mu / radius)
	samples := make([][]float64, count)
	for k := range samples {
		t := float64(k) * period / float64(count)
		samples[k] = []float64{
			radius * math.Cos(omega*t),
			radius * math.Sin(omega*t),
			120 * math.Sin(2*omega*t),
			-speed * math.Sin(omega*t),
			speed * math.Cos(omega*t),
			240 * omega * math.Cos(2*omega*t),
		}
	}
	return samples
}

func TestRoundTripRandomAccessAndCompression(t *testing.T) {
	samples := circularEphemeris(2000)
	scales := []float64{1e-3, 1e-3, 1e-3, 1e-6, 1e-6, 1e-6}
	buf, err := Encode(samples, Options{Scales: scales})
	if err != nil {
		t.Fatalf("encode: %v", err)
	}
	if reduction := Compression(samples, buf); reduction <= 0.8 {
		t.Fatalf("compression %.3f is not above 80%%", reduction)
	}
	all, err := DecodeAll(buf)
	if err != nil {
		t.Fatalf("decode: %v", err)
	}
	if len(all) != len(samples) {
		t.Fatalf("count %d", len(all))
	}
	for trial := 0; trial < 80; trial++ {
		index := (trial * 977) % len(samples)
		direct, err := DecodeAt(buf, index)
		if err != nil {
			t.Fatalf("decode at %d: %v", index, err)
		}
		for c := range direct {
			if direct[c] != all[index][c] {
				t.Fatalf("random access mismatch at %d channel %d", index, c)
			}
		}
	}
	rangeSamples, err := DecodeRange(buf, 63, 190)
	if err != nil {
		t.Fatalf("range: %v", err)
	}
	if len(rangeSamples) != 127 {
		t.Fatalf("range length %d", len(rangeSamples))
	}
	for k := range rangeSamples {
		for c := range rangeSamples[k] {
			if rangeSamples[k][c] != all[63+k][c] {
				t.Fatalf("range mismatch at %d channel %d", k, c)
			}
		}
	}
	if count, err := Count(buf); err != nil || count != 2000 {
		t.Fatalf("count %d err %v", count, err)
	}
	headerScales, err := Scales(buf)
	if err != nil || len(headerScales) != 6 || headerScales[0] != scales[0] {
		t.Fatalf("scales %v err %v", headerScales, err)
	}
}

func TestRejectsMalformedInput(t *testing.T) {
	if _, err := Encode([][]float64{{1, 2}}, Options{Scales: []float64{1, 1}}); err == nil {
		t.Fatal("expected error for one sample")
	}
	if _, err := Encode([][]float64{{1}, {2}}, Options{Scales: []float64{0}}); err == nil {
		t.Fatal("expected error for zero scale")
	}
	if _, err := DecodeAll([]byte{1, 2, 3}); err == nil {
		t.Fatal("expected error for bad magic")
	}
	good, err := Encode(goldenSamples(), Options{Scales: []float64{1e-2, 1e-2, 1e-2}})
	if err != nil {
		t.Fatalf("encode: %v", err)
	}
	if _, err := DecodeAll(good[:20]); err == nil {
		t.Fatal("expected error for truncated buffer")
	}
	if _, err := DecodeRange(good, 100, 200); err == nil {
		t.Fatal("expected error for out-of-bounds range")
	}
}
