package meshrouter_test

import (
	"math"
	"testing"

	handler "aether-lab/api/go"
)

func arcSatellites(count int, radius float64) []handler.Satellite {
	sats := make([]handler.Satellite, 0, count)
	for k := 0; k < count; k++ {
		angle := (25 + (float64(k)/float64(count-1))*130) * math.Pi / 180
		sats = append(sats, handler.Satellite{
			ID:  "S" + string(rune('A'+k)),
			Pos: [3]float64{radius * math.Cos(angle), radius * math.Sin(angle), 0},
		})
	}
	return sats
}

func TestSegmentOcclusion(t *testing.T) {
	if !handler.SegmentOccluded([3]float64{0, 7000, 0}, [3]float64{0, -7000, 0}, handlerEarthRadius()) {
		t.Fatal("chord through Earth must be occluded")
	}
	if handler.SegmentOccluded([3]float64{7000, 7000, 0}, [3]float64{-7000, 7000, 0}, handlerEarthRadius()) {
		t.Fatal("grazing segment above the limb must be visible")
	}
}

func handlerEarthRadius() float64 { return 6378.137 }

func TestRouteAvoidsEarth(t *testing.T) {
	from := handler.Endpoint{ID: "A", Pos: [3]float64{6378.137, 0, 0}}
	to := handler.Endpoint{ID: "B", Pos: [3]float64{-6378.137, 0, 0}}
	direct := handler.Route(from, to, nil, 50000, handlerEarthRadius())
	if direct.Reachable {
		t.Fatal("direct route must be blocked by Earth")
	}
	route := handler.Route(from, to, arcSatellites(6, 6378.137+900), 8000, handlerEarthRadius())
	if !route.Reachable {
		t.Fatal("relay route over the limb should be reachable")
	}
	if len(route.Path) < 3 {
		t.Fatalf("expected multi-hop path, got %v", route.Path)
	}
	if route.Path[0] != "A" || route.Path[len(route.Path)-1] != "B" {
		t.Fatalf("path must start at A and end at B: %v", route.Path)
	}
}

func TestExactLightTimeLatency(t *testing.T) {
	angle := 20 * math.Pi / 180
	from := handler.Endpoint{ID: "A", Pos: [3]float64{6378.137 * math.Cos(angle), 6378.137 * math.Sin(angle), 0}}
	to := handler.Endpoint{ID: "B", Pos: [3]float64{6378.137 * math.Cos(angle), -6378.137 * math.Sin(angle), 0}}
	sats := []handler.Satellite{{ID: "S1", Pos: [3]float64{7378.137, 0, 0}}}
	route := handler.Route(from, to, sats, 9000, handlerEarthRadius())
	if !route.Reachable {
		t.Fatal("expected a route via S1")
	}
	want := route.TotalKm / 299792.458 * 1000
	if math.Abs(route.LatencyMs-want) > 1e-9 {
		t.Fatalf("latency mismatch: got %f want %f", route.LatencyMs, want)
	}
	legSum := 0.0
	for _, leg := range route.Legs {
		legSum += leg.DistanceKm
		if math.Abs(leg.LatencyMs-leg.DistanceKm/299792.458*1000) > 1e-9 {
			t.Fatal("leg latency must equal distance / c")
		}
	}
	if math.Abs(legSum-route.TotalKm) > 1e-6 {
		t.Fatalf("leg distances %f must sum to total %f", legSum, route.TotalKm)
	}
}

func TestMaxRangeRespected(t *testing.T) {
	from := handler.Endpoint{ID: "A", Pos: [3]float64{6378.137, 0, 0}}
	to := handler.Endpoint{ID: "B", Pos: [3]float64{-6378.137, 0, 0}}
	route := handler.Route(from, to, arcSatellites(6, 6378.137+900), 1200, handlerEarthRadius())
	if route.Reachable {
		t.Fatal("route should be unreachable when links exceed max range")
	}
}

func TestGroundBelowHorizonRejected(t *testing.T) {
	ground := [3]float64{6378.137, 0, 0}
	below := [3]float64{6878.137 * math.Cos(120*math.Pi/180), 6878.137 * math.Sin(120*math.Pi/180), 0}
	if handler.GroundVisible(ground, below, handlerEarthRadius()) {
		t.Fatal("satellite below the local horizon must not be visible")
	}
	above := [3]float64{6378.137 + 500, 0, 0}
	if !handler.GroundVisible(ground, above, handlerEarthRadius()) {
		t.Fatal("satellite overhead must be visible")
	}
}
