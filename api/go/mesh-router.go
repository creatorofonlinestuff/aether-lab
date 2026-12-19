// AetherLab 3D laser-mesh shortest-path router.
//
// Vercel Go serverless endpoint: POST /api/go/mesh-router
// Checks Earth occlusion with ray-sphere intersection, weights edges by
// speed-of-light propagation delay and returns the optimal Dijkstra path.
package handler

import (
	"encoding/json"
	"math"
	"net/http"
)

const (
	rEarth    = 6378.137
	cLightKmS = 299792.458
)

// Endpoint is a ground station in Earth-Centered Earth-Fixed coordinates (km).
type Endpoint struct {
	ID  string     `json:"id"`
	Pos [3]float64 `json:"pos"`
}

// Satellite is an orbital node in ECEF coordinates (km).
type Satellite struct {
	ID  string     `json:"id"`
	Pos [3]float64 `json:"pos"`
}

// RouteRequest is the JSON contract shared with the TypeScript client.
type RouteRequest struct {
	From          Endpoint    `json:"from"`
	To            Endpoint    `json:"to"`
	Satellites    []Satellite `json:"satellites"`
	MaxRangeKm    float64     `json:"maxRangeKm"`
	EarthRadiusKm float64     `json:"earthRadiusKm"`
}

// Leg is one hop of the routed laser path.
type Leg struct {
	From       string  `json:"from"`
	To         string  `json:"to"`
	DistanceKm float64 `json:"distanceKm"`
	LatencyMs  float64 `json:"latencyMs"`
}

// RouteResponse is the Dijkstra result with a latency breakdown.
type RouteResponse struct {
	From      string  `json:"from"`
	To        string  `json:"to"`
	Reachable bool    `json:"reachable"`
	Path      []string `json:"path"`
	TotalKm   float64 `json:"totalKm"`
	LatencyMs float64 `json:"latencyMs"`
	Legs      []Leg   `json:"legs"`
}

func sub(a, b [3]float64) [3]float64 {
	return [3]float64{a[0] - b[0], a[1] - b[1], a[2] - b[2]}
}

func dot(a, b [3]float64) float64 {
	return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]
}

func norm(a [3]float64) float64 {
	return math.Sqrt(dot(a, a))
}

// SegmentOccluded reports whether the segment p->q passes through the sphere.
func SegmentOccluded(p, q [3]float64, radius float64) bool {
	d := sub(q, p)
	a := dot(d, d)
	if a < 1e-12 {
		return false
	}
	b := 2 * dot(p, d)
	c := dot(p, p) - radius*radius
	disc := b*b - 4*a*c
	if disc <= 0 {
		return false
	}
	sd := math.Sqrt(disc)
	t1 := (-b - sd) / (2 * a)
	t2 := (-b + sd) / (2 * a)
	tEnter := math.Max(0, math.Min(t1, t2))
	tExit := math.Min(1, math.Max(t1, t2))
	if tExit-tEnter > 0.02 {
		return true
	}
	mid := [3]float64{p[0] + d[0]/2, p[1] + d[1]/2, p[2] + d[2]/2}
	return dot(mid, mid) < radius*radius
}

// GroundVisible requires a positive elevation angle plus an unoccluded ray.
func GroundVisible(ground, sat [3]float64, radius float64) bool {
	if dot(sub(sat, ground), ground) <= 0 {
		return false
	}
	return !SegmentOccluded(ground, sat, radius*0.9995)
}

// LightTimeMs converts a path length in km to one-way light time in ms.
func LightTimeMs(km float64) float64 {
	return km / cLightKmS * 1000
}

type meshNode struct {
	id     string
	pos    [3]float64
	ground bool
}

// Route runs Dijkstra over the laser mesh with Earth occlusion and light-time weights.
func Route(from, to Endpoint, satellites []Satellite, maxRangeKm, earthRadiusKm float64) RouteResponse {
	if maxRangeKm <= 0 {
		maxRangeKm = 4200
	}
	if earthRadiusKm <= 0 {
		earthRadiusKm = rEarth
	}
	nodes := make([]meshNode, 0, len(satellites)+2)
	nodes = append(nodes, meshNode{from.ID, from.Pos, true})
	for _, s := range satellites {
		nodes = append(nodes, meshNode{s.ID, s.Pos, false})
	}
	nodes = append(nodes, meshNode{to.ID, to.Pos, true})
	n := len(nodes)

	dist := make([]float64, n)
	prev := make([]int, n)
	visited := make([]bool, n)
	for k := 0; k < n; k++ {
		dist[k] = math.Inf(1)
		prev[k] = -1
	}
	dist[0] = 0

	edgeDistance := func(i, j int) float64 {
		a, b := nodes[i], nodes[j]
		d := norm(sub(b.pos, a.pos))
		if d > maxRangeKm || d < 1e-6 {
			return -1
		}
		if a.ground || b.ground {
			ground, sat := a.pos, b.pos
			if b.ground {
				ground, sat = b.pos, a.pos
			}
			if !GroundVisible(ground, sat, earthRadiusKm) {
				return -1
			}
		} else if SegmentOccluded(a.pos, b.pos, earthRadiusKm) {
			return -1
		}
		return d
	}

	for iter := 0; iter < n; iter++ {
		u := -1
		best := math.Inf(1)
		for k := 0; k < n; k++ {
			if !visited[k] && dist[k] < best {
				best = dist[k]
				u = k
			}
		}
		if u == -1 {
			break
		}
		visited[u] = true
		if u == n-1 {
			break
		}
		for v := 0; v < n; v++ {
			if visited[v] {
				continue
			}
			d := edgeDistance(u, v)
			if d < 0 {
				continue
			}
			if candidate := dist[u] + d; candidate < dist[v] {
				dist[v] = candidate
				prev[v] = u
			}
		}
	}

	reachable := !math.IsInf(dist[n-1], 1)
	indices := []int{}
	if reachable {
		for cur := n - 1; cur != -1; cur = prev[cur] {
			indices = append([]int{cur}, indices...)
		}
	}
	path := make([]string, 0, len(indices))
	legs := make([]Leg, 0, len(indices))
	for k, idx := range indices {
		path = append(path, nodes[idx].id)
		if k > 0 {
			a, b := nodes[indices[k-1]], nodes[idx]
			distance := norm(sub(b.pos, a.pos))
			legs = append(legs, Leg{From: a.id, To: b.id, DistanceKm: distance, LatencyMs: LightTimeMs(distance)})
		}
	}
	total := 0.0
	if reachable {
		total = dist[n-1]
	}
	return RouteResponse{
		From:      from.ID,
		To:        to.ID,
		Reachable: reachable,
		Path:      path,
		TotalKm:   total,
		LatencyMs: LightTimeMs(total),
		Legs:      legs,
	}
}

// Handler is the Vercel Go function entrypoint.
func Handler(w http.ResponseWriter, r *http.Request) {
	w.Header().Set("Content-Type", "application/json")
	w.Header().Set("Cache-Control", "no-store")
	if r.Method == http.MethodOptions {
		w.WriteHeader(http.StatusNoContent)
		return
	}
	if r.Method != http.MethodPost {
		w.WriteHeader(http.StatusMethodNotAllowed)
		_ = json.NewEncoder(w).Encode(map[string]string{"error": "POST required"})
		return
	}
	body := http.MaxBytesReader(w, r.Body, 1<<20)
	var req RouteRequest
	if err := json.NewDecoder(body).Decode(&req); err != nil {
		w.WriteHeader(http.StatusBadRequest)
		_ = json.NewEncoder(w).Encode(map[string]string{"error": "invalid JSON body"})
		return
	}
	if len(req.Satellites) > 2000 {
		w.WriteHeader(http.StatusUnprocessableEntity)
		_ = json.NewEncoder(w).Encode(map[string]string{"error": "satellite limit is 2000"})
		return
	}
	resp := Route(req.From, req.To, req.Satellites, req.MaxRangeKm, req.EarthRadiusKm)
	_ = json.NewEncoder(w).Encode(resp)
}
